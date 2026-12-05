// src/ferrum.c — Ferrum ASCII protocol front end
//
// Implements the Ferrum KM / Software API (https://docs.xferrum.dev/print.html):
//   km.<name>(<args>)\r\n  (or \n / \r), several per line joined by ';'
//   m(x, y)                alias for km.move
// Line framing, syntax and argument validation come from the shared
// ferrum-parser library (src/third_party/ferrum-parser); this file maps
// parsed commands onto act_* and owns the state the spec defines: echo,
// callbacks, locks, scales, catch_xy history, timed button and key releases,
// API tweaks and the Mouse Proxy commands.
//
// Two cores are involved (see phys_filter.h). This file runs where the
// command link is: V3F (UART) on the single board, Board B's V5F (USB CDC) on
// the two-board build. The HID merge runs on another core, so:
//   - locks, scales, forced releases and key masks are sent to the merge side
//     as ICC_TAG_PHYS_FILTER / ICC_TAG_PHYS_MASK records, which it applies to
//     every physical report before injection is merged;
//   - physical input reaches this file through ferrum_phys_mouse() /
//     ferrum_phys_keyboard() only where this core sees the device reports
//     (Board B). V3F has no path back from the merge core for report data,
//     so on V3F callbacks never fire, catch_xy counts software motion only,
//     and Get Button / Key State read 0;
//   - the Mouse Proxy (FERRUM_HAS_PROXY) is built only into Board B's V5F,
//     whose capture loop holds the mouse reports and forwards the proxy's
//     output; elsewhere it is unavailable (fetch returns the empty list);
//   - ferrum.output and serial spoofing are unavailable (see dispatch()).
//
// Hot-path discipline: the per-report hooks early-out on flags (one branch
// each when a feature is off). No printf/sprintf/atoi — keeps newlib bloat
// out of the firmware image.

#include "ferrum.h"
#include "ferrum_parse.h"
#include "actions.h"
#include "kmbox.h"
#include "icc.h"            // ICC_TAG_PHYS_FILTER
#include "display.h"        // DISP_IF_*
#include "phys_filter.h"    // PF_OP_*
#include "time_deadline.h"
#ifdef FERRUM_HAS_PROXY
#include "mouse_proxy.h"
#endif
#include <string.h>

extern uint32_t millis(void);

#define BTN_MASK 0x1Fu   // the five buttons the spec defines

// --- transport ---------------------------------------------------------------
static ferrum_tx_fn s_tx;

static inline void emit(const char *s, uint16_t len)
{
	if (s_tx) s_tx((const uint8_t *)s, len);
}

static bool s_emit_ok = true;
// Command results go through here so the last-result rule can drop them.
static inline void reply(const char *s, uint16_t len)
{
	if (s_emit_ok) emit(s, len);
}

// --- line buffer / parser ---------------------------------------------------
static ferrum_line_t   s_line;
static ferrum_parser_t s_ps;

// --- echo (Software API "Command Echoing") -----------------------------------
// Off by default: clients open this port directly (Legacy-API compatible).
static bool s_echo;

// --- callback enable flags ---------------------------------------------------
static bool s_cb_buttons, s_cb_axes, s_cb_keys, s_cb_ctrl_axes, s_cb_ctrl_buttons;

// --- physical input as last reported by the device ---------------------------
static uint8_t s_phys_btn;            // raw button byte of the last report
static uint8_t s_phys_mod;            // keyboard modifier byte
static uint8_t s_phys_keys[6];        // keyboard keycodes

// --- scales (applied on the merge side; kept here for the queries) -----------
static uint32_t s_scale[3][2];        // millionths, [axis][0 '+', 1 '-']

// --- mouse buttons: Set Button State / Click timing -------------------------
enum { PH_IDLE = 0, PH_PRESS, PH_TIMED_PRESS, PH_RELEASE };
static struct { uint8_t phase; uint32_t until; } s_btn[5];
static uint8_t s_btn_press;           // bits held by software
static bool    s_btn_timed;           // any timed phase pending

// --- keyboard: timed presses and forced releases -----------------------------
#define KEY_TIMED_MAX 32
static struct { uint8_t key, phase; uint32_t until; } s_keyt[KEY_TIMED_MAX];
static uint8_t s_keyt_n;
// Forced-released keycodes as last sent to the merge side (PF_OP_KEY).
static uint8_t s_kpub[PF_MAX_KEYS];
static uint8_t s_kpub_n;

// --- filter state resend (a record lost to a full link is repaired) ----------
#define FILTER_REFRESH_MS 200u
static uint32_t s_refresh_ms;

// --- catch_xy history: 1 ms buckets covering the last FERRUM_CATCH_MAX_MS ----
#define HIST_N 1024u                  // power of two > FERRUM_CATCH_MAX_MS
typedef struct { int32_t px, py, sx, sy; } hist_t;
static hist_t   s_hist[HIST_N];
static uint32_t s_hist_ms;            // millis() of the newest bucket

// --- API tweaks (RAM only: this board has no settings storage) ---------------
static uint32_t s_move_mult = FERRUM_DEC_ONE; // millionths
static uint32_t s_move_mult_q20;
static int64_t  s_move_acc_x, s_move_acc_y;   // Q20 remainders
static bool     s_rendering = true;   // Mouse Output Humanization
static const act_stream_filter_t *s_saved_filter;   // restored when rendering returns
static bool     s_no_baseline;        // Allow Input Before First Device Report
static bool     s_no_btn_release;     // No Button Release

// --- random press / release durations -----------------------------------------
static uint32_t s_rng = 0x9E3779B9u;

// =============================================================================
// Helpers
// =============================================================================

static void emit_bool(bool v)
{
	char b[FERRUM_FMT_MAX];
	reply(b, (uint16_t)ferrum_fmt_bool(b, v));
}

static int32_t clamp(int32_t v, int32_t lo, int32_t hi)
{
	return v < lo ? lo : v > hi ? hi : v;
}

// Uniform random duration in [lo, hi] ms (spec press/release timings).
static uint32_t rand_ms(uint32_t lo, uint32_t hi)
{
	s_rng ^= s_rng << 13;
	s_rng ^= s_rng >> 17;
	s_rng ^= s_rng << 5;
	return lo + s_rng % (hi - lo + 1u);
}

// Signed Q-format value to an integer, truncating toward zero.
static inline int32_t q_trunc(int64_t a, unsigned q)
{
	return a >= 0 ? (int32_t)(a >> q) : -(int32_t)((-a) >> q);
}

static void hist_advance(uint32_t now)
{
	uint32_t d = now - s_hist_ms;
	if (__builtin_expect(d == 0, 1)) return;
	if (d > HIST_N) d = HIST_N;
	while (d--) {
		s_hist_ms++;
		memset(&s_hist[s_hist_ms & (HIST_N - 1u)], 0, sizeof(hist_t));
	}
	s_hist_ms = now;
}

// Software input is discarded until the device has sent a report ("Allow
// Input Before First Device Report", off by default).
static bool mouse_input_ok(void)
{
	return s_no_baseline || (kmbox_dev_ifaces() & DISP_IF_MOUSE_SEEN);
}

static bool kb_input_ok(void)
{
	return s_no_baseline || (kmbox_dev_ifaces() & DISP_IF_KB_SEEN);
}

static bool proxy_active(void)
{
#ifdef FERRUM_HAS_PROXY
	return mouse_proxy_active();
#else
	return false;
#endif
}

// =============================================================================
// Filter state sent to the merge side (phys_filter.h)
// =============================================================================

static void scale_publish(int axis, int dir)
{
	uint32_t q = (uint32_t)(((uint64_t)s_scale[axis][dir] << 16) / FERRUM_DEC_ONE);
	uint8_t b[7] = { PF_OP_SCALE, (uint8_t)axis, (uint8_t)dir,
	                 (uint8_t)q, (uint8_t)(q >> 8), (uint8_t)(q >> 16), (uint8_t)(q >> 24) };
	kmbox_send_record(ICC_TAG_PHYS_FILTER, b);
}

static void key_publish(uint8_t key, bool on)
{
	uint8_t b[7] = { PF_OP_KEY, key, on ? 1u : 0u, 0, 0, 0, 0 };
	kmbox_send_record(ICC_TAG_PHYS_FILTER, b);
}

static bool filter_nondefault(void)
{
	if (g_lock_mask || g_btn_frel || g_mod_frel || g_mouse_filter_suspend || s_kpub_n)
		return true;
	for (int a = 0; a < 3; a++)
		if (s_scale[a][0] != FERRUM_DEC_ONE || s_scale[a][1] != FERRUM_DEC_ONE) return true;
	return false;
}

// Resend everything that is not at its default, so a record dropped by a full
// link (the SPI inject link drops its oldest entry when full) is repaired.
static void filter_refresh(void)
{
	act_filter_publish();
	for (int a = 0; a < 3; a++)
		for (int d = 0; d < 2; d++)
			if (s_scale[a][d] != FERRUM_DEC_ONE) scale_publish(a, d);
	for (uint8_t i = 0; i < s_kpub_n; i++) key_publish(s_kpub[i], true);
}

// =============================================================================
// Mouse buttons (Set Button State / Click / Hardware Override)
// =============================================================================

static void btn_apply(void)
{
	uint8_t press = 0, frel = 0;
	bool timed = false;
	for (uint8_t i = 0; i < 5; i++) {
		uint8_t bit = (uint8_t)(1u << i);
		switch (s_btn[i].phase) {
		case PH_PRESS:       press |= bit; break;
		case PH_TIMED_PRESS: press |= bit; timed = true; break;
		case PH_RELEASE:     frel  |= bit; timed = true; break;
		default: break;
		}
	}
	s_btn_press = press;
	s_btn_timed = timed;
	// The forced release goes out before the button state, so the frame that
	// drops the software press already hides the physical button.
	if (frel != g_btn_frel) {
		g_btn_frel = frel;
		act_filter_publish();
	}
	g_buttons = (uint8_t)((g_buttons & ~BTN_MASK) | press);
	// Queue a report so the new state reaches the Output PC even while the
	// mouse is silent (the merge side adds the filtered physical buttons).
	kmbox_inject_mouse(0, 0, g_buttons, 0);
}

static void btn_release(uint8_t i, uint32_t now)
{
	if (s_no_btn_release) {
		s_btn[i].phase = PH_IDLE;
	} else {
		s_btn[i].phase = PH_RELEASE;
		s_btn[i].until = now + rand_ms(125, 175);
	}
}

static void btn_tick(uint32_t now)
{
	bool changed = false;
	for (uint8_t i = 0; i < 5; i++) {
		if (s_btn[i].phase < PH_TIMED_PRESS || !time_deadline_reached(now, s_btn[i].until))
			continue;
		if (s_btn[i].phase == PH_TIMED_PRESS) {
			s_btn[i].phase = PH_RELEASE;
			s_btn[i].until = now + rand_ms(125, 175);
		} else {
			s_btn[i].phase = PH_IDLE;
		}
		changed = true;
	}
	if (changed) btn_apply();
}

// =============================================================================
// Keyboard (Set Key State / Press / Hardware Override)
// =============================================================================

static int keyt_find(uint8_t key)
{
	for (uint8_t i = 0; i < s_keyt_n; i++)
		if (s_keyt[i].key == key) return i;
	return -1;
}

static void keyt_remove(int i)
{
	s_keyt[i] = s_keyt[--s_keyt_n];
}

// Recompute the forced-release set and send the changes to the merge side.
static void keyt_refresh(void)
{
	uint8_t mod = 0;
	for (uint8_t i = 0; i < s_keyt_n; i++) {
		if (s_keyt[i].phase != PH_RELEASE) continue;
		uint8_t k = s_keyt[i].key;
		if (k >= 0xE0 && k <= 0xE7) {
			mod |= (uint8_t)(1u << (k - 0xE0));
			continue;
		}
		bool have = false;
		for (uint8_t j = 0; j < s_kpub_n; j++) if (s_kpub[j] == k) have = true;
		if (!have && s_kpub_n < PF_MAX_KEYS) {
			s_kpub[s_kpub_n++] = k;
			key_publish(k, true);
		}
	}
	for (uint8_t j = 0; j < s_kpub_n; ) {
		int i = keyt_find(s_kpub[j]);
		if (i >= 0 && s_keyt[i].phase == PH_RELEASE) { j++; continue; }
		key_publish(s_kpub[j], false);
		s_kpub[j] = s_kpub[--s_kpub_n];
	}
	if (mod != g_mod_frel) {
		g_mod_frel = mod;
		act_filter_publish();
	}
}

static void keyt_set(uint8_t key, uint8_t phase, uint32_t until)
{
	int i = keyt_find(key);
	if (i < 0) {
		if (s_keyt_n >= KEY_TIMED_MAX) {
			// Table full: never leave a key stuck down.
			if (phase == PH_TIMED_PRESS) act_kb_up(key);
			return;
		}
		i = s_keyt_n++;
	}
	s_keyt[i].key = key;
	s_keyt[i].phase = phase;
	s_keyt[i].until = until;
	keyt_refresh();
}

static void key_down(uint8_t key)
{
	int i = keyt_find(key);
	if (i >= 0) { keyt_remove(i); keyt_refresh(); }
	act_kb_down(key);
}

static void key_up(uint8_t key, uint32_t now)
{
	int i = keyt_find(key);
	if (s_no_btn_release) {
		if (i >= 0) { keyt_remove(i); keyt_refresh(); }
	} else {
		// Forced release first, so the frame that drops the software key
		// already hides the physical one.
		keyt_set(key, PH_RELEASE, now + rand_ms(125, 175));
	}
	act_kb_up(key);
}

static void key_press(uint8_t key, uint32_t now)
{
	act_kb_down(key);
	keyt_set(key, PH_TIMED_PRESS, now + rand_ms(75, 125));
}

static void key_tick(uint32_t now)
{
	bool changed = false;
	for (int i = 0; i < s_keyt_n; ) {
		if (!time_deadline_reached(now, s_keyt[i].until)) { i++; continue; }
		changed = true;
		if (s_keyt[i].phase == PH_TIMED_PRESS) {
			s_keyt[i].phase = PH_RELEASE;
			s_keyt[i].until = now + rand_ms(125, 175);
			keyt_refresh();
			act_kb_up(s_keyt[i].key);
			i++;
		} else {
			keyt_remove(i);
		}
	}
	if (changed) {
		keyt_refresh();
		// Re-send so a physically held key reappears even on a silent keyboard.
		kmbox_inject_keyboard(g_kb_modifier, g_kb_keys);
	}
}

static bool phys_key_down(uint8_t key)
{
	if (key >= 0xE0 && key <= 0xE7) return (s_phys_mod >> (key - 0xE0)) & 1u;
	if (key == 0) return false;
	for (int i = 0; i < 6; i++)
		if (s_phys_keys[i] == key) return true;
	return false;
}

static bool key_force_released(uint8_t key)
{
	int i = keyt_find(key);
	return i >= 0 && s_keyt[i].phase == PH_RELEASE;
}

// =============================================================================
// Callbacks
// =============================================================================

// "Keys(k1, k2, ...)\r\n>>> " with keycodes and held modifiers (224..231),
// ascending. ferrum_fmt_keys_cb only takes the 6 keycodes, so it is done here.
static void emit_keys_cb(void)
{
	uint8_t sorted[6];
	ferrum_sort_keys(s_phys_keys, sorted);
	char buf[FERRUM_FMT_MAX];
	uint16_t n = 0;
	memcpy(buf, "Keys(", 5); n = 5;
	bool first = true;
	for (int i = 0; i < 14; i++) {
		uint8_t k;
		if (i < 6) k = sorted[i];
		else k = (s_phys_mod >> (i - 6)) & 1u ? (uint8_t)(0xE0 + i - 6) : 0;
		if (k == 0) continue;
		if (!first) { buf[n++] = ','; buf[n++] = ' '; }
		n = (uint16_t)(n + ferrum_format_int(k, &buf[n]));
		first = false;
	}
	memcpy(&buf[n], ")\r\n" FERRUM_PROMPT, 3 + FERRUM_PROMPT_LEN);
	n = (uint16_t)(n + 3 + FERRUM_PROMPT_LEN);
	emit(buf, n);
}

// =============================================================================
// Dispatch — syntax and argument validation live in ferrum_parse.c
// =============================================================================

// Software motion for catch_xy(…, true). Recorded as commanded here: the
// merge core does not report back what it sent.
static void hist_sw(int32_t dx, int32_t dy)
{
	uint32_t now = millis();
	hist_advance(now);
	hist_t *h = &s_hist[now & (HIST_N - 1u)];
	h->sx += dx; h->sy += dy;
}

static void do_move(int32_t x, int32_t y)
{
	if (s_move_mult != FERRUM_DEC_ONE) {
		// Move Multiplier: fractional remainders carry to the next move.
		s_move_acc_x += (int64_t)x * s_move_mult_q20;
		s_move_acc_y += (int64_t)y * s_move_mult_q20;
		x = q_trunc(s_move_acc_x, 20);
		y = q_trunc(s_move_acc_y, 20);
		s_move_acc_x -= (int64_t)x * (1 << 20);
		s_move_acc_y -= (int64_t)y * (1 << 20);
		if (x == 0 && y == 0) return;
	}
	int16_t dx = (int16_t)clamp(x, INT16_MIN, INT16_MAX);
	int16_t dy = (int16_t)clamp(y, INT16_MIN, INT16_MAX);
	act_move(dx, dy);
	hist_sw(dx, dy);
}

static void do_lock(const ferrum_cmd_t *c)
{
	// act_lock_* use the parser's lock order (ml..ms2, mx, my, mw = 0..7) and
	// g_lock_mask, shared with the Hurra protocol's lock_* commands.
	uint8_t which = (uint8_t)c->u.lock.which;
	uint8_t dirs = c->u.lock.dir == FERRUM_DIR_POS ? ACT_LOCK_POS :
	               c->u.lock.dir == FERRUM_DIR_NEG ? ACT_LOCK_NEG : ACT_LOCK_BOTH;
	if (c->query) emit_bool(act_lock_get(which, dirs));   // undirected: either direction
	else          act_lock_set(which, dirs, c->u.lock.state);
}

static void scale_set(int axis, int dir, uint32_t value)
{
	if (s_scale[axis][dir] == value) return;
	s_scale[axis][dir] = value;
	scale_publish(axis, dir);
}

static void do_scale(const ferrum_cmd_t *c)
{
	int axis = c->u.scale.axis;
	ferrum_dir_t dir = c->u.scale.dir;
	char b[FERRUM_FMT_MAX];
	if (c->query) {
		if (dir == FERRUM_DIR_BOTH)
			reply(b, (uint16_t)ferrum_fmt_scale_pair(b, s_scale[axis][0], s_scale[axis][1]));
		else
			reply(b, (uint16_t)ferrum_fmt_decimal(b, s_scale[axis][dir == FERRUM_DIR_POS ? 0 : 1]));
		return;
	}
	if (dir != FERRUM_DIR_NEG) scale_set(axis, 0, c->u.scale.value);
	if (dir != FERRUM_DIR_POS) scale_set(axis, 1, c->u.scale.value);
}

static void do_catch_xy(const ferrum_cmd_t *c)
{
	uint32_t now = millis();
	hist_advance(now);
	int32_t x = 0, y = 0;
	for (uint32_t i = 0; i < c->u.catch_xy.dur_ms; i++) {
		const hist_t *h = &s_hist[(now - i) & (HIST_N - 1u)];
		x += h->px; y += h->py;
		if (c->u.catch_xy.include_sw) { x += h->sx; y += h->sy; }
	}
	char b[FERRUM_FMT_MAX];
	reply(b, (uint16_t)ferrum_fmt_pair(b, x, y));
}

static void do_keys(const ferrum_cmd_t *c, uint32_t now)
{
	if (!kb_input_ok()) return;
	switch (c->kind) {
	case FERRUM_CMD_KB_DOWN:  key_down(c->u.key.key); break;
	case FERRUM_CMD_KB_UP:    key_up(c->u.key.key, now); break;
	case FERRUM_CMD_KB_PRESS: key_press(c->u.key.key, now); break;
	default:
		for (uint8_t i = 0; i < c->u.multi.count; i++) {
			uint8_t key = c->u.multi.keys[i];
			if (c->kind == FERRUM_CMD_KB_MULTIDOWN)    key_down(key);
			else if (c->kind == FERRUM_CMD_KB_MULTIUP) key_up(key, now);
			else                                       key_press(key, now);
		}
		break;
	}
}

static void do_tweak(const ferrum_cmd_t *c)
{
	uint32_t v = c->u.tweak.value;
	char b[FERRUM_FMT_MAX];
	switch (c->u.tweak.which) {
	case FERRUM_TWEAK_MOVE_MULTIPLIER:
		if (c->query) { reply(b, (uint16_t)ferrum_fmt_decimal(b, s_move_mult)); break; }
		s_move_mult = v;
		s_move_mult_q20 = (uint32_t)(((uint64_t)v << 20) / FERRUM_DEC_ONE);
		s_move_acc_x = s_move_acc_y = 0;
		break;
	case FERRUM_TWEAK_MOUSE_RENDERING:
		// The humanization here is the streaming filter on km.move (the
		// gesture residual on Board B; none on V3F, where this only reads back).
		if (c->query) { emit_bool(s_rendering); break; }
		if (s_rendering == (v != 0)) break;
		s_rendering = v != 0;
		if (!s_rendering) {
			s_saved_filter = act_get_stream_filter();
			act_set_stream_filter(NULL);
		} else {
			act_set_stream_filter(s_saved_filter);
		}
		break;
	case FERRUM_TWEAK_NO_BASELINE_FRAME:
		if (c->query) emit_bool(s_no_baseline);
		else s_no_baseline = v != 0;
		break;
	case FERRUM_TWEAK_NO_BUTTON_RELEASE:
		if (c->query) emit_bool(s_no_btn_release);
		else s_no_btn_release = v != 0;
		break;
	}
}

static bool dev_present(ferrum_dev_t dev)
{
	switch (dev) {
	case FERRUM_DEV_MOUSE:    return kmbox_dev_ifaces() & DISP_IF_MOUSE;
	case FERRUM_DEV_KEYBOARD: return kmbox_dev_ifaces() & DISP_IF_KEYBOARD;
	default:                  return false;   // no controller support
	}
}

#ifdef FERRUM_HAS_PROXY
static void do_proxy_fetch(void);
static void do_proxy_modify(const ferrum_cmd_t *c);

// While the proxy runs, the merge side applies no mouse locks / scales /
// forced releases: the proxy's output (the client's modified frames) is final.
static void proxy_filter_suspend(bool on)
{
	if (g_mouse_filter_suspend == on) return;
	g_mouse_filter_suspend = on;
	act_filter_publish();
}
#endif

static void dispatch(const ferrum_cmd_t *c)
{
	uint32_t now = millis();
	char b[FERRUM_FMT_MAX];
	switch (c->kind) {
	case FERRUM_CMD_VERSION:
		reply(b, (uint16_t)ferrum_fmt_version(b));
		break;
	case FERRUM_CMD_FERRUM_VERSION:
		reply(b, (uint16_t)ferrum_fmt_ferrum_version(b));
		break;

	// --- mouse -------------------------------------------------------------
	case FERRUM_CMD_MOVE:
		if (mouse_input_ok() && !proxy_active()) do_move(c->u.move.x, c->u.move.y);
		break;
	case FERRUM_CMD_BUTTON: {
		if (c->query) { emit_bool(s_phys_btn & c->u.button.mask); break; }  // physical state
		if (!mouse_input_ok() || proxy_active()) break;
		uint8_t i = (uint8_t)__builtin_ctz(c->u.button.mask);
		if (c->u.button.state) s_btn[i].phase = PH_PRESS;
		else btn_release(i, now);
		btn_apply();
		break;
	}
	case FERRUM_CMD_CLICK: {
		if (!mouse_input_ok() || proxy_active()) break;
		uint8_t i = c->u.click.button;
		s_btn[i].phase = PH_TIMED_PRESS;   // overrides any press / release in place
		s_btn[i].until = now + rand_ms(75, 125);
		btn_apply();
		break;
	}
	case FERRUM_CMD_WHEEL:
		if (mouse_input_ok() && !proxy_active())
			kmbox_inject_mouse(0, 0, g_buttons,
			                   (int8_t)clamp(c->u.wheel.amount, INT8_MIN, INT8_MAX));
		break;
	case FERRUM_CMD_LOCK:     do_lock(c); break;
	case FERRUM_CMD_SCALE:    do_scale(c); break;
	case FERRUM_CMD_CATCH_XY: do_catch_xy(c); break;

	// --- keyboard ----------------------------------------------------------
	case FERRUM_CMD_KB_DOWN:
	case FERRUM_CMD_KB_UP:
	case FERRUM_CMD_KB_PRESS:
	case FERRUM_CMD_KB_MULTIDOWN:
	case FERRUM_CMD_KB_MULTIUP:
	case FERRUM_CMD_KB_MULTIPRESS:
		do_keys(c, now);
		break;
	case FERRUM_CMD_KB_ISDOWN:
		emit_bool(c->u.key.valid && phys_key_down(c->u.key.key));
		break;
	case FERRUM_CMD_KB_MASK:
		// The mask table is the physical-key mask the merge side enforces.
		if (c->query) emit_bool(act_kb_mask_get(c->u.mask.key) != 0);
		else          act_phys_mask_publish(1, c->u.mask.key, c->u.mask.state != 0);
		break;
	case FERRUM_CMD_INIT:
		// Spec "Clear Locks": clears every keyboard mask, nothing else.
		act_phys_mask_publish(3, 0, false);
		break;

	// --- callbacks / echo --------------------------------------------------
	case FERRUM_CMD_CB_BUTTONS:
		if (c->query) emit_bool(s_cb_buttons); else s_cb_buttons = c->u.cb.enable;
		break;
	case FERRUM_CMD_CB_AXES:
		if (c->query) emit_bool(s_cb_axes); else s_cb_axes = c->u.cb.enable;
		break;
	case FERRUM_CMD_CB_KEYS:
		if (c->query) emit_bool(s_cb_keys); else s_cb_keys = c->u.cb.enable;
		break;
	case FERRUM_CMD_CB_CTRL_AXES:
		if (c->query) emit_bool(s_cb_ctrl_axes); else s_cb_ctrl_axes = c->u.cb.enable;
		break;
	case FERRUM_CMD_CB_CTRL_BUTTONS:
		if (c->query) emit_bool(s_cb_ctrl_buttons); else s_cb_ctrl_buttons = c->u.cb.enable;
		break;
	case FERRUM_CMD_ECHO:
		if (c->query) emit_bool(s_echo); else s_echo = c->u.cb.enable;
		break;

	// --- devices -----------------------------------------------------------
	case FERRUM_CMD_HAS_DEVICE:
		emit_bool(dev_present(c->u.has.dev));
		break;
	case FERRUM_CMD_DEVICE_ID: {
		// Spec defaults when no mouse is connected: VID 046d, PID c53f.
		uint16_t vid = 0x046d, pid = 0xc53f;
		if (dev_present(FERRUM_DEV_MOUSE)) (void)kmbox_dev_ids(&vid, &pid);
		reply(b, (uint16_t)ferrum_fmt_device_id(b, c->u.device_id.pid,
		                                       c->u.device_id.pid ? pid : vid));
		break;
	}
	case FERRUM_CMD_CONTROLLER:
		// No gamepad support on this firmware: the state reads as idle and
		// overrides are discarded, as for any command sent to a device type
		// that isn't connected.
		if (c->query) {
			static const int32_t axes[FERRUM_CAXIS__COUNT];
			reply(b, (uint16_t)ferrum_fmt_controller(b, 0, axes));
		}
		break;

	// --- ferrum.* ----------------------------------------------------------
	case FERRUM_CMD_OUTPUT:
		// Unavailable: the frames reach the Output PC from the merge core
		// (V5F, or Board A), which has no path back to this core for them.
		// The setting stays off and no output lines are sent.
		if (c->query) emit_bool(false);
		break;
	case FERRUM_CMD_TWEAK:           do_tweak(c); break;
	case FERRUM_CMD_SETTINGS_LOCKED: emit_bool(false); break;   // never locked here
	case FERRUM_CMD_SERIAL:
		// Unavailable: the device's string descriptors are captured and served
		// on the merge core. As for a missing device: no response, no change.
		break;

	// --- Mouse Proxy -------------------------------------------------------
#ifdef FERRUM_HAS_PROXY
	case FERRUM_CMD_PROXY_START:
		if (mouse_input_ok()) {
			mouse_proxy_start(c->u.proxy_start.window);
			proxy_filter_suspend(mouse_proxy_active());
		}
		break;
	case FERRUM_CMD_PROXY_FETCH:  do_proxy_fetch(); break;
	case FERRUM_CMD_PROXY_MODIFY: do_proxy_modify(c); break;
	case FERRUM_CMD_PROXY_STOP:
		mouse_proxy_stop();
		proxy_filter_suspend(false);
		break;
#else
	// Unavailable without physical reports on this core: the proxy never
	// starts, so fetch returns the empty list and modify / stop do nothing.
	case FERRUM_CMD_PROXY_FETCH:
		reply(b, (uint16_t)ferrum_fmt_fetch_begin(b));
		reply(b, (uint16_t)ferrum_fmt_fetch_end(b));
		break;
#endif

	// --- Hurra / legacy extensions ----------------------------------------
	case FERRUM_CMD_BAUD:  kmbox_set_baud(c->u.baud.baud); break;
	default:
		// FERRUM_CMD_HUMAN: there is no adjustable humanization level here.
		break;
	}
}

// =============================================================================
// Mouse Proxy commands
// =============================================================================

#ifdef FERRUM_HAS_PROXY
static void fetch_frame(void *ctx, bool first, int16_t x, int16_t y, int8_t w, uint8_t btn)
{
	(void)ctx;
	char b[FERRUM_FMT_MAX];
	reply(b, (uint16_t)ferrum_fmt_fetch_frame(b, first, x, y, w, btn));
}

static void do_proxy_fetch(void)
{
	char b[FERRUM_FMT_MAX];
	reply(b, (uint16_t)ferrum_fmt_fetch_begin(b));
	if (mouse_proxy_active())
		mouse_proxy_fetch(fetch_frame, NULL);
	reply(b, (uint16_t)ferrum_fmt_fetch_end(b));
}

static void do_proxy_modify(const ferrum_cmd_t *c)
{
	if (!mouse_proxy_active()) return;
	// The list must match the last fetch exactly in length; otherwise it is
	// ignored and the fetched frames stay waiting for a correct modify.
	if (!mouse_proxy_modify_begin(c->u.proxy_modify.count)) return;
	ferrum_frame_iter_t it;
	ferrum_frame_t f;
	ferrum_frames_begin(&it, c);
	uint16_t i = 0;
	while (ferrum_frames_next(&it, &f))
		mouse_proxy_modify_frame(i++, f.x, f.y, f.scroll, f.buttons);
	mouse_proxy_modify_end();
}
#endif

// =============================================================================
// Public API
// =============================================================================

void ferrum_init(void)
{
	ferrum_line_reset(&s_line);
	s_echo = false;
	s_emit_ok = true;
	s_cb_buttons = s_cb_axes = s_cb_keys = s_cb_ctrl_axes = s_cb_ctrl_buttons = false;
	s_phys_btn = 0; s_phys_mod = 0;
	memset(s_phys_keys, 0, sizeof(s_phys_keys));
	for (int a = 0; a < 3; a++) s_scale[a][0] = s_scale[a][1] = FERRUM_DEC_ONE;
	memset(s_btn, 0, sizeof(s_btn));
	s_btn_press = 0; s_btn_timed = false;
	s_keyt_n = 0; s_kpub_n = 0;
	g_btn_frel = 0; g_mod_frel = 0; g_mouse_filter_suspend = false;
	memset(s_hist, 0, sizeof(s_hist));
	s_hist_ms = millis();
	s_refresh_ms = s_hist_ms;
	s_rng ^= s_hist_ms * 2654435761u;
	if (!s_rng) s_rng = 0x9E3779B9u;
	s_move_mult = FERRUM_DEC_ONE; s_move_mult_q20 = 1u << 20;
	s_move_acc_x = s_move_acc_y = 0;
	s_rendering = true; s_saved_filter = NULL;
	s_no_baseline = false; s_no_btn_release = false;
#ifdef FERRUM_HAS_PROXY
	mouse_proxy_stop();
#endif
}

void ferrum_reset(void)
{
	ferrum_line_reset(&s_line);
}

void ferrum_set_tx(ferrum_tx_fn tx)
{
	s_tx = tx;
}

void ferrum_tick(void)
{
	// Poll-loop entry point: timed button / key phases, and the periodic
	// resend of a non-default filter state. Each early-outs when idle.
	uint32_t now = millis();
	if (__builtin_expect(now - s_refresh_ms >= FILTER_REFRESH_MS, 0)) {
		s_refresh_ms = now;
		if (filter_nondefault()) filter_refresh();
	}
	if (__builtin_expect(!s_btn_timed && !s_keyt_n, 1)) return;
	if (s_btn_timed) btn_tick(now);
	if (s_keyt_n) key_tick(now);
}

// Run one complete line. Spec "Command Syntax": JUNK lines are discarded with
// no output; otherwise the line is echoed once (when echo is on), every
// command runs in order, only the result of the LAST command that produces a
// result is sent, then the prompt.
static void run_line(const char *line, uint16_t len)
{
	if (ferrum_parse_begin(&s_ps, line, len) != FERRUM_PARSE_OK) return;

	// Pre-scan: which command's result survives, and what echo state the
	// line ends in (km.echo takes effect immediately, so "km.echo(0)" is not
	// echoed and gets no prompt).
	ferrum_cmd_t cmd;
	ferrum_parse_status_t st;
	uint8_t idx = 0, last = 0xFF;
	bool echo = s_echo;
	while (ferrum_parse_next(&s_ps, &cmd, &st)) {
		if (st == FERRUM_PARSE_OK) {
			if (ferrum_cmd_has_result(&cmd)) last = idx;
			if (cmd.kind == FERRUM_CMD_ECHO && !cmd.query) echo = cmd.u.cb.enable;
		}
		idx++;
	}
	ferrum_parse_rewind(&s_ps);

	if (echo) { emit(line, len); emit("\r\n", 2); }
	idx = 0;
	while (ferrum_parse_next(&s_ps, &cmd, &st)) {
		s_emit_ok = (idx == last);
		if (st == FERRUM_PARSE_OK) dispatch(&cmd);
		idx++;
	}
	s_emit_ok = true;
	if (s_echo) emit(FERRUM_PROMPT, FERRUM_PROMPT_LEN);
}

void ferrum_feed_byte(uint8_t b)
{
	// Line framing, including the idle-gap reset that drops a partial line
	// left by a wrong-baud burst (FERRUM_IDLE_GAP_MS), lives in ferrum_parse.
	const char *line;
	uint16_t len;
	if (ferrum_line_feed(&s_line, b, millis(), &line, &len)) run_line(line, len);
}

// =============================================================================
// Physical input hooks (Board B: every captured report, as the device sent it)
// =============================================================================

void ferrum_phys_mouse(uint8_t btn, int32_t x, int32_t y, int32_t w,
                       bool xy_here, bool wheel_here)
{
	if (!wheel_here) w = 0;
	if (xy_here && (x | y)) {
		uint32_t now = millis();
		hist_advance(now);
		hist_t *h = &s_hist[now & (HIST_N - 1u)];
		h->px += x; h->py += y;
	}
	// Axis callback: physical input, before locks and scales, only when an
	// axis actually carries input.
	if (__builtin_expect(s_cb_axes, 0) && (x | y | w)) {
		char buf[FERRUM_FMT_MAX];
		emit(buf, (uint16_t)ferrum_fmt_axes_cb(buf, x, y, w));
	}
	if (!xy_here) return;
	uint8_t nb = btn & BTN_MASK, ob = s_phys_btn & BTN_MASK;
	if (__builtin_expect(nb != ob, 0)) {
		// Hardware Override: physically releasing a button the software
		// holds hands it back to the user.
		uint8_t take = (uint8_t)(ob & ~nb & s_btn_press);
		if (take) {
			for (uint8_t i = 0; i < 5; i++)
				if (take & (1u << i)) s_btn[i].phase = PH_IDLE;
			btn_apply();
		}
		if (s_cb_buttons) {
			char buf[FERRUM_FMT_MAX];
			emit(buf, (uint16_t)ferrum_fmt_buttons_cb(buf, nb));
		}
	}
	s_phys_btn = btn;
}

void ferrum_phys_keyboard(uint8_t mod, const uint8_t keys[6])
{
	if (__builtin_expect(mod == s_phys_mod && memcmp(keys, s_phys_keys, 6) == 0, 1))
		return;
	// Hardware Override: physically releasing a key the software holds hands
	// it back to the user.
	uint8_t rel_mod = (uint8_t)(s_phys_mod & ~mod);
	for (int i = 0; i < 8; i++) {
		uint8_t k = (uint8_t)(0xE0 + i);
		if ((rel_mod >> i) & 1u && act_kb_isdown(k) && !key_force_released(k)) act_kb_up(k);
	}
	for (int i = 0; i < 6; i++) {
		uint8_t k = s_phys_keys[i];
		if (!k) continue;
		bool still = false;
		for (int j = 0; j < 6; j++) if (keys[j] == k) still = true;
		if (!still && act_kb_isdown(k)) {
			int t = keyt_find(k);
			if (t >= 0) { keyt_remove(t); keyt_refresh(); }
			act_kb_up(k);
		}
	}
	s_phys_mod = mod;
	memcpy(s_phys_keys, keys, 6);
	if (s_cb_keys) emit_keys_cb();
}
