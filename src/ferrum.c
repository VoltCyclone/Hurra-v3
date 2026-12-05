// src/ferrum.c — Ferrum ASCII protocol front end
//
// Implements the documented text API:
//   km.<name>(<args>)\r\n      (or trailing \n)
//   m(x, y)\r\n                (alias for km.move)
// Reads reply value\r\n; writes reply nothing; junk is silently dropped.
// No echo, no >>> prompt.  Callbacks (km.buttons/axes/keys) emit
// unsolicited lines from the HID merge hot-path.
//
// Line framing, syntax and argument validation come from the shared
// ferrum-parser library (src/third_party/ferrum-parser); this file maps
// parsed commands onto act_* and owns the callback / catch_xy state.
//
// Hot-path discipline: ferrum_notify_* must early-out when the callback
// is disabled (one branch).  No printf/sprintf/atoi — keeps newlib bloat
// out of the firmware image.

#include "ferrum.h"
#include "ferrum_parse.h"
#include "actions.h"
#include "kmbox.h"
#include "time_deadline.h"
#include <string.h>

extern uint32_t millis(void);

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
// Off by default: clients open this UART directly (Legacy-API compatible).
static bool s_echo;

// --- callback enable flags ---------------------------------------------------
static uint8_t s_cb_buttons;
static uint8_t s_cb_axes;
static uint8_t s_cb_keys;

// --- catch_xy state ----------------------------------------------------------
static struct {
	bool     active;
	uint32_t deadline;
	int32_t  accum_x;
	int32_t  accum_y;
} s_catch;

// --- last-seen keys for keys callback dedup ----------------------------------
static uint8_t s_last_keys[6];

// --- last-seen buttons bitmap for buttons callback dedup ---------------------
static uint8_t s_last_buttons;

// =============================================================================
// Reply helpers
// =============================================================================

static void emit_bool(bool v)
{
	char b[FERRUM_FMT_MAX];
	reply(b, (uint16_t)ferrum_fmt_bool(b, v));
}

// Emit and zero the catch_xy accumulator.  Caller must own s_catch.active;
// this helper does not flip the flag (the call sites differ on whether the
// state should remain active).
static void emit_catch_result(void)
{
	char b[FERRUM_FMT_MAX];
	emit(b, (uint16_t)ferrum_fmt_pair(b, s_catch.accum_x, s_catch.accum_y));
	s_catch.accum_x = 0;
	s_catch.accum_y = 0;
}

static int32_t clamp(int32_t v, int32_t lo, int32_t hi)
{
	return v < lo ? lo : v > hi ? hi : v;
}

// Cheap deterministic-ish jitter for HID-style press timing (75..125 ms).
static uint32_t press_delay(void)
{
	return 75u + (millis() % 51u);
}

static uint8_t *cb_flag(ferrum_cmd_kind_t kind)
{
	switch (kind) {
	case FERRUM_CMD_CB_BUTTONS: return &s_cb_buttons;
	case FERRUM_CMD_CB_AXES:    return &s_cb_axes;
	default:                    return &s_cb_keys;
	}
}

// =============================================================================
// Dispatch — syntax and argument validation live in ferrum_parse.c
// =============================================================================

static void dispatch(const ferrum_cmd_t *c)
{
	switch (c->kind) {
	case FERRUM_CMD_VERSION: {
		char b[FERRUM_FMT_MAX];
		reply(b, (uint16_t)ferrum_fmt_version(b));
		break;
	}
	case FERRUM_CMD_MOVE:
		act_move((int16_t)clamp(c->u.move.x, INT16_MIN, INT16_MAX),
		         (int16_t)clamp(c->u.move.y, INT16_MIN, INT16_MAX));
		break;
	case FERRUM_CMD_BUTTON:
		if (c->query) emit_bool(g_buttons & c->u.button.mask);
		else          act_button_set(c->u.button.mask, c->u.button.state);
		break;
	case FERRUM_CMD_CLICK:
		act_click((uint8_t)(c->u.click.button + 1), 1, 0);
		break;
	case FERRUM_CMD_WHEEL:
		kmbox_inject_mouse(0, 0, g_buttons,
		                   (int8_t)clamp(c->u.wheel.amount, INT8_MIN, INT8_MAX));
		break;
	case FERRUM_CMD_CATCH_XY:
		// Re-entrant call: emit the prior request's accumulator so the
		// original caller's read still completes — real Ferrum behaviour.
		if (s_catch.active) {
			emit_catch_result();
			s_catch.active = false;
		}
		s_catch.accum_x = 0;
		s_catch.accum_y = 0;
		s_catch.deadline = millis() + c->u.catch_xy.dur_ms;
		s_catch.active = true;
		break;
	case FERRUM_CMD_KB_DOWN:   act_kb_down(c->u.key.key); break;
	case FERRUM_CMD_KB_UP:     act_kb_up(c->u.key.key); break;
	case FERRUM_CMD_KB_PRESS:  act_kb_press(c->u.key.key, press_delay()); break;
	case FERRUM_CMD_KB_ISDOWN: emit_bool(act_kb_isdown(c->u.key.key)); break;
	case FERRUM_CMD_KB_MULTIDOWN:
	case FERRUM_CMD_KB_MULTIUP:
	case FERRUM_CMD_KB_MULTIPRESS:
		for (uint8_t i = 0; i < c->u.multi.count; i++) {
			uint8_t key = c->u.multi.keys[i];
			if (c->kind == FERRUM_CMD_KB_MULTIDOWN)    act_kb_down(key);
			else if (c->kind == FERRUM_CMD_KB_MULTIUP) act_kb_up(key);
			else                                       act_kb_press(key, press_delay());
		}
		break;
	case FERRUM_CMD_KB_MASK:
		if (c->query) emit_bool(act_kb_mask_get(c->u.mask.key) != 0);
		else          act_kb_mask(c->u.mask.key, c->u.mask.state);
		break;
	case FERRUM_CMD_INIT:
		act_init();
		act_kb_init();  // also flush a zero HID keyboard report
		break;
	case FERRUM_CMD_CB_BUTTONS:
	case FERRUM_CMD_CB_AXES:
	case FERRUM_CMD_CB_KEYS: {
		uint8_t *flag = cb_flag(c->kind);
		if (c->query) {
			emit_bool(*flag);
			break;
		}
		*flag = c->u.cb.enable;
		if (flag == &s_cb_keys) {
			// Force re-emit on next observation.
			memset(s_last_keys, 0xFF, sizeof(s_last_keys));
		}
		break;
	}
	case FERRUM_CMD_ECHO:
		if (c->query) emit_bool(s_echo);
		else          s_echo = c->u.cb.enable;
		break;
	case FERRUM_CMD_BAUD:  kmbox_set_baud(c->u.baud.baud); break;
	case FERRUM_CMD_LOCK: {
		// ferrum_lock_t order (ml, mr, mm, ms1, ms2, mx, my) is the
		// g_lock_mask bit order.
		uint16_t bit = (uint16_t)(1u << c->u.lock.which);
		if (c->query)              emit_bool(g_lock_mask & bit);
		else if (c->u.lock.state)  g_lock_mask |= bit;
		else                       g_lock_mask &= (uint16_t)~bit;
		break;
	}
	default:
		// HUMAN (humanization is always on here) and anything else —
		// silent drop.
		break;
	}
}

// =============================================================================
// Public API
// =============================================================================

void ferrum_init(void)
{
	ferrum_line_reset(&s_line);
	s_cb_buttons = 0;
	s_cb_axes = 0;
	s_cb_keys = 0;
	memset(&s_catch, 0, sizeof(s_catch));
	memset(s_last_keys, 0, sizeof(s_last_keys));
	s_last_buttons = 0;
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
	// Poll-loop entry point — drives the catch_xy deadline check
	// independent of UART RX activity.  Without this, a host that calls
	// km.catch_xy(dur) and then idles would never see the reply.
	if (__builtin_expect(!s_catch.active, 1)) return;
	if (!time_deadline_reached(millis(), s_catch.deadline)) return;
	emit_catch_result();
	s_catch.active = false;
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
	uint32_t now = millis();

	// catch_xy: emit result when timer expires.  Belt-and-braces — also
	// covered by ferrum_tick() from the poll loop, but checking here lets
	// us emit immediately when the host pokes us with new bytes.
	if (__builtin_expect(s_catch.active, 0) && time_deadline_reached(now, s_catch.deadline)) {
		emit_catch_result();
		s_catch.active = false;
	}

	// Line framing, including the idle-gap reset that drops a partial line
	// left by a wrong-baud burst (FERRUM_IDLE_GAP_MS), lives in ferrum_parse.
	const char *line;
	uint16_t len;
	if (ferrum_line_feed(&s_line, b, now, &line, &len)) run_line(line, len);
}

// =============================================================================
// Callback hooks (HID merge hot-path)
// =============================================================================

void ferrum_notify_buttons(uint8_t buttons_bitmap)
{
	if (__builtin_expect(s_cb_buttons == 0, 1)) return;
	// Dedup: a 1 kHz mouse with no button changes would otherwise flood
	// the TX ring at the HID poll rate.  Mirrors the keys callback.
	if (buttons_bitmap == s_last_buttons) return;
	s_last_buttons = buttons_bitmap;
	// "km.<bitmap_byte>\r\n" — single binary byte after "km."
	char buf[FERRUM_FMT_MAX];
	emit(buf, (uint16_t)ferrum_fmt_buttons_cb(buf, buttons_bitmap));
}

void ferrum_notify_axes(int16_t dx, int16_t dy, int8_t scroll)
{
	// catch_xy accumulator: runs even when callback disabled.
	if (__builtin_expect(s_catch.active, 0)) {
		s_catch.accum_x += dx;
		s_catch.accum_y += dy;
	}

	if (__builtin_expect(s_cb_axes == 0, 1)) return;
	char buf[FERRUM_FMT_MAX];
	emit(buf, (uint16_t)ferrum_fmt_axes_cb(buf, dx, dy, scroll));
}

void ferrum_notify_keys(const uint8_t keys[6])
{
	if (__builtin_expect(s_cb_keys == 0, 1)) return;

	// Sorted copy for dedup: empty slots (0) sort first and are skipped
	// by the formatter.
	uint8_t sorted[6];
	ferrum_sort_keys(keys, sorted);
	if (memcmp(sorted, s_last_keys, 6) == 0) return;
	memcpy(s_last_keys, sorted, 6);

	char buf[FERRUM_FMT_MAX];
	emit(buf, (uint16_t)ferrum_fmt_keys_cb(buf, sorted));
}
