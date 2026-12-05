// src/actions.c — transport-agnostic injection actions (mouse + keyboard state)

#include "actions.h"
#include "kmbox.h"
#include "icc.h"            // ICC_TAG_PHYS_* record tags
#include <string.h>
#include <limits.h>
#include "time_deadline.h"

extern uint32_t millis(void);

// Mouse + keyboard state
uint8_t  g_buttons;
uint8_t  g_kb_modifier;
uint8_t  g_kb_keys[6];
int32_t  g_pos_x, g_pos_y;
uint16_t g_lock_mask;
uint16_t g_phys_mask;   // physical-input suppression (see actions.h PHYS_MASK_*)
uint8_t  g_btn_frel;    // force-released buttons (protocol-owned timing)
uint8_t  g_mod_frel;    // force-released modifiers
bool     g_mouse_filter_suspend;

typedef struct {
	uint8_t  button;
	uint8_t  remaining;
	uint32_t delay_ms;
	uint32_t next_at;
	bool     pressed;
} act_click_sched_t;

static act_click_sched_t g_click_sched;
// The authoritative keyboard state lives on V3F. Expire here and send a fresh
// snapshot; clearing only V5F's overlay would resurrect the key on the next down.
static struct { uint8_t key; uint32_t at; } g_kb_release[14];
static uint8_t g_kb_release_count;
static void act_kb_release_tick(void);
static uint8_t  g_masked_keys[ACT_MAX_DISABLED_KEYS];
static uint8_t  g_masked_modes[ACT_MAX_DISABLED_KEYS];
static uint8_t  g_masked_count;

static bool s_invert_x = false;
static bool s_invert_y = false;
static bool s_swap_xy  = false;

// ── motion program state ─────────────────────────────────────────────────────
// Endpoint and control points are relative to the program's start. Each tick
// emits the integer increment toward curve(t), so rounding never accumulates.
typedef enum { MOTION_NONE = 0, MOTION_LINEAR, MOTION_BEZIER } motion_kind_t;
static struct {
	motion_kind_t kind;
	uint32_t start_ms;
	uint32_t dur_ms;
	int32_t  ex, ey;        // endpoint delta (counts)
	int32_t  c1x, c1y;      // bezier control point 1 (counts)
	int32_t  c2x, c2y;      // bezier control point 2 (counts)
	int32_t  emit_x, emit_y; // counts already emitted toward the path
} g_motion;

static const act_stream_filter_t *s_stream_filter;   /* NULL = passthrough */

void act_set_stream_filter(const act_stream_filter_t *f) { s_stream_filter = f; }
const act_stream_filter_t *act_get_stream_filter(void) { return s_stream_filter; }

static uint8_t btn_idx_to_mask(uint8_t idx)
{
	if (idx >= 1 && idx <= 5)
		return 1u << (idx - 1);
	return 0;
}

void act_init(void)
{
	g_buttons = 0;
	g_kb_modifier = 0;
	memset(g_kb_keys, 0, sizeof(g_kb_keys));
	g_pos_x = 0;
	g_pos_y = 0;
	g_lock_mask = 0;
	g_phys_mask = 0;
	g_btn_frel = 0;
	g_mod_frel = 0;
	g_mouse_filter_suspend = false;
	memset(&g_click_sched, 0, sizeof(g_click_sched));
	memset(&g_motion, 0, sizeof(g_motion));
	g_masked_count = 0;
	g_kb_release_count = 0;
}

int8_t act_button_set(uint8_t mask, uint8_t action)
{
	if (action == 0) {
		g_buttons &= ~mask;
		kmbox_inject_mouse(0, 0, g_buttons, 0);
	} else if (action == 1) {
		g_buttons |= mask;
		kmbox_inject_mouse(0, 0, g_buttons, 0);
	} else if (action == 2) {
		g_buttons &= ~mask;
	} else {
		return -1;
	}
	return 0;
}

void act_click(uint8_t button_1based, uint8_t count, uint32_t delay_ms)
{
	uint8_t mask = btn_idx_to_mask(button_1based);
	if (mask == 0 || count == 0) return;
    if (delay_ms > INT32_MAX) delay_ms = INT32_MAX;

	// Cancel any in-flight click sequence so overlapping clicks don't interleave.
	// If the previous sequence left a button pressed, release it first so it
	// can't stay stuck down when the new click targets a different button.
	if (g_click_sched.button != 0 && g_click_sched.pressed) {
		uint8_t old_mask = btn_idx_to_mask(g_click_sched.button);
		if (old_mask && old_mask != mask) {
			g_buttons &= ~old_mask;
			kmbox_inject_mouse(0, 0, g_buttons, 0);
		}
	}
	memset(&g_click_sched, 0, sizeof(g_click_sched));

	g_buttons |= mask;
	kmbox_inject_mouse(0, 0, g_buttons, 0);

	// Schedule the release. For multi-click, act_click_tick() re-presses until
	// remaining reaches zero, keeping g_buttons and the injected report in sync.
	// Single- and multi-click both route through the tick now (this replaces the
	// old count==1 -> kmbox_schedule_click_release path), so every command pump
	// MUST step it or clicks never release. Both pumps do so via act_tick()
	// (which calls act_motion_tick() + act_click_tick()): kmbox_cmd_poll() on
	// V3F, and the two_board.c BOARD_ROLE_HOST command stage.
	g_click_sched.button = button_1based;
	g_click_sched.remaining = count - 1;
	g_click_sched.delay_ms = delay_ms;
	g_click_sched.next_at = millis() + delay_ms;
	g_click_sched.pressed = true;
}

void act_click_tick(void)
{
	if (g_click_sched.button == 0) return;

	uint32_t now = millis();
	// Wrap-safe deadline check (matches act_motion_tick's subtraction idiom):
	// a plain `now < next_at` would stick a click for ~49 days across the
	// 32-bit millis() wrap if next_at was computed just before the rollover.
	if ((int32_t)(now - g_click_sched.next_at) < 0) return;

	uint8_t mask = btn_idx_to_mask(g_click_sched.button);
	if (g_click_sched.pressed) {
		// Release the button now.
		g_buttons &= ~mask;
		kmbox_inject_mouse(0, 0, g_buttons, 0);
		if (g_click_sched.remaining == 0) {
			memset(&g_click_sched, 0, sizeof(g_click_sched));
			return;
		}
		g_click_sched.remaining--;
		g_click_sched.pressed = false;
		g_click_sched.next_at = now + g_click_sched.delay_ms;
	} else {
		// Re-press for the next click in the sequence.
		g_buttons |= mask;
		kmbox_inject_mouse(0, 0, g_buttons, 0);
		g_click_sched.pressed = true;
		g_click_sched.next_at = now + g_click_sched.delay_ms;
	}
}

// Unified per-iteration actions pump: steps both the in-flight auto-move
// trajectory and the click sequence. Every command-protocol poll loop must call
// this once per iteration (km.move/km.click programs only advance here, and
// clicks only release here). Routing all pumps through one entry point keeps
// them from drifting — a pump that called act_motion_tick() but forgot
// act_click_tick() would leave clicks stuck down.
void act_tick(void)
{
	act_motion_tick();
	act_click_tick();
    act_kb_release_tick();
}

// Core mover: applies swap/invert transforms and injects. Shared by act_move and
// the motion-program tick. Does not cancel the motion program, so the tick can
// drive it without self-aborting.
static void act_move_raw(int16_t dx, int16_t dy)
{
	if (s_swap_xy)  { int16_t t = dx; dx = dy; dy = t; }
	if (s_invert_x) dx = (int16_t)-dx;
	if (s_invert_y) dy = (int16_t)-dy;
    int64_t px = (int64_t)g_pos_x + dx, py = (int64_t)g_pos_y + dy;
    g_pos_x = px > INT32_MAX ? INT32_MAX : px < INT32_MIN ? INT32_MIN : (int32_t)px;
    g_pos_y = py > INT32_MAX ? INT32_MAX : py < INT32_MIN ? INT32_MIN : (int32_t)py;
	kmbox_inject_mouse(dx, dy, g_buttons, 0);
}

void act_move(int16_t dx, int16_t dy)
{
	// A manual move overrides any in-flight trajectory.
	g_motion.kind = MOTION_NONE;
	if (s_stream_filter) s_stream_filter->apply(dx, dy, &dx, &dy);
	act_move_raw(dx, dy);
}

// Search every slot for an existing key before filling a hole. Otherwise a
// released earlier slot can create duplicate keys and make key-up leave one held.
static bool kb_insert(uint8_t key)
{
    int free_slot = -1;
    for (int i = 0; i < 6; i++) {
        if (g_kb_keys[i] == key) return true;
        if (g_kb_keys[i] == 0 && free_slot < 0) free_slot = i;
    }
    if (free_slot < 0) return false;
    g_kb_keys[free_slot] = key;
    return true;
}

static void kb_cancel_release(uint8_t key)
{
    for (uint8_t i = 0; i < g_kb_release_count; i++) {
        if (g_kb_release[i].key == key) {
            g_kb_release[i] = g_kb_release[--g_kb_release_count];
            return;
        }
    }
}

int8_t act_kb_down(uint8_t key)
{
    if (!key) return -1;
    kb_cancel_release(key);
    if (key >= 0xE0 && key <= 0xE7) g_kb_modifier |= (1u << (key - 0xE0));
    else if (!kb_insert(key)) return -1;
    kmbox_inject_keyboard(g_kb_modifier, g_kb_keys);
    return 0;
}

void act_kb_up(uint8_t key)
{
    kb_cancel_release(key);
	if (key >= 0xE0 && key <= 0xE7) {
		g_kb_modifier &= ~(1u << (key - 0xE0));
	} else {
		for (int i = 0; i < 6; i++) {
			if (g_kb_keys[i] == key) { g_kb_keys[i] = 0; break; }
		}
	}
	kmbox_inject_keyboard(g_kb_modifier, g_kb_keys);
}

void act_kb_press(uint8_t key, uint32_t delay_ms)
{
    if (!key) return;
    if (key >= 0xE0 && key <= 0xE7) g_kb_modifier |= (1u << (key - 0xE0));
    else if (!kb_insert(key)) return;
    kmbox_inject_keyboard(g_kb_modifier, g_kb_keys);
    kb_cancel_release(key);
    if (g_kb_release_count < 14) {
        if (delay_ms > INT32_MAX) delay_ms = INT32_MAX;
        g_kb_release[g_kb_release_count].key = key;
        g_kb_release[g_kb_release_count++].at = millis() + delay_ms;
    }
}

static void act_kb_release_tick(void)
{
    uint32_t now = millis();
    for (uint8_t i = 0; i < g_kb_release_count; ) {
        if (time_deadline_reached(now, g_kb_release[i].at)) {
            uint8_t key = g_kb_release[i].key;
            act_kb_up(key); // removes this release and publishes the updated state
        } else i++;
    }
}

uint8_t act_kb_isdown(uint8_t key)
{
	if (key >= 0xE0 && key <= 0xE7)
		return (g_kb_modifier & (1u << (key - 0xE0))) ? 1 : 0;
	for (int i = 0; i < 6; i++)
		if (g_kb_keys[i] == key) return 1;
	return 0;
}

void act_kb_init(void)
{
    g_kb_release_count = 0;
	g_kb_modifier = 0;
	memset(g_kb_keys, 0, sizeof(g_kb_keys));
	kmbox_inject_keyboard(0, g_kb_keys);
}

void act_kb_mask(uint8_t key, uint8_t mode)
{
	if (mode == 0) {
		for (uint8_t i = 0; i < g_masked_count; i++) {
			if (g_masked_keys[i] == key) {
				g_masked_keys[i] = g_masked_keys[--g_masked_count];
				g_masked_modes[i] = g_masked_modes[g_masked_count];
				break;
			}
		}
	} else {
		for (uint8_t i = 0; i < g_masked_count; i++) {
			if (g_masked_keys[i] == key) {
				g_masked_modes[i] = mode;
				return;
			}
		}
		if (g_masked_count < ACT_MAX_DISABLED_KEYS) {
			g_masked_keys[g_masked_count] = key;
			g_masked_modes[g_masked_count] = mode;
			g_masked_count++;
		}
	}
}

void act_kb_mask_clear(void)
{
	g_masked_count = 0;
}

uint8_t act_kb_mask_get(uint8_t key)
{
	for (uint8_t i = 0; i < g_masked_count; i++) {
		if (g_masked_keys[i] == key) return g_masked_modes[i];
	}
	return 0;
}

void act_wheel(int8_t ticks)
{
	kmbox_inject_mouse(0, 0, g_buttons, ticks);
}

bool act_get_invert_x(void) { return s_invert_x; }
void act_set_invert_x(bool on) { s_invert_x = on; }
bool act_get_invert_y(void) { return s_invert_y; }
void act_set_invert_y(bool on) { s_invert_y = on; }
bool act_get_swap_xy(void)  { return s_swap_xy; }
void act_set_swap_xy(bool on) { s_swap_xy = on; }

// ── physical-input masking ───────────────────────────────────────────────────
void act_phys_mask_mouse(uint8_t code, bool enable)
{
	if (code > PHYS_MASK_WHEEL) return;
	uint16_t bit = (uint16_t)(1u << code);
	if (enable) g_phys_mask |= bit;
	else        g_phys_mask &= (uint16_t)~bit;
}

void act_phys_mask_key(uint8_t hid_key, bool enable)
{
	// Reuse the masked-key table; mode 1 = masked.
	act_kb_mask(hid_key, enable ? 1 : 0);
}

void act_phys_unmask_all(void)
{
	g_phys_mask = 0;
	g_masked_count = 0;
}

bool act_phys_key_masked(uint8_t hid_key)
{
	for (uint8_t i = 0; i < g_masked_count; i++)
		if (g_masked_keys[i] == hid_key && g_masked_modes[i] != 0)
			return true;
	return false;
}

bool act_phys_kb_mask_active(void) { return g_masked_count != 0; }

void act_phys_mask_publish(uint8_t kind, uint8_t code, bool enable)
{
	switch (kind) {
	case 0: act_phys_mask_mouse(code, enable); break;
	case 1: act_phys_mask_key(code, enable); break;
	case 2: act_phys_unmask_all(); break;
	case 3: act_kb_mask_clear(); break;
	default: return;
	}
	uint8_t b[7] = { kind, code, enable ? 1u : 0u, 0, 0, 0, 0 };
	kmbox_send_record(ICC_TAG_PHYS_MASK, b);
}

// ── physical-input locks ─────────────────────────────────────────────────────
static uint16_t lock_bits(uint8_t which, uint8_t dirs)
{
	if (which < 5) return (uint16_t)(1u << which);
	if (which > 7) return 0;
	uint16_t m = 0;
	uint8_t base = (uint8_t)(ACT_LOCK_DIR_SHIFT + (which - 5) * 2);
	if (dirs & ACT_LOCK_POS) m |= (uint16_t)(1u << base);
	if (dirs & ACT_LOCK_NEG) m |= (uint16_t)(1u << (base + 1));
	return m;
}

void act_lock_set(uint8_t which, uint8_t dirs, bool on)
{
	uint16_t m = lock_bits(which, dirs);
	if (!m) return;
	if (on) g_lock_mask |= m;
	else    g_lock_mask &= (uint16_t)~m;
	// Bits 5..7 mirror "axis locked in either direction" for readers of the
	// undirected lock state.
	for (uint8_t a = 0; a < 3; a++) {
		uint16_t any = (uint16_t)(3u << (ACT_LOCK_DIR_SHIFT + a * 2));
		if (g_lock_mask & any) g_lock_mask |= (uint16_t)(1u << (5 + a));
		else                   g_lock_mask &= (uint16_t)~(1u << (5 + a));
	}
	act_filter_publish();
}

bool act_lock_get(uint8_t which, uint8_t dirs)
{
	uint16_t m = lock_bits(which, dirs);
	return (g_lock_mask & m) != 0;
}

void act_filter_publish(void)
{
	uint8_t b[7] = {0};
	b[0] = 0;                                           // PF_OP_STATE
	b[1] = (uint8_t)((g_lock_mask | g_btn_frel) & 0x1Fu);
	b[2] = (uint8_t)((g_lock_mask >> ACT_LOCK_DIR_SHIFT) & 0x3Fu);
	b[3] = g_mod_frel;
	b[4] = g_mouse_filter_suspend ? 1u : 0u;
	kmbox_send_record(ICC_TAG_PHYS_FILTER, b);
}

// ── motion program ───────────────────────────────────────────────────────────
// Cubic Bézier from the origin: B(t) = 3(1-t)^2 t·C1 + 3(1-t) t^2·C2 + t^3·E,
// with the start at (0,0) folded in (its (1-t)^3 term is zero). Only the integer
// delta from the last emitted point is injected, so the final tick lands exactly
// on the endpoint.
static int32_t bezier_axis(int32_t c1, int32_t c2, int32_t e, uint32_t t_q, uint32_t one)
{
	// t_q, one are .16 fixed-point in [0, 65536]. Returns rounded counts. 64-bit
	// math: coefficients are small but the t^3 scaling needs headroom.
	uint64_t t  = t_q;
	uint64_t u  = one - t_q;             // (1 - t)
	uint64_t t2 = (t * t) >> 16;
	uint64_t u2 = (u * u) >> 16;
	uint64_t b1 = (3u * ((u2 * t) >> 16));      // 3(1-t)^2 t   (.16)
	uint64_t b2 = (3u * ((t2 * u) >> 16));      // 3(1-t) t^2   (.16)
	uint64_t b3 = ((t2 * t) >> 16);             // t^3          (.16)
	int64_t acc = (int64_t)b1 * c1 + (int64_t)b2 * c2 + (int64_t)b3 * e;
	// acc is counts<<16; round to nearest.
	return (int32_t)((acc + (acc >= 0 ? (1 << 15) : -(1 << 15))) >> 16);
}

// Smoothstep ease (3t^2 - 2t^3): an accel/decel position profile for automove.
// Returns position fraction in .16 fixed-point for input t_q in .16.
static uint32_t ease_smoothstep(uint32_t t_q, uint32_t one)
{
	uint64_t t  = t_q;
	uint64_t t2 = (t * t) >> 16;
	uint64_t t3 = (t2 * t) >> 16;
	// 3t^2 - 2t^3, all .16
	int64_t s = (int64_t)(3u * t2) - (int64_t)(2u * t3);
	if (s < 0) s = 0;
	if (s > (int64_t)one) s = (int64_t)one;
	return (uint32_t)s;
}

static void motion_start_common(int16_t dx, int16_t dy, uint16_t dur_ms)
{
	g_motion.start_ms = millis();
	g_motion.dur_ms   = dur_ms;
	g_motion.ex = dx;
	g_motion.ey = dy;
	g_motion.emit_x = 0;
	g_motion.emit_y = 0;
}

void act_motion_move_dur(int16_t dx, int16_t dy, uint16_t dur_ms)
{
	if (dur_ms == 0) { act_move(dx, dy); return; }
	motion_start_common(dx, dy, dur_ms);
	g_motion.kind = MOTION_LINEAR;
}

void act_motion_bezier(int16_t dx, int16_t dy, uint16_t dur_ms,
                       int16_t x1, int16_t y1, int16_t x2, int16_t y2)
{
	if (dur_ms == 0) { act_move(dx, dy); return; }
	motion_start_common(dx, dy, dur_ms);
	g_motion.c1x = x1; g_motion.c1y = y1;
	g_motion.c2x = x2; g_motion.c2y = y2;
	g_motion.kind = MOTION_BEZIER;
}

void act_motion_cancel(void) { g_motion.kind = MOTION_NONE; }

void act_motion_tick(void)
{
	if (g_motion.kind == MOTION_NONE) return;

	uint32_t elapsed = millis() - g_motion.start_ms;
	bool last = (elapsed >= g_motion.dur_ms);
	uint32_t t_q;                                   // .16 in [0, 65536]
	if (last) {
		t_q = 65536u;
	} else {
		// t = elapsed / dur, in .16, kept strictly 32-bit to use hardware UDIV.
		// This branch only runs when elapsed < dur_ms ≤ 65535, so
		// (elapsed << 16) ≤ 0xFFFE0000 and does not overflow uint32_t.
		t_q = (elapsed << 16) / g_motion.dur_ms;
	}

	int32_t px, py;                                 // target position at t (counts)
	if (g_motion.kind == MOTION_BEZIER) {
		px = bezier_axis(g_motion.c1x, g_motion.c2x, g_motion.ex, t_q, 65536u);
		py = bezier_axis(g_motion.c1y, g_motion.c2y, g_motion.ey, t_q, 65536u);
	} else {
		uint32_t s = ease_smoothstep(t_q, 65536u);  // eased fraction .16
		px = (int32_t)(((int64_t)g_motion.ex * s) >> 16);
		py = (int32_t)(((int64_t)g_motion.ey * s) >> 16);
	}

	int32_t step_x = px - g_motion.emit_x;
	int32_t step_y = py - g_motion.emit_y;

	// Clamp each step to int16 for the injection path. emit_x/y advances only by
	// what is actually emitted, so clamped residue carries to the next tick
	// rather than being dropped, keeping the total and endpoint exact.
	if (step_x >  INT16_MAX) step_x =  INT16_MAX;
	if (step_x <  INT16_MIN) step_x =  INT16_MIN;
	if (step_y >  INT16_MAX) step_y =  INT16_MAX;
	if (step_y <  INT16_MIN) step_y =  INT16_MIN;
	g_motion.emit_x += step_x;
	g_motion.emit_y += step_y;

	if (step_x || step_y)
		act_move_raw((int16_t)step_x, (int16_t)step_y);

	// Finish only once the endpoint is fully delivered, so clamped residue does
	// not leave the last counts unsent on the final tick.
	if (last && g_motion.emit_x == g_motion.ex && g_motion.emit_y == g_motion.ey)
		g_motion.kind = MOTION_NONE;
}
