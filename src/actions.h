// src/actions.h — transport-agnostic injection actions
#pragma once
#include <stdint.h>
#include <stdbool.h>

#define ACT_MAX_DISABLED_KEYS 32

// Mouse + keyboard state — transport-agnostic, accessed by ferrum.c.
extern uint8_t  g_buttons;
extern uint8_t  g_kb_modifier;
extern uint8_t  g_kb_keys[6];
extern int32_t  g_pos_x, g_pos_y;
// Physical-input locks, shared by both command protocols. Bits 0..4 lock the
// buttons (ml, mr, mm, ms1, ms2); bits 5..7 read 1 while the x / y / wheel axis
// is locked in either direction (kept in step by act_lock_set); bits
// 8..13 are the per-direction axis locks (ACT_LOCK_DIR_*). Use act_lock_set /
// act_lock_get rather than writing the mask directly.
extern uint16_t g_lock_mask;

void    act_init(void);
int8_t  act_button_set(uint8_t mask, uint8_t action);    // action: 0=up, 1=down
void    act_click(uint8_t button_1based, uint8_t count, uint32_t delay_ms);
void    act_click_tick(void);            // step scheduled click sequences from poll loop
void    act_move(int16_t dx, int16_t dy);
int8_t  act_kb_down(uint8_t key);
void    act_kb_up(uint8_t key);
void    act_kb_press(uint8_t key, uint32_t delay_ms);
uint8_t act_kb_isdown(uint8_t key);
void    act_kb_init(void);
void    act_kb_mask(uint8_t key, uint8_t mode);
void    act_kb_mask_clear(void);                     // unmask every key
uint8_t act_kb_mask_get(uint8_t key);                 // 0 = unmasked, else stored mode

void act_wheel(int8_t ticks);

bool act_get_invert_x(void);
void act_set_invert_x(bool on);
bool act_get_invert_y(void);
void act_set_invert_y(bool on);

bool act_get_swap_xy(void);
void act_set_swap_xy(bool on);

// ── Physical-input masking (`mask` / `unmask_all`) ──────────────────────────
// A masked physical input is suppressed before it reaches the downstream PC,
// while injected input on the same control still passes. Enforced in the merge
// path; these only manage the mask state. The mouse-button/axis bits reuse the
// lock-bit order (ml=0,mr=1,mm=2,ms1=3,ms2=4,mx=5,my=6) but in a dedicated
// bitmap so they do not collide with g_lock_mask's injection gating.
#define PHYS_MASK_ML    0
#define PHYS_MASK_MR    1
#define PHYS_MASK_MM    2
#define PHYS_MASK_MS1   3
#define PHYS_MASK_MS2   4
#define PHYS_MASK_MX    5
#define PHYS_MASK_MY    6
#define PHYS_MASK_WHEEL 7
extern uint16_t g_phys_mask;            // bit i set → suppress physical input i

void act_phys_mask_mouse(uint8_t code, bool enable);  // code 0..7 (see above)
void act_phys_mask_key(uint8_t hid_key, bool enable);
void act_phys_unmask_all(void);
bool act_phys_key_masked(uint8_t hid_key);            // queried in merge path
bool act_phys_kb_mask_active(void);                   // any key currently masked

// ── Motion program (`mouse_move_auto` / `mouse_move_bezier`) ─────────────────
// A time-bounded source of injected delta: each tick emits the increment needed
// to reach the trajectory's position at the current time, via act_move (so
// inverts/swap and humanization apply as for manual moves). Position-based, so
// call cadence affects granularity only, not the total or endpoint. Last-writer
// -wins: a new program or any plain act_move cancels the in-flight one.
void act_motion_move_dur(int16_t dx, int16_t dy, uint16_t dur_ms);
void act_motion_bezier(int16_t dx, int16_t dy, uint16_t dur_ms,
                       int16_t x1, int16_t y1, int16_t x2, int16_t y2);
void act_motion_tick(void);             // step from the poll loop
void act_motion_cancel(void);           // abort in-flight program

// Unified actions pump: calls act_motion_tick() + act_click_tick(). Every
// command-protocol poll loop should call this once per iteration so motion
// programs advance and clicks release; use it instead of the individual ticks
// so no pump can drift by forgetting one.
void act_tick(void);

/* ── streaming injection filter ────────────────────────────────────────
 * Transforms each individual injected move delta (the streaming km.move
 * path) before it is emitted. NULL (default) = passthrough. Registered only
 * on the V5F host, where the gesture residual filter lives. */
typedef struct {
    void (*apply)(int16_t in_dx, int16_t in_dy, int16_t *out_dx, int16_t *out_dy);
} act_stream_filter_t;

void act_set_stream_filter(const act_stream_filter_t *f);   /* NULL = passthrough */
const act_stream_filter_t *act_get_stream_filter(void);

// ── Physical-input locks and the filter state sent to the merge side ─────────
// `which` is the lock index: 0..4 buttons ml, mr, mm, ms1, ms2; 5 x; 6 y;
// 7 wheel. `dirs` selects the axis direction(s): ACT_LOCK_POS, ACT_LOCK_NEG or
// both; it is ignored for buttons. act_lock_get is true if any selected
// direction is locked. act_lock_set publishes the new state (act_filter_publish).
#define ACT_LOCK_POS   1u
#define ACT_LOCK_NEG   2u
#define ACT_LOCK_BOTH  3u
#define ACT_LOCK_DIR_SHIFT 8   // g_lock_mask bit of x '+'; then x '-', y '+', y '-', w '+', w '-'
void act_lock_set(uint8_t which, uint8_t dirs, bool on);
bool act_lock_get(uint8_t which, uint8_t dirs);

// Buttons / modifiers currently force-released by the protocol (hidden from the
// physical input even while held). Set by the protocol, then act_filter_publish.
extern uint8_t g_btn_frel;
extern uint8_t g_mod_frel;
// True while the Ferrum Mouse Proxy runs: the merge side then applies no
// mouse locks / scales / forced releases (the proxy output is final).
extern bool    g_mouse_filter_suspend;
// Sends the lock / forced-release state to the merge side as one
// ICC_TAG_PHYS_FILTER PF_OP_STATE record (see phys_filter.h).
void act_filter_publish(void);
// Applies a physical-mask change locally (act_phys_mask_* / act_kb_mask*) and
// sends it to the merge side as an ICC_TAG_PHYS_MASK record. kind: 0 mouse
// (code PHYS_MASK_*), 1 key, 2 unmask all, 3 unmask every key.
void act_phys_mask_publish(uint8_t kind, uint8_t code, bool enable);
