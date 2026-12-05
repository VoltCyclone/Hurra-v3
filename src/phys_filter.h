// src/phys_filter.h — physical-input filter, applied on the merge side
//
// The command parser runs on one core (V3F on the single board, Board B's V5F
// on the two-board build) and the HID merge runs on another (the single
// board's V5F, Board A's V5F). The parser owns the timing (forced releases,
// lock commands, scale commands); it sends the resulting filter state as
// ICC_TAG_PHYS_FILTER records over the existing inject path, and the merge side
// applies it to every physical report before injection is merged in:
//
//   button lock / forced release  -> the button bit is cleared
//   axis lock (per direction)     -> motion in that direction is dropped
//   axis scale (per direction)    -> motion is scaled in Q16 with a sub-pixel
//                                    remainder carried between reports
//   key / modifier forced release -> the key is removed from the report
//   modifier masks (km.mask)      -> the modifier bit is cleared (keycode
//                                    masks are handled by act_phys_key_masked)
//
// Frames built without a device report (injection while the device is idle)
// keep the buttons and keys the user is physically holding, minus the killed
// ones: see phys_filter_synth_*.
//
// Record payload (b[0] = op):
//   PF_OP_STATE  b[1] button kill (bits 0..4), b[2] axis lock bits (PF_LOCK_*),
//                b[3] modifier kill (forced-released modifiers), b[4] bit 0:
//                mouse filter suspended (the Mouse Proxy is running: locks,
//                scales and forced releases do not apply to its output)
//   PF_OP_SCALE  b[1] axis (0 x, 1 y, 2 wheel), b[2] dir (0 '+', 1 '-'),
//                b[3..6] scale in Q16, little endian (65536 = 1.0)
//   PF_OP_KEY    b[1] HID keycode, b[2] 1 = forced release on, 0 = off
//   PF_OP_RESET  everything back to the defaults
// Every record is idempotent, so the parser can resend its state to cover a
// record dropped by a full link.
#pragma once
#include <stdint.h>
#include <stdbool.h>

#define PF_OP_STATE  0
#define PF_OP_SCALE  1
#define PF_OP_KEY    2
#define PF_OP_RESET  3

#define PF_LOCK_XP   0x01u
#define PF_LOCK_XN   0x02u
#define PF_LOCK_YP   0x04u
#define PF_LOCK_YN   0x08u
#define PF_LOCK_WP   0x10u
#define PF_LOCK_WN   0x20u

#define PF_Q16_ONE   65536u
#define PF_MAX_KEYS  16          // forced-released keycodes held at once

void phys_filter_reset(void);
void phys_filter_record(const uint8_t b[7]);

// Mouse: true when any lock, kill or non-unit scale is set.
bool phys_filter_mouse_active(void);
// Filters one decoded physical mouse report in place; returns true if a field
// changed. xy_here / wheel_here say which fields the report carries.
bool phys_filter_mouse(uint8_t *btn, int32_t *x, int32_t *y, int32_t *w,
                       bool xy_here, bool wheel_here);
// Buttons for a frame built without a device report.
uint8_t phys_filter_synth_buttons(uint8_t injected, uint8_t phys_raw);

// Keyboard: true when a forced release or a key mask is set.
bool phys_filter_kb_active(void);
// Removes forced-released and masked keys and modifiers; true if changed.
bool phys_filter_keyboard(uint8_t *mod, uint8_t keys[6]);
// Adds the physically held keys (phys_mod / phys_keys, raw) to a frame built
// without a device report, minus forced-released and masked ones.
void phys_filter_synth_keyboard(uint8_t *mod, uint8_t keys[6],
                                uint8_t phys_mod, const uint8_t phys_keys[6]);
