#pragma once
#include "display.h"
#include <stdint.h>
#include <stdbool.h>

void kmbox_cmd_init(void);        // proto_init + bind tx to uart + act_init
void kmbox_cmd_poll(void);        // drain UART -> proto_feed; flush tx
bool kmbox_cmd_rx_pending(void);

// Injection sinks: encode an ICC record to V5F. Implementations behind the
// kmbox.h shim that actions.c calls.
void kmbox_cmd_inject_mouse(int16_t dx, int16_t dy, uint8_t buttons, int8_t wheel);
void kmbox_cmd_inject_keyboard(uint8_t modifier, const uint8_t keys[6]);
void kmbox_cmd_schedule_click_release(uint8_t button_mask, uint32_t delay_ms);
void kmbox_cmd_schedule_kb_release(uint8_t key, uint32_t delay_ms);
void kmbox_cmd_set_baud(uint32_t baud);
// Send one raw record (tag = ICC_TAG_*, b = 7 payload bytes) to the merge side:
// the ICC mailbox on the single board, the SPI inject link on Board B. Used for
// the physical-input filter state (ICC_TAG_PHYS_MASK / ICC_TAG_PHYS_FILTER).
void kmbox_cmd_send_record(uint8_t tag, const uint8_t b[7]);

// The attached device, for has_mouse / has_keyboard / VID / PID queries.
// kmbox_cmd_dev_ifaces returns DISP_IF_* bits (display.h), 0 with no device;
// kmbox_cmd_dev_ids returns false with no device. On V3F these come from the
// V5F status channel (kmbox_cmd_bind_status), on Board B from two_board.c.
uint8_t kmbox_cmd_dev_ifaces(void);
bool    kmbox_cmd_dev_ids(uint16_t *vid, uint16_t *pid);
// V3F: the status the main loop accumulates from icc_status_poll_v3f.
void    kmbox_cmd_bind_status(const display_status_t *st);
// Board B (kmbox_cmd_host.c): the captured device and which interfaces have
// sent a report.
void    kmbox_cmd_host_set_device(uint8_t ifaces, uint16_t vid, uint16_t pid);

// V3F-local accessors for status display (no telemetry).
uint32_t kmbox_cmd_inj_mouse_count(void);
uint32_t kmbox_cmd_inj_kbd_count(void);
