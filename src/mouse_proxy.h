// src/mouse_proxy.h — Ferrum Mouse Proxy API slot buffer
// (spec "Mouse Proxy API": mouse_proxy.start / fetch / modify / stop).
//
// Physical mouse input is binned into 125 µs slots (one USB microframe) on
// the V5F TIM9 microsecond clock, whatever the mouse's polling rate. A slot is
// due once `window` newer completed slots exist behind it; two_board.c (Board
// B, the core that captures the mouse) takes every due slot at the mouse's
// poll cadence and forwards them combined as one report to Board A.
// fetch() hands the host a copy of every completed slot not yet modified;
// modify() writes the host's frames back into those same slots if they have
// not been sent yet (late modifications are lost, as the spec says).
#pragma once
#include <stdint.h>
#include <stdbool.h>

// Clock source in microseconds (two_board.c: timebase_v5f_us()).
uint32_t mouse_proxy_clock_us(void);

bool mouse_proxy_active(void);
// Start (or restart) with a window of 3..240 slots; held input is discarded.
void mouse_proxy_start(uint8_t window);
// Stop; held input is discarded.
void mouse_proxy_stop(void);

// Copy of every completed slot not yet modified, oldest first.
typedef void (*mouse_proxy_frame_fn)(void *ctx, bool first, int16_t x, int16_t y,
                                     int8_t scroll, uint8_t buttons);
uint16_t mouse_proxy_fetch(mouse_proxy_frame_fn fn, void *ctx);

// Write frames back over the last fetch. begin() fails (and the list is
// ignored) unless count equals the last fetch's frame count.
bool mouse_proxy_modify_begin(uint16_t count);
void mouse_proxy_modify_frame(uint16_t i, int16_t x, int16_t y, int8_t scroll, uint8_t buttons);
void mouse_proxy_modify_end(void);

// Physical input from the mouse (merge path). Fields absent from the report
// are passed as 0 with has_buttons=false for a report without the button byte.
void mouse_proxy_record(int32_t x, int32_t y, int32_t scroll, uint8_t buttons, bool has_buttons);
// Combine every slot that is due now. Returns false if none is due.
// x / y are limited to int16, scroll to int8; buttons are OR-ed.
bool mouse_proxy_take(int32_t *x, int32_t *y, int32_t *scroll, uint8_t *buttons);
