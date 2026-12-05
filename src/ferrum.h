// src/ferrum.h — Ferrum ASCII protocol parser public API.
//
// Wire format: km.<name>(<args>)\r\n   (or just \n; alias m(x,y) for km.move)
// Several commands per line joined by ';'; only the last result is sent.
// km.echo(1) echoes each accepted line and ends it with the ">>> " prompt.
#pragma once
#include <stdint.h>
#include <stdbool.h>

void ferrum_init(void);

// Feed one received UART byte. The line buffer accumulates until \r or \n,
// then parses and dispatches. Replies and callback events go via the transport.
void ferrum_feed_byte(uint8_t b);

// Reset parser state; call after a UART error to discard a partial line.
void ferrum_reset(void);

// Poll-loop tick (any rate). Drives the catch_xy deadline check independent of
// UART RX so a host that idles after km.catch_xy(dur) still gets its reply.
void ferrum_tick(void);

// Transport hook: ferrum.c calls this to send a reply or callback line.
typedef void (*ferrum_tx_fn)(const uint8_t *data, uint16_t len);
void ferrum_set_tx(ferrum_tx_fn tx);

// Physical input, as the device sent it (before locks / scales / masks, which
// the merge side applies). Called where this core sees the device reports
// (Board B's capture loop); feeds the callbacks, catch_xy history, Get Button
// / Key State and Hardware Override. xy_here / wheel_here say which fields
// the report carries (w is ignored unless wheel_here).
void ferrum_phys_mouse(uint8_t buttons, int32_t dx, int32_t dy, int32_t wheel,
                       bool xy_here, bool wheel_here);
void ferrum_phys_keyboard(uint8_t modifier, const uint8_t keys[6]);
