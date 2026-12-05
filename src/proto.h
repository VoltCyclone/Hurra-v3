// src/proto.h — compile-time protocol selector.
//
// One of PROTOCOL_HURRA or PROTOCOL_FERRUM must be defined (via the
// Makefile's PROTOCOL variable). This header aliases proto_* to the
// selected parser's symbols so kmbox.c can call into the protocol
// without #ifdefs at every call site.
#pragma once
#include <stdint.h>

#if defined(PROTOCOL_HURRA)
  #include "hurra.h"
  #define proto_init           hurra_init
  #define proto_feed_byte      hurra_feed_byte
  static inline void proto_feed(const uint8_t *b, uint16_t n) { hurra_feed(b, n); }
  #define proto_reset          hurra_reset
  #define proto_tick           hurra_tick
  #define proto_set_tx         hurra_set_tx
  typedef hurra_tx_fn proto_tx_fn;
  #define proto_notify_buttons hurra_notify_buttons
  #define proto_notify_axes    hurra_notify_axes
  #define proto_notify_keys    hurra_notify_keys
  #define proto_phys_enabled      hurra_phys_enabled
  #define proto_notify_phys_buttons hurra_notify_phys_buttons
  #define proto_notify_phys_axes    hurra_notify_phys_axes
  #define proto_notify_phys_keys    hurra_notify_phys_keys
  // Physical input seen by the parser's own core (Board B): Hurra's catch_xy
  // and callbacks take the buttons / axes of the X/Y report.
  static inline void proto_phys_mouse(uint8_t b, int32_t x, int32_t y, int32_t w,
                                      bool xy_here, bool wheel_here)
  {
      (void)wheel_here;
      if (!xy_here) return;
      hurra_notify_buttons(b);
      hurra_notify_axes((int16_t)x, (int16_t)y, (int8_t)w);
  }
  static inline void proto_phys_keyboard(uint8_t mod, const uint8_t keys[6])
  { (void)mod; (void)keys; }
  #define PROTO_NAME "Hurra"
#elif defined(PROTOCOL_FERRUM)
  #include "ferrum.h"
  #define proto_init           ferrum_init
  #define proto_feed_byte      ferrum_feed_byte
  static inline void proto_feed(const uint8_t *b, uint16_t n) {
      for (uint16_t i = 0; i < n; i++) ferrum_feed_byte(b[i]);
  }
  #define proto_reset          ferrum_reset
  #define proto_tick           ferrum_tick
  #define proto_set_tx         ferrum_set_tx
  typedef ferrum_tx_fn proto_tx_fn;
  // Ferrum's callbacks, catch_xy history and button / key state queries read
  // PHYSICAL input, before locks / scales / masks (which the merge side
  // applies): ferrum_phys_mouse / ferrum_phys_keyboard, called where the
  // parser's core sees the device reports (Board B). The post-merge notify
  // hooks and the Hurra/KMBox-Net telemetry have no Ferrum wire.
  static inline void proto_notify_buttons(uint8_t b) { (void)b; }
  static inline void proto_notify_axes(int16_t dx, int16_t dy, int8_t w) { (void)dx; (void)dy; (void)w; }
  static inline void proto_notify_keys(const uint8_t keys[6]) { (void)keys; }
  static inline bool proto_phys_enabled(void) { return false; }
  static inline void proto_notify_phys_buttons(uint8_t b) { (void)b; }
  static inline void proto_notify_phys_axes(int16_t dx, int16_t dy, int8_t w) { (void)dx; (void)dy; (void)w; }
  static inline void proto_notify_phys_keys(uint8_t mod, const uint8_t keys[6]) { (void)mod; (void)keys; }
  #define proto_phys_mouse     ferrum_phys_mouse
  #define proto_phys_keyboard  ferrum_phys_keyboard
  #define PROTO_NAME "Ferrum"
#else
  #error "Define PROTOCOL_FERRUM or PROTOCOL_HURRA (set PROTOCOL in Makefile)"
#endif
