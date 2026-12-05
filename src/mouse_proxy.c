// src/mouse_proxy.c — Ferrum Mouse Proxy API slot buffer. See mouse_proxy.h.

#include "mouse_proxy.h"
#include <string.h>

#define SLOT_US   125u
#define RING      512u                 // power of two; > window + one output interval
#define WIN_MIN   3u
#define WIN_MAX   240u

typedef struct {
	int16_t x, y;
	int8_t  w;
	uint8_t btn;
	uint8_t modified;
} slot_t;

static slot_t   s_ring[RING];
static bool     s_active;
static uint8_t  s_window;
static uint32_t s_t0;          // clock at slot 0
static uint32_t s_head;        // newest initialised slot (in progress)
static uint32_t s_sent;        // slots < s_sent have been taken for output
static uint32_t s_fetch_start; // first slot of the last fetch
static int32_t  s_fetch_count; // frames in the last fetch, -1: none pending
static uint8_t  s_btn;         // buttons currently held on the mouse

static inline slot_t *slot(uint32_t n) { return &s_ring[n & (RING - 1u)]; }

static inline int16_t sat16(int32_t v) { return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v); }
static inline int8_t  sat8(int32_t v)  { return (int8_t)(v > 127 ? 127 : v < -128 ? -128 : v); }

static void slot_init(uint32_t n)
{
	slot_t *s = slot(n);
	s->x = s->y = 0;
	s->w = 0;
	s->btn = s_btn;           // no input: the buttons already held
	s->modified = 0;
}

// Bring s_head up to the slot for the current time.
static uint32_t advance(void)
{
	uint32_t cur = (mouse_proxy_clock_us() - s_t0) / SLOT_US;
	if (cur == s_head) return cur;
	// A stall long enough to lap the ring (tens of ms with no poll): the
	// oldest unsent slots are overwritten; keep the indices consistent.
	if (cur - s_sent >= RING - 1u) {
		s_sent = cur - (RING - 2u);
		if (s_head < s_sent) s_head = s_sent - 1u;
	}
	while (s_head != cur) slot_init(++s_head);
	return cur;
}

bool mouse_proxy_active(void)
{
	return s_active;
}

void mouse_proxy_start(uint8_t window)
{
	if (window < WIN_MIN || window > WIN_MAX) return;
	s_window = window;
	s_t0 = mouse_proxy_clock_us();
	s_head = 0;
	s_sent = 0;
	s_fetch_start = 0;
	s_fetch_count = -1;
	slot_init(0);
	s_active = true;
}

void mouse_proxy_stop(void)
{
	s_active = false;
	s_fetch_count = -1;
}

uint16_t mouse_proxy_fetch(mouse_proxy_frame_fn fn, void *ctx)
{
	if (!s_active) return 0;
	uint32_t cur = advance();
	// Completed (cur excluded: still filling), unsent, not yet modified.
	// Due slots (older than the window) are about to be sent: not offered.
	uint32_t n = s_sent;
	if (cur >= s_window && n < cur - s_window) n = cur - s_window;
	while (n < cur && slot(n)->modified) n++;
	s_fetch_start = n;
	uint16_t count = 0;
	for (; n < cur; n++) {
		const slot_t *s = slot(n);
		fn(ctx, count == 0, s->x, s->y, s->w, s->btn);
		count++;
	}
	s_fetch_count = count;
	return count;
}

bool mouse_proxy_modify_begin(uint16_t count)
{
	if (!s_active || s_fetch_count < 0 || count != (uint16_t)s_fetch_count) return false;
	advance();
	return true;
}

void mouse_proxy_modify_frame(uint16_t i, int16_t x, int16_t y, int8_t scroll, uint8_t buttons)
{
	if (s_fetch_count < 0 || i >= (uint16_t)s_fetch_count) return;
	uint32_t n = s_fetch_start + i;
	if (n < s_sent) return;                 // already sent: lost
	slot_t *s = slot(n);
	s->x = x; s->y = y; s->w = scroll; s->btn = buttons;
	s->modified = 1;
}

void mouse_proxy_modify_end(void)
{
	s_fetch_count = -1;                     // a new fetch is needed for the next modify
}

void mouse_proxy_record(int32_t x, int32_t y, int32_t scroll, uint8_t buttons, bool has_buttons)
{
	if (!s_active) return;
	advance();
	slot_t *s = slot(s_head);
	if (has_buttons) { s_btn = buttons & 0x1Fu; s->btn = s_btn; }
	if (s->modified) return;                // cannot happen for the in-progress slot
	s->x = sat16(s->x + x);
	s->y = sat16(s->y + y);
	s->w = sat8(s->w + scroll);
}

bool mouse_proxy_take(int32_t *x, int32_t *y, int32_t *scroll, uint8_t *buttons)
{
	if (!s_active) return false;
	uint32_t cur = advance();
	// Slot n is due once `window` newer completed slots are behind it
	// (n + window < cur), so a fetch can hold exactly `window` slots.
	if (cur <= s_window || s_sent >= cur - s_window) return false;
	int32_t sx = 0, sy = 0, sw = 0;
	uint8_t b = 0;
	for (; s_sent < cur - s_window; s_sent++) {
		const slot_t *s = slot(s_sent);
		sx += s->x; sy += s->y; sw += s->w;
		b |= s->btn;
	}
	*x = sat16(sx);
	*y = sat16(sy);
	*scroll = sat8(sw);
	*buttons = b;
	return true;
}
