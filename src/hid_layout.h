#pragma once
#include <stdint.h>
#include <stdbool.h>

// src/hid_layout.h — shared HID report-descriptor layout decode.
//
// Factored out of usb_merge.c so both the device-side merge (Board A) and the
// host-side physical-report feed for catch_xy (Board B, two_board.c) parse the
// mouse report layout identically. Pure functions over caller-owned state — no
// globals — so the move is behavior-preserving (usb_merge_test is the gate).

typedef struct {
	uint16_t x_bit;
	uint16_t y_bit;
	uint16_t wheel_bit;     // 0xFFFF = none
	uint8_t  x_size;
	uint8_t  y_size;
	uint8_t  wheel_size;
	uint8_t  report_id;
	uint8_t  y_report_id;
	uint8_t  wheel_report_id;
	uint8_t  data_off;
	bool     valid;
	int16_t  x_max;
	int16_t  y_max;
	int16_t  w_max;
	bool     fast_path;
	uint8_t  x_byte;
	uint8_t  y_byte;
	uint8_t  w_byte;        // 0xFF = none
	bool     x_is16;
	bool     y_is16;
	bool     w_is16;
} mouse_layout_t;

// Parse a HID report descriptor into *out (zeroes it first). Extracts the X/Y/
// wheel field positions, sizes, report IDs, per-axis clamp maxima, and a
// byte-aligned fast-path flag. Safe on malformed/short descriptors (bounds-checked).
void hid_layout_parse_mouse(mouse_layout_t *out, const uint8_t *rd, uint16_t rdlen);

// Read a signed bit-field from a HID report buffer. bit_off is relative to the
// data area; data_off (report-ID prefix bytes) is added internally. Returns 0 on
// any out-of-bounds access. Sign-extends from bit_size.
int32_t hid_layout_read_field(const uint8_t *buf, uint8_t buf_len,
                              uint16_t bit_off, uint8_t bit_size, uint8_t data_off);

// Write a bit-field into a HID report buffer (same offsets as the read side).
// Out-of-bounds writes are dropped. Inline: it sits on the merge hot path.
static inline void hid_layout_write_field(uint8_t *buf, uint16_t buf_len, uint16_t bit_off,
                                          uint8_t bit_size, uint8_t data_off, int32_t value)
{
	uint16_t abs_bit = bit_off + (uint16_t)data_off * 8;
	uint16_t byte_idx = abs_bit >> 3;
	uint8_t  bit_idx = abs_bit & 7;

	if (__builtin_expect(bit_idx == 0, 1)) {
		if (bit_size == 16) {
			if (byte_idx + 2 > buf_len) return;
			buf[byte_idx]     = (uint8_t)(value & 0xFF);
			buf[byte_idx + 1] = (uint8_t)((value >> 8) & 0xFF);
			return;
		}
		if (bit_size == 8) {
			if (byte_idx + 1 > buf_len) return;
			buf[byte_idx] = (uint8_t)(int8_t)value;
			return;
		}
	}

	uint32_t mask = ((1u << bit_size) - 1) << bit_idx;
	uint32_t val  = ((uint32_t)value & ((1u << bit_size) - 1)) << bit_idx;
	uint8_t bytes_needed = (bit_idx + bit_size + 7) >> 3;
	if (byte_idx + bytes_needed > buf_len) return;
	for (uint8_t b = 0; b < bytes_needed; b++) {
		uint8_t m = (mask >> (b * 8)) & 0xFF;
		uint8_t v = (val  >> (b * 8)) & 0xFF;
		buf[byte_idx + b] = (buf[byte_idx + b] & ~m) | v;
	}
}
