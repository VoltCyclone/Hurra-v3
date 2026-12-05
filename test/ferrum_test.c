// Host test for the Ferrum front end (src/ferrum.c) against the Ferrum spec
// (https://docs.xferrum.dev/print.html). Builds ferrum.c (included below, so
// the tests can reach its statics) with actions.c, phys_filter.c and the
// shared ferrum-parser, with the kmbox_cmd_* sinks mocked, and checks the
// exact bytes written to the serial port and the exact records sent to the
// merge side.
//
// The firmware splits the work across cores: ferrum.c sees physical reports
// as the device sent them (ferrum_phys_*), and the merge side applies the
// filter records (phys_filter.c). phys() / phys_kb() below do both, in that
// order, the way Board B and Board A do.
//
// Build with -DFERRUM_HAS_PROXY to run the Mouse Proxy tests (mouse_proxy.c);
// without it the proxy is unavailable and only the fallback is checked.

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "actions.h"
#include "phys_filter.h"
#include "icc.h"
#include "display.h"

static int failures;
#define CHECK(cond) do { if (!(cond)) { \
	printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); failures++; } } while (0)

// ── mocked environment ──────────────────────────────────────────────────────
static uint32_t now_ms;
uint32_t millis(void) { return now_ms; }

static int16_t inj_dx, inj_dy; static uint8_t inj_buttons; static int8_t inj_wheel;
static int inj_mouse_calls;
void kmbox_cmd_inject_mouse(int16_t x, int16_t y, uint8_t b, int8_t w) {
	inj_dx += x; inj_dy += y; inj_buttons = b; inj_wheel += w; inj_mouse_calls++;
}
static uint8_t inj_mod, inj_keys[6];
void kmbox_cmd_inject_keyboard(uint8_t m, const uint8_t k[6]) { inj_mod = m; memcpy(inj_keys, k, 6); }
void kmbox_cmd_schedule_click_release(uint8_t b, uint32_t d) { (void)b; (void)d; }
void kmbox_cmd_schedule_kb_release(uint8_t k, uint32_t d) { (void)k; (void)d; }
static uint32_t baud_set;
void kmbox_cmd_set_baud(uint32_t b) { baud_set = b; }

static bool m_attached, k_attached, m_seen, k_seen;
uint8_t kmbox_cmd_dev_ifaces(void) {
	return (uint8_t)((m_attached ? DISP_IF_MOUSE : 0) | (k_attached ? DISP_IF_KEYBOARD : 0) |
	                 (m_seen ? DISP_IF_MOUSE_SEEN : 0) | (k_seen ? DISP_IF_KB_SEEN : 0));
}
bool kmbox_cmd_dev_ids(uint16_t *v, uint16_t *p) {
	if (!m_attached && !k_attached) return false;
	*v = 0x1234; *p = 0xabcd; return true;
}

// Records sent to the merge side: logged, and applied the way usb_merge.c does.
static uint8_t rec_tag[512], rec_b[512][7];
static int rec_n;
void kmbox_cmd_send_record(uint8_t tag, const uint8_t b[7]) {
	if (rec_n < 512) { rec_tag[rec_n] = tag; memcpy(rec_b[rec_n], b, 7); rec_n++; }
	if (tag == ICC_TAG_PHYS_FILTER) phys_filter_record(b);
	// ICC_TAG_PHYS_MASK: actions.c is shared with ferrum.c here, and ferrum.c
	// already applied the change to it locally.
}

#ifdef FERRUM_HAS_PROXY
static uint32_t now_us;
uint32_t mouse_proxy_clock_us(void) { return now_us; }
#endif

static char out[32768];
static size_t out_len;
static void capture(const uint8_t *b, uint16_t n) {
	if (out_len + n < sizeof(out)) { memcpy(out + out_len, b, n); out_len += n; }
	out[out_len] = 0;
}

#include "../src/ferrum.c"

// ── helpers ─────────────────────────────────────────────────────────────────
static void clear_out(void) { out_len = 0; out[0] = 0; }
static void send(const char *s) { while (*s) ferrum_feed_byte((uint8_t)*s++); }
static void print_escaped(const char *p, size_t n) {
	for (size_t i = 0; i < n; i++) {
		unsigned char c = (unsigned char)p[i];
		if (c == '\r') printf("\\r"); else if (c == '\n') printf("\\n");
		else if (c < 32) printf("\\x%02x", c);
		else printf("%c", c);
	}
}
// Send a line and compare the complete output with want.
static void expect_at(const char *line, const char *want, int at) {
	clear_out();
	send(line);
	if (strcmp(out, want) != 0) {
		printf("FAIL line %d: ", at); print_escaped(line, strlen(line));
		printf("\n  want: \""); print_escaped(want, strlen(want));
		printf("\"\n  got:  \""); print_escaped(out, out_len);
		printf("\"\n");
		failures++;
	}
	clear_out();
}
#define expect(line, want) expect_at((line), (want), __LINE__)

// Compare captured output with exact bytes (may contain NUL).
static void expect_bytes_at(const char *want, size_t n, int at) {
	if (out_len != n || memcmp(out, want, n) != 0) {
		printf("FAIL line %d: got %zu bytes \"", at, out_len);
		print_escaped(out, out_len);
		printf("\"\n");
		failures++;
	}
	clear_out();
}
#define EXPECT_OUT(lit) expect_bytes_at(lit, sizeof(lit) - 1, __LINE__)

static void reset_all(void) {
	now_ms = 1000;
#ifdef FERRUM_HAS_PROXY
	now_us = 0;
#endif
	m_attached = k_attached = m_seen = k_seen = true;
	act_init();
	phys_filter_reset();
	ferrum_init();
	ferrum_set_tx(capture);
	inj_dx = inj_dy = 0; inj_buttons = 0; inj_wheel = 0; inj_mouse_calls = 0;
	inj_mod = 0; memset(inj_keys, 0, 6);
	rec_n = 0;
	clear_out();
}

// A physical mouse report: ferrum.c sees it as sent, then the merge side
// filters it. Returns the filtered values.
typedef struct { uint8_t b; int32_t x, y, w; bool changed; } phys_t;
static uint8_t last_phys_btn;
static phys_t phys(uint8_t b, int32_t x, int32_t y, int32_t w) {
	ferrum_phys_mouse(b, x, y, w, true, true);
	last_phys_btn = b;
	phys_t r = { b, x, y, w, false };
	r.changed = phys_filter_mouse(&r.b, &r.x, &r.y, &r.w, true, true);
	return r;
}
static uint8_t synth_buttons(uint8_t injected) {
	return phys_filter_synth_buttons(injected, last_phys_btn);
}
static void phys_kb(uint8_t mod, uint8_t k0, uint8_t k1, uint8_t *out_mod, uint8_t out_keys[6]) {
	uint8_t keys[6] = { k0, k1, 0, 0, 0, 0 };
	ferrum_phys_keyboard(mod, keys);
	(void)phys_filter_keyboard(&mod, keys);
	if (out_mod) *out_mod = mod;
	if (out_keys) memcpy(out_keys, keys, 6);
}
static bool injected_key(uint8_t k) {
	for (int i = 0; i < 6; i++) if (inj_keys[i] == k) return true;
	return false;
}
static void advance_ms(uint32_t ms) { while (ms--) { now_ms++; ferrum_tick(); } }

// The last record sent, compared byte for byte.
static void expect_rec_at(uint8_t tag, const uint8_t want[7], int at) {
	if (rec_n == 0 || rec_tag[rec_n - 1] != tag || memcmp(rec_b[rec_n - 1], want, 7) != 0) {
		printf("FAIL line %d: last record ", at);
		if (rec_n) {
			printf("tag %u [", rec_tag[rec_n - 1]);
			for (int i = 0; i < 7; i++) printf(" %02x", rec_b[rec_n - 1][i]);
			printf(" ]\n");
		} else {
			printf("none\n");
		}
		failures++;
	}
}
#define EXPECT_REC(tag, ...) do { const uint8_t w_[7] = __VA_ARGS__; expect_rec_at((tag), w_, __LINE__); } while (0)

// ── echo, multi-command lines, invalid lines ───────────────────────────────
static void test_echo_and_lines(void) {
	reset_all();
	// Default: echo off (direct UART, Legacy-API compatible).
	expect("km.version()\r\n", "kmbox: Ferrum\r\n");
	expect("km.echo()\n", "0\r\n");
	expect("km.left(1)\r\n", "");
	// Enabling echo: the line that enables it is echoed (state takes effect immediately).
	expect("km.echo(1)\r\n", "km.echo(1)\r\n>>> ");
	expect("km.echo()\n", "km.echo()\r\n1\r\n>>> ");
	expect("km.version()\n", "km.version()\r\nkmbox: Ferrum\r\n>>> ");
	expect("km.left(1)\r", "km.left(1)\r\n>>> ");
	// Spaces and quotes are ignored, but the raw line is echoed as sent.
	expect("km . echo ( )\n", "km . echo ( )\r\n1\r\n>>> ");
	// Multi-command line: echoed once, only the last result is sent.
	expect("km.version(); km.echo()\n", "km.version(); km.echo()\r\n1\r\n>>> ");
	expect("km.echo(); km.move(1, 2)\n", "km.echo(); km.move(1, 2)\r\n1\r\n>>> ");
	// JUNK: missing parens, unbalanced, trailing text, one bad segment.
	expect("km.left\n", "");
	expect("km.left((\n", "");
	expect("km.left() x\n", "");
	expect("km.version(); km.left\n", "");
	// Unsupported km.* command: echoed, no effect.
	expect("km.nosuch(1)\n", "km.nosuch(1)\r\n>>> ");
	// Bad arguments: echoed, no effect.
	expect("km.left(2)\n", "km.left(2)\r\n>>> ");
	expect("device.VID(1)\n", "device.VID(1)\r\n>>> ");
	// km.echo(0) takes effect immediately: its own line is not echoed.
	expect("km.echo(0)\n", "");
	expect("km.echo()\n", "0\r\n");
	expect("km.nosuch(1)\n", "");
	expect("km.left\n", "");
	expect("km.version(); km.echo()\n", "0\r\n");
	// "km.echo(0); km.version()" with echo on: nothing echoed, only the result.
	expect("km.echo(1)\n", "km.echo(1)\r\n>>> ");
	expect("km.echo(0); km.version()\n", "kmbox: Ferrum\r\n");
}

// ── callbacks: physical input only, ">>> " suffix ───────────────────────────
static void test_callbacks(void) {
	reset_all();
	expect("km.buttons(1)\n", "");
	phys(0x01, 0, 0, 0);
	EXPECT_OUT("km.\x01\r\n>>> ");
	phys(0x01, 5, 0, 0);
	EXPECT_OUT("");                      // same buttons
	phys(0x21, 0, 0, 0);                 // undefined bit 5 is masked off
	EXPECT_OUT("");
	phys(0x00, 0, 0, 0);
	expect_bytes_at("km.\x00\r\n>>> ", 10, __LINE__);
	// Software presses do not fire the button callback.
	expect("km.right(1)\n", "");
	phys(0x00, 0, 0, 0);
	EXPECT_OUT("");
	expect("km.right(0); km.buttons(0)\n", "");

	expect("km.axes(1)\n", "");
	phys(0, 3, -2, 0);
	EXPECT_OUT("Axes(3, -2, 0)\r\n>>> ");
	phys(0, 0, 0, 0);                    // all-zero report: no axis input, no callback
	EXPECT_OUT("");
	phys(0, 0, 0, -1);
	EXPECT_OUT("Axes(0, 0, -1)\r\n>>> ");
	// A wheel-only report (wheel on its own report ID).
	ferrum_phys_mouse(0, 0, 0, 2, false, true);
	EXPECT_OUT("Axes(0, 0, 2)\r\n>>> ");
	// Reports physical input before locks and scales (applied by the merge side).
	expect("km.scale_mx(0.5); km.lock_my(1)\n", "");
	phys_t r = phys(0, 4, 7, 0);
	EXPECT_OUT("Axes(4, 7, 0)\r\n>>> ");
	CHECK(r.changed && r.x == 2 && r.y == 0);
	// Injected (software) movement does not fire it.
	expect("km.move(10, 10)\n", "");
	EXPECT_OUT("");
	expect("km.axes(0)\n", "");

	expect("km.keys(1)\n", "");
	phys_kb(0x02, 4, 0, NULL, NULL);
	EXPECT_OUT("Keys(4, 225)\r\n>>> ");
	phys_kb(0x02, 4, 0, NULL, NULL);
	EXPECT_OUT("");
	phys_kb(0x00, 0, 0, NULL, NULL);
	EXPECT_OUT("Keys()\r\n>>> ");
	// Callback with echo on: same bytes, prompt included.
	expect("km.echo(1)\n", "km.echo(1)\r\n>>> ");
	phys_kb(0x00, 0x1E, 0x04, NULL, NULL);
	EXPECT_OUT("Keys(4, 30)\r\n>>> ");
	expect("km.keys()\n", "km.keys()\r\n1\r\n>>> ");
}

// ── locks ──────────────────────────────────────────────────────────────────
static void test_locks(void) {
	reset_all();
	expect("km.lock_ml()\n", "0\r\n");
	expect("km.lock_ml(1)\n", "");
	EXPECT_REC(ICC_TAG_PHYS_FILTER, { PF_OP_STATE, 0x01, 0, 0, 0, 0, 0 });
	CHECK(g_lock_mask == 0x0001);
	expect("km.lock_ml()\n", "1\r\n");
	phys_t r = phys(0x03, 0, 0, 0);
	CHECK(r.changed && r.b == 0x02);      // left hidden, right passes
	expect("km.lock_ms2(1); km.lock_ms2()\n", "1\r\n");
	r = phys(0x13, 0, 0, 0);
	CHECK(r.b == 0x02);
	// Get Button State still reads the physical button.
	expect("km.left()\n", "1\r\n");
	// Software can still press a locked button.
	expect("km.left(1)\n", "");
	CHECK(inj_buttons & 1);

	expect("km.lock_mx(1)\n", "");
	EXPECT_REC(ICC_TAG_PHYS_FILTER, { PF_OP_STATE, 0x11, PF_LOCK_XP | PF_LOCK_XN, 0, 0, 0, 0 });
	// g_lock_mask: bit 5 mirrors "x locked in either direction" (Hurra's lock_mx).
	CHECK(g_lock_mask == (0x0011 | 0x0020 | 0x0300));
	r = phys(0, 5, 3, 0);  CHECK(r.x == 0 && r.y == 3);
	r = phys(0, -5, 3, 0); CHECK(r.x == 0);
	expect("km.lock_mx()\n", "1\r\n");
	expect("km.lock_mx+()\n", "1\r\n");
	// Unlocking one direction of a fully locked axis leaves the other locked.
	expect("km.lock_mx+(0)\n", "");
	EXPECT_REC(ICC_TAG_PHYS_FILTER, { PF_OP_STATE, 0x11, PF_LOCK_XN, 0, 0, 0, 0 });
	expect("km.lock_mx+()\n", "0\r\n");
	expect("km.lock_mx-()\n", "1\r\n");
	expect("km.lock_mx()\n", "1\r\n");
	CHECK(act_lock_get(5, ACT_LOCK_BOTH));   // what Hurra's lock_mx query reads
	r = phys(0, 5, 0, 0);  CHECK(r.x == 5);
	r = phys(0, -5, 0, 0); CHECK(r.x == 0);
	expect("km.lock_mx(0)\n", "");
	expect("km.lock_mx-()\n", "0\r\n");
	expect("km.lock_mx()\n", "0\r\n");
	CHECK((g_lock_mask & 0x0020) == 0);
	// Wheel: '+' is scroll up.
	expect("km.lock_mw+(1)\n", "");
	r = phys(0, 0, 0, 1);  CHECK(r.w == 0);
	r = phys(0, 0, 0, -1); CHECK(r.w == -1);
	// Directional lock on y.
	expect("km.lock_my-(1)\n", "");
	r = phys(0, 0, -4, 0); CHECK(r.y == 0);
	r = phys(0, 0, 4, 0);  CHECK(r.y == 4);
	// A lock set through the shared state (Hurra's lock_my) reads back here.
	act_lock_set(6, ACT_LOCK_BOTH, true);
	expect("km.lock_my+()\n", "1\r\n");
	act_lock_set(6, ACT_LOCK_POS, false);
	// km.init clears keyboard masks only: locks stay.
	expect("km.init()\n", "");
	EXPECT_REC(ICC_TAG_PHYS_MASK, { 3, 0, 0, 0, 0, 0, 0 });
	expect("km.lock_ml(); km.lock_my-()\n", "1\r\n");
	r = phys(0x01, 0, -4, 0); CHECK(r.b == 0 && r.y == 0);
}

// ── scales ─────────────────────────────────────────────────────────────────
static void test_scales(void) {
	reset_all();
	expect("km.scale_mx()\n", "(1.0, 1.0)\r\n");
	expect("km.scale_mx(0.5)\n", "");
	EXPECT_REC(ICC_TAG_PHYS_FILTER, { PF_OP_SCALE, 0, 1, 0x00, 0x80, 0x00, 0x00 });
	expect("km.scale_mx()\n", "(0.5, 0.5)\r\n");
	// Sub-pixel movement is accumulated: 1, 1 -> 0, 1.
	phys_t r = phys(0, 1, 0, 0); CHECK(r.x == 0);
	r = phys(0, 1, 0, 0);        CHECK(r.x == 1);
	r = phys(0, 7, 0, 0);        CHECK(r.x == 3);   // 3.5 -> 3, 0.5 carried
	r = phys(0, 1, 0, 0);        CHECK(r.x == 1);   // 0.5 + 0.5
	// Directional scale.
	expect("km.scale_my-(2)\n", "");
	EXPECT_REC(ICC_TAG_PHYS_FILTER, { PF_OP_SCALE, 1, 1, 0x00, 0x00, 0x02, 0x00 });
	expect("km.scale_my()\n", "(1.0, 2.0)\r\n");
	expect("km.scale_my-()\n", "2.0\r\n");
	expect("km.scale_my+()\n", "1.0\r\n");
	r = phys(0, 0, -3, 0); CHECK(r.y == -6);
	r = phys(0, 0, 3, 0);  CHECK(r.y == 3);
	// Lock takes priority over scale.
	expect("km.lock_my-(1)\n", "");
	r = phys(0, 0, -3, 0); CHECK(r.y == 0);
	// Scroll scale.
	expect("km.scale_mw(3)\n", "");
	r = phys(0, 0, 0, 1); CHECK(r.w == 3);
	// 0 drops input; out-of-range ignored.
	expect("km.scale_mx(0)\n", "");
	r = phys(0, 9, 0, 0); CHECK(r.x == 0);
	expect("km.scale_mx(17)\n", "");
	expect("km.scale_mx+()\n", "0.0\r\n");
	// Setting the same value again sends nothing.
	int n = rec_n;
	expect("km.scale_mx(0)\n", "");
	CHECK(rec_n == n);
	// Unit scale and no lock: report untouched.
	expect("km.scale_mx(1); km.scale_my(1); km.scale_mw(1); km.lock_my(0)\n", "");
	r = phys(0, 9, -9, 1); CHECK(!r.changed && r.x == 9 && r.y == -9 && r.w == 1);
}

// ── the filter state is resent while it is not at its defaults ───────────────
static void test_filter_refresh(void) {
	reset_all();
	advance_ms(300);
	CHECK(rec_n == 0);                   // defaults: nothing to resend
	expect("km.lock_mw-(1); km.scale_my+(0.25)\n", "");
	rec_n = 0;
	// A record lost on the link is repaired by the next resend.
	phys_filter_reset();
	advance_ms(FILTER_REFRESH_MS);
	CHECK(rec_n == 2);
	EXPECT_REC(ICC_TAG_PHYS_FILTER, { PF_OP_SCALE, 1, 0, 0x00, 0x40, 0x00, 0x00 });
	phys_t r = phys(0, 0, 4, -1);
	CHECK(r.y == 1 && r.w == 0);
}

// ── catch_xy: last N ms of history, immediate reply ─────────────────────────
static void test_catch_xy(void) {
	reset_all();
	expect("km.catch_xy()\n", "(0, 0)\r\n");
	phys(0, 10, -4, 0);
	expect("km.move(5, 1)\n", "");      // software movement this ms
	now_ms += 1;
	phys(0, 2, 0, 0);
	expect("km.catch_xy(1000)\n", "(12, -4)\r\n");
	expect("km.catch_xy(1000, true)\n", "(17, -3)\r\n");
	expect("km.catch_xy(1)\n", "(2, 0)\r\n");
	expect("km.catch_xy(0)\n", "(0, 0)\r\n");
	// Window boundary: the movement at t=1000 is covered until t=1999.
	now_ms = 1999;
	expect("km.catch_xy()\n", "(12, -4)\r\n");
	now_ms = 2000;
	expect("km.catch_xy()\n", "(2, 0)\r\n");
	now_ms = 5000;
	expect("km.catch_xy()\n", "(0, 0)\r\n");
	// A wheel-only report adds no x / y.
	ferrum_phys_mouse(0, 7, 7, 1, false, true);
	expect("km.catch_xy(5)\n", "(0, 0)\r\n");
	// Last-result rule with catch_xy in a ';' line.
	phys(0, 3, 3, 0);
	expect("km.catch_xy(5); km.version()\n", "kmbox: Ferrum\r\n");
	expect("km.version(); km.catch_xy(5)\n", "(3, 3)\r\n");
}

// ── mouse buttons: press / release / click timing ──────────────────────────
static void test_buttons(void) {
	reset_all();
	expect("km.left(1)\n", "");
	CHECK(inj_buttons == 1);
	advance_ms(1000);
	CHECK(inj_buttons == 1);              // a software press lasts indefinitely
	// Release: forced release 125-175 ms, then the physical state.
	expect("km.left(0)\n", "");
	CHECK(inj_buttons == 0);
	CHECK(g_btn_frel == 0x01);
	phys_t r = phys(0x01, 0, 0, 0);       // user is holding left
	CHECK(r.b == 0);
	CHECK(synth_buttons(0) == 0);
	advance_ms(124);
	r = phys(0x01, 0, 0, 0); CHECK(r.b == 0);
	advance_ms(52);
	r = phys(0x01, 0, 0, 0); CHECK(r.b == 1 && !r.changed);
	CHECK(synth_buttons(0) == 1);
	EXPECT_REC(ICC_TAG_PHYS_FILTER, { PF_OP_STATE, 0, 0, 0, 0, 0, 0 });
	phys(0x00, 0, 0, 0);

	// Click: pressed 75-125 ms, forced release 125-175 ms, then physical.
	expect("km.click(1)\n", "");
	CHECK(inj_buttons == 2);
	advance_ms(74);
	CHECK(inj_buttons == 2);
	advance_ms(52);
	CHECK(inj_buttons == 0);
	r = phys(0x02, 0, 0, 0); CHECK(r.b == 0);
	advance_ms(176);
	r = phys(0x02, 0, 0, 0); CHECK(r.b == 2);
	phys(0x00, 0, 0, 0);

	// A click overrides a press in place.
	expect("km.middle(1); km.click(2)\n", "");
	CHECK(inj_buttons == 4);
	advance_ms(126);
	CHECK(inj_buttons == 0);
	advance_ms(200);

	// No Button Release: releases only drop the software press.
	expect("ferrum.no_button_release(1)\n", "");
	expect("ferrum.no_button_release()\n", "1\r\n");
	expect("km.side1(1); km.side1(0)\n", "");
	r = phys(0x08, 0, 0, 0); CHECK(r.b == 0x08);
	phys(0x00, 0, 0, 0);
	expect("ferrum.no_button_release(0)\n", "");

	// Hardware Override: a physical release takes back a software press.
	expect("km.right(1)\n", "");
	CHECK(inj_buttons == 2);
	phys(0x02, 0, 0, 0);
	phys(0x00, 0, 0, 0);
	CHECK(inj_buttons == 0);

	// Get Button State reads the physical button.
	expect("km.left(1)\n", "");
	expect("km.left()\n", "0\r\n");
	phys(0x01, 0, 0, 0);
	expect("km.left()\n", "1\r\n");
	expect("km.right()\n", "0\r\n");
}

// ── keyboard ───────────────────────────────────────────────────────────────
static void test_keyboard(void) {
	reset_all();
	// Key strings and numbers.
	expect("km.down(\"a\")\n", "");
	CHECK(injected_key(4));
	expect("km.down('shift-l')\n", "");
	CHECK(inj_mod & 0x02);
	// isdown reads the physical key; unknown key names read 0.
	expect("km.isdown(4)\n", "0\r\n");
	phys_kb(0, 4, 0, NULL, NULL);
	expect("km.isdown('a')\n", "1\r\n");
	expect("km.isdown(\"nosuchkey\")\n", "0\r\n");
	phys_kb(0x20, 0, 0, NULL, NULL);       // right shift held
	expect("km.isdown('shift-r')\n", "1\r\n");
	phys_kb(0, 0, 0, NULL, NULL);
	// Up: forced release 125-175 ms hides the physical key, then it returns.
	rec_n = 0;
	expect("km.up(4)\n", "");
	CHECK(!injected_key(4));
	CHECK(rec_n == 1 && rec_tag[0] == ICC_TAG_PHYS_FILTER &&
	      memcmp(rec_b[0], (const uint8_t[7]){ PF_OP_KEY, 4, 1, 0, 0, 0, 0 }, 7) == 0);
	uint8_t keys[6], mod;
	phys_kb(0, 4, 5, &mod, keys);
	CHECK(keys[0] == 0 && keys[1] == 5);
	advance_ms(176);
	EXPECT_REC(ICC_TAG_PHYS_FILTER, { PF_OP_KEY, 4, 0, 0, 0, 0, 0 });
	phys_kb(0, 4, 5, &mod, keys);
	CHECK(keys[0] == 4);
	phys_kb(0, 0, 0, NULL, NULL);
	// A modifier's forced release travels in the state record.
	expect("km.up('shift-l')\n", "");
	EXPECT_REC(ICC_TAG_PHYS_FILTER, { PF_OP_STATE, 0, 0, 0x02, 0, 0, 0 });
	phys_kb(0x03, 0, 0, &mod, NULL);
	CHECK(mod == 0x01);
	advance_ms(176);
	phys_kb(0x03, 0, 0, &mod, NULL);
	CHECK(mod == 0x03);
	phys_kb(0, 0, 0, NULL, NULL);
	// Press: down 75-125 ms, then released.
	expect("km.press(6)\n", "");
	CHECK(injected_key(6));
	advance_ms(74);
	CHECK(injected_key(6));
	advance_ms(52);
	CHECK(!injected_key(6));
	advance_ms(200);
	// Multi lists beyond 6 entries are accepted; each key handled.
	expect("km.multidown(4, 5, 6, 7, 8, 9, 10, 11)\n", "");
	CHECK(injected_key(4) && injected_key(9));
	expect("km.multiup(4, 5, 6, 7, 8, 9, 10, 11)\n", "");
	CHECK(!injected_key(4) && !injected_key(9));
	advance_ms(200);
	expect("km.multipress('a', 'b')\n", "");
	CHECK(injected_key(4) && injected_key(5));
	advance_ms(126);
	CHECK(!injected_key(4) && !injected_key(5));
	advance_ms(200);
	// Hardware Override on keys.
	expect("km.down(7)\n", "");
	phys_kb(0, 7, 0, NULL, NULL);
	phys_kb(0, 0, 0, NULL, NULL);
	CHECK(!injected_key(7));
	// Masks: state 0/1, modifiers too; km.init clears them.
	expect("km.mask(4, 1)\n", "");
	EXPECT_REC(ICC_TAG_PHYS_MASK, { 1, 4, 1, 0, 0, 0, 0 });
	expect("km.mask(4)\n", "1\r\n");
	expect("km.mask(225, 1)\n", "");
	phys_kb(0x02, 4, 0, &mod, keys);
	CHECK(mod == 0 && keys[0] == 0);
	expect("km.init()\n", "");
	expect("km.mask(4)\n", "0\r\n");
	expect("km.mask(225)\n", "0\r\n");
	phys_kb(0x02, 4, 0, &mod, keys);
	CHECK(mod == 0x02 && keys[0] == 4);
	// km.init leaves injected keys alone (only masks are cleared).
	expect("km.down(8); km.init()\n", "");
	CHECK(injected_key(8));
}

// ── devices ────────────────────────────────────────────────────────────────
static void test_devices(void) {
	reset_all();
	expect("km.has_mouse()\n", "1\r\n");
	expect("km.has_keyboard()\n", "1\r\n");
	expect("km.has_controller()\n", "0\r\n");
	expect("device.VID()\n", "VID=1234\r\n");
	expect("device.PID()\n", "PID=abcd\r\n");
	m_attached = false;
	expect("km.has_mouse()\n", "0\r\n");
	expect("device.VID()\n", "VID=046d\r\n");
	expect("device.PID()\n", "PID=c53f\r\n");
	k_attached = false;
	expect("km.has_keyboard()\n", "0\r\n");
	m_attached = k_attached = true;
	// No controller support: idle state, overrides discarded.
	expect("km.controller()\n", "(0, 0, 0, 0, 0, 0, 0)\r\n");
	expect("km.controller_axes(1); km.controller_axes()\n", "1\r\n");
	expect("km.controller_buttons()\n", "0\r\n");
}

// ── ferrum.* ───────────────────────────────────────────────────────────────
static void dummy_filter(int16_t ix, int16_t iy, int16_t *ox, int16_t *oy) { *ox = ix; *oy = iy; }
static const act_stream_filter_t dummy = { dummy_filter };

static void test_ferrum_cmds(void) {
	reset_all();
	clear_out(); send("ferrum.version()\n");
	CHECK(out[0] == 'v' && out_len > 3 && memcmp(out + out_len - 2, "\r\n", 2) == 0);
	expect("ferrum.settings_locked()\n", "0\r\n");

	// Move Multiplier with carried remainders.
	expect("ferrum.move_multiplier()\n", "1.0\r\n");
	expect("ferrum.move_multiplier(0.5)\n", "");
	expect("ferrum.move_multiplier()\n", "0.5\r\n");
	inj_mouse_calls = 0;
	expect("km.move(1, 0)\n", "");
	CHECK(inj_mouse_calls == 0);          // (0, 0) is not sent
	expect("km.move(1, 0)\n", "");
	CHECK(inj_dx == 1);
	expect("km.move(-3, 4)\n", "");
	CHECK(inj_dx == 0 && inj_dy == 2);    // -1.5 -> -1, 0.5 carried
	expect("ferrum.move_multiplier(2)\n", "");   // out of range: ignored
	expect("ferrum.move_multiplier()\n", "0.5\r\n");
	expect("ferrum.move_multiplier(1)\n", "");

	// Mouse Output Humanization switches the km.move streaming filter.
	act_set_stream_filter(&dummy);
	expect("ferrum.mouse_rendering()\n", "1\r\n");
	expect("ferrum.mouse_rendering(0)\n", "");
	CHECK(act_get_stream_filter() == NULL);
	expect("ferrum.mouse_rendering()\n", "0\r\n");
	expect("ferrum.mouse_rendering(1)\n", "");
	CHECK(act_get_stream_filter() == &dummy);
	act_set_stream_filter(NULL);

	// Allow Input Before First Device Report (off): input dropped until the
	// device has sent a report.
	m_seen = false;
	inj_mouse_calls = 0;
	expect("km.move(5, 5); km.left(1); km.wheel(1)\n", "");
	CHECK(inj_mouse_calls == 0);
	k_seen = false;
	expect("km.down(4)\n", "");
	CHECK(!injected_key(4));
	expect("ferrum.no_baseline_frame()\n", "0\r\n");
	expect("ferrum.no_baseline_frame(1)\n", "");
	expect("km.move(5, 5); km.down(4)\n", "");
	CHECK(inj_mouse_calls == 1 && injected_key(4));
	m_seen = k_seen = true;

	// Serial spoofing is unavailable (descriptors live on the merge core):
	// no response and no change, as for a device that isn't connected.
	expect("ferrum.serial_mouse()\n", "");
	expect("ferrum.serial_mouse(\"ABC 1\")\n", "");
	expect("ferrum.serial_keyboard()\n", "");
	expect("ferrum.serial_mouse_reset()\n", "");
	expect("ferrum.serial_controller()\n", "");

	// ferrum.output is unavailable: it reads 0 and sends no lines.
	expect("ferrum.output()\n", "0\r\n");
	expect("ferrum.output(1)\n", "");
	expect("ferrum.output()\n", "0\r\n");
	advance_ms(5);
	EXPECT_OUT("");
}

// ── Mouse Proxy ────────────────────────────────────────────────────────────
#ifndef FERRUM_HAS_PROXY
static void test_proxy(void) {
	// Unavailable on this core: never starts, fetch returns the empty list,
	// software input is not blocked.
	reset_all();
	expect("mouse_proxy.start(80)\n", "");
	expect("mouse_proxy.fetch()\n", "[  ]\r\n");
	expect("mouse_proxy.modify([(1, 1, 0, 0)])\n", "");
	expect("mouse_proxy.stop()\n", "");
	expect("km.echo(1)\n", "km.echo(1)\r\n>>> ");
	expect("mouse_proxy.fetch()\n", "mouse_proxy.fetch()\r\n[  ]\r\n>>> ");
	inj_mouse_calls = 0;
	expect("km.echo(0); km.move(1, 1)\n", "");
	CHECK(inj_mouse_calls == 1);
}
#else
#include "mouse_proxy.h"
static void test_proxy(void) {
	reset_all();
	int32_t x, y, w; uint8_t b;
	expect("mouse_proxy.fetch()\n", "[  ]\r\n");
	expect("km.lock_ml(1)\n", "");
	expect("mouse_proxy.start(3)\n", "");
	CHECK(mouse_proxy_active());
	// Locks / scales / forced releases do not apply while the proxy runs.
	EXPECT_REC(ICC_TAG_PHYS_FILTER, { PF_OP_STATE, 0x01, 0, 0, 1, 0, 0 });
	CHECK(phys_filter_mouse_active() == false);
	last_phys_btn = 1;                          // held left: not hidden by its lock
	CHECK(synth_buttons(0) == 1);
	last_phys_btn = 0;
	mouse_proxy_record(1, 2, 0, 0, true);           // slot 0
	now_us = 125;  mouse_proxy_record(0, 1, 0, 0, true);   // slot 1
	now_us = 250;                                   // slot 2 in progress
	expect("mouse_proxy.fetch()\n", "[ (1, 2, 0, 0), (0, 1, 0, 0) ]\r\n");
	// Wrong length: ignored, the fetch stays pending.
	expect("mouse_proxy.modify([(9, 9, 0, 0)])\n", "");
	expect("mouse_proxy.modify([(-1, -2, 0, 0), (0, -1, 0, 1)])\n", "");
	// Modified slots are not offered again.
	now_us = 375;
	expect("mouse_proxy.fetch()\n", "[ (0, 0, 0, 0) ]\r\n");
	// Slot n is due once 3 newer completed slots exist behind it.
	CHECK(!mouse_proxy_take(&x, &y, &w, &b));       // cur = 3: nothing due
	now_us = 500;                                   // cur = 4: slot 0 due
	CHECK(mouse_proxy_take(&x, &y, &w, &b) && x == -1 && y == -2 && b == 0);
	CHECK(!mouse_proxy_take(&x, &y, &w, &b));
	now_us = 625;                                   // cur = 5: slot 1 due
	CHECK(mouse_proxy_take(&x, &y, &w, &b) && x == 0 && y == -1 && b == 1);
	// A modify that arrives after its slot was sent is lost.
	expect("mouse_proxy.modify([(7, 7, 0, 0)])\n", "");     // slot 2, still held
	now_us = 1000;
	CHECK(mouse_proxy_take(&x, &y, &w, &b) && x == 7 && y == 7);
	clear_out(); send("mouse_proxy.fetch()\n"); clear_out();
	now_us = 5000;
	CHECK(mouse_proxy_take(&x, &y, &w, &b));
	expect("mouse_proxy.modify([(1, 1, 0, 0), (1, 1, 0, 0), (1, 1, 0, 0), (1, 1, 0, 0)])\n", "");
	// Software mouse input is ignored while the proxy runs.
	inj_mouse_calls = 0;
	expect("km.move(5, 5); km.left(1); km.click(0); km.wheel(1)\n", "");
	CHECK(inj_mouse_calls == 0);
	// Echo: the reply sits between the echoed line and the prompt.
	expect("km.echo(1)\n", "km.echo(1)\r\n>>> ");
	now_us = 5125;
	expect("mouse_proxy.fetch()\n", "mouse_proxy.fetch()\r\n[ (0, 0, 0, 0), (0, 0, 0, 0), (0, 0, 0, 0) ]\r\n>>> ");
	expect("mouse_proxy.stop()\n", "mouse_proxy.stop()\r\n>>> ");
	CHECK(!mouse_proxy_active());
	EXPECT_REC(ICC_TAG_PHYS_FILTER, { PF_OP_STATE, 0x01, 0, 0, 0, 0, 0 });
	CHECK(phys_filter_mouse_active());
	expect("km.lock_ml(0)\n", "km.lock_ml(0)\r\n>>> ");
	expect("mouse_proxy.fetch()\n", "mouse_proxy.fetch()\r\n[  ]\r\n>>> ");
	// Can't start before the mouse has sent a report (unless no_baseline_frame).
	m_seen = false;
	expect("mouse_proxy.start(80)\n", "mouse_proxy.start(80)\r\n>>> ");
	CHECK(!mouse_proxy_active());
	m_seen = true;
	expect("mouse_proxy.start(2)\n", "mouse_proxy.start(2)\r\n>>> ");   // < 3: rejected
	CHECK(!mouse_proxy_active());
	expect("mouse_proxy.start(80)\n", "mouse_proxy.start(80)\r\n>>> ");
	CHECK(mouse_proxy_active());
	expect("mouse_proxy.stop()\n", "mouse_proxy.stop()\r\n>>> ");

	// Full-size modify line (240 frames) fits FERRUM_LINE_MAX.
	expect("km.echo(0)\n", "");
	now_us = 0;
	expect("mouse_proxy.start(240)\n", "");
	now_us = 241 * 125;
	clear_out(); send("mouse_proxy.fetch()\n");
	size_t frames = 0;
	for (size_t i = 0; i < out_len; i++) if (out[i] == '(') frames++;
	CHECK(frames == 240);
	static char line[9000];
	size_t n = (size_t)snprintf(line, sizeof(line), "mouse_proxy.modify([");
	for (int i = 0; i < 240; i++)
		n += (size_t)snprintf(line + n, sizeof(line) - n, "%s(-32768, 32767, -128, 31)", i ? ", " : "");
	snprintf(line + n, sizeof(line) - n, "])\n");
	expect(line, "");
	now_us += 125;
	CHECK(mouse_proxy_take(&x, &y, &w, &b) && x == -32768 && y == 32767 && w == -128 && b == 31);
	expect("mouse_proxy.stop()\n", "");
}
#endif

int main(void) {
	test_echo_and_lines();
	test_callbacks();
	test_locks();
	test_scales();
	test_filter_refresh();
	test_catch_xy();
	test_buttons();
	test_keyboard();
	test_devices();
	test_ferrum_cmds();
	test_proxy();
#ifdef FERRUM_HAS_PROXY
	const char *name = "ferrum_test (with Mouse Proxy)";
#else
	const char *name = "ferrum_test";
#endif
	if (failures) { printf("%s: %d FAILED\n", name, failures); return 1; }
	printf("%s: all passed\n", name);
	return 0;
}
