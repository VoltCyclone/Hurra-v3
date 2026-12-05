// src/phys_filter.c — physical-input filter (see phys_filter.h)
#include "phys_filter.h"
#include "actions.h"
#include <string.h>

static uint8_t  s_btn_kill;           // bits 0..4
static uint8_t  s_axis_lock;          // PF_LOCK_*
static uint8_t  s_mod_kill;           // forced-released modifiers
static uint32_t s_scale_q16[3][2] = {  // [axis][0 '+', 1 '-'], 1.0 until set
	{PF_Q16_ONE, PF_Q16_ONE}, {PF_Q16_ONE, PF_Q16_ONE}, {PF_Q16_ONE, PF_Q16_ONE}};
static int64_t  s_acc[3];             // Q16 sub-pixel remainder per axis
static uint8_t  s_keys[PF_MAX_KEYS];  // forced-released keycodes
static uint8_t  s_nkeys;
static bool     s_axis_active;        // any axis lock or non-unit scale
static bool     s_suspend;            // Mouse Proxy running: mouse filter off

static void refresh(void)
{
	bool any = s_axis_lock != 0;
	for (int a = 0; a < 3; a++)
		if (s_scale_q16[a][0] != PF_Q16_ONE || s_scale_q16[a][1] != PF_Q16_ONE) any = true;
	s_axis_active = any;
}

void phys_filter_reset(void)
{
	s_btn_kill = 0;
	s_axis_lock = 0;
	s_mod_kill = 0;
	for (int a = 0; a < 3; a++) {
		s_scale_q16[a][0] = s_scale_q16[a][1] = PF_Q16_ONE;
		s_acc[a] = 0;
	}
	s_nkeys = 0;
	s_axis_active = false;
	s_suspend = false;
}

static int key_find(uint8_t k)
{
	for (int i = 0; i < s_nkeys; i++) if (s_keys[i] == k) return i;
	return -1;
}

void phys_filter_record(const uint8_t b[7])
{
	switch (b[0]) {
	case PF_OP_STATE:
		s_btn_kill  = b[1] & 0x1Fu;
		s_axis_lock = b[2] & 0x3Fu;
		s_mod_kill  = b[3];
		s_suspend   = (b[4] & 1u) != 0;
		break;
	case PF_OP_SCALE: {
		if (b[1] > 2 || b[2] > 1) return;
		uint32_t q = (uint32_t)b[3] | ((uint32_t)b[4] << 8) |
		             ((uint32_t)b[5] << 16) | ((uint32_t)b[6] << 24);
		if (s_scale_q16[b[1]][b[2]] == q) return;   // resend: keep the remainder
		s_scale_q16[b[1]][b[2]] = q;
		s_acc[b[1]] = 0;
		break;
	}
	case PF_OP_KEY: {
		int i = key_find(b[1]);
		if (b[2] && i < 0 && b[1] && s_nkeys < PF_MAX_KEYS) s_keys[s_nkeys++] = b[1];
		else if (!b[2] && i >= 0) s_keys[i] = s_keys[--s_nkeys];
		return;
	}
	case PF_OP_RESET:
		phys_filter_reset();
		return;
	default:
		return;
	}
	refresh();
}

bool phys_filter_mouse_active(void)
{
	return !s_suspend && (s_btn_kill || s_axis_active);
}

// (a >> 16) rounded toward zero.
static int32_t q16_trunc(int64_t a)
{
	return (int32_t)(a >= 0 ? (a >> 16) : -((-a) >> 16));
}

static bool axis(int a, int32_t *v)
{
	int32_t val = *v;
	if (val == 0) return false;
	int dir = val > 0 ? 0 : 1;
	if (s_axis_lock & (1u << (a * 2 + dir))) { *v = 0; return true; }   // lock wins
	uint32_t q = s_scale_q16[a][dir];
	if (q == PF_Q16_ONE) return false;
	int64_t acc = s_acc[a] + (int64_t)val * q;
	int32_t o = q16_trunc(acc);
	s_acc[a] = acc - (int64_t)o * 65536;
	*v = o;
	return o != val;
}

bool phys_filter_mouse(uint8_t *btn, int32_t *x, int32_t *y, int32_t *w,
                       bool xy_here, bool wheel_here)
{
	bool changed = false;
	if (xy_here) {
		if (*btn & s_btn_kill) { *btn &= (uint8_t)~s_btn_kill; changed = true; }
		if (s_axis_active) {
			changed |= axis(0, x);
			changed |= axis(1, y);
		}
	}
	if (wheel_here && s_axis_active) changed |= axis(2, w);
	return changed;
}

uint8_t phys_filter_synth_buttons(uint8_t injected, uint8_t phys_raw)
{
	uint8_t kill = s_suspend ? 0 : s_btn_kill;
	return (uint8_t)(injected | (phys_raw & 0x1Fu & ~kill));
}

bool phys_filter_kb_active(void)
{
	return s_mod_kill || s_nkeys || act_phys_kb_mask_active();
}

static uint8_t mod_kill(void)
{
	uint8_t kill = s_mod_kill;
	if (act_phys_kb_mask_active())
		for (int i = 0; i < 8; i++)
			if (act_phys_key_masked((uint8_t)(0xE0 + i))) kill |= (uint8_t)(1u << i);
	return kill;
}

static bool key_killed(uint8_t k)
{
	return key_find(k) >= 0 || act_phys_key_masked(k);
}

bool phys_filter_keyboard(uint8_t *mod, uint8_t keys[6])
{
	bool changed = false;
	uint8_t kill = mod_kill();
	if (*mod & kill) { *mod &= (uint8_t)~kill; changed = true; }
	for (int i = 0; i < 6; i++)
		if (keys[i] && key_killed(keys[i])) { keys[i] = 0; changed = true; }
	return changed;
}

void phys_filter_synth_keyboard(uint8_t *mod, uint8_t keys[6],
                                uint8_t phys_mod, const uint8_t phys_keys[6])
{
	*mod |= (uint8_t)(phys_mod & ~mod_kill());
	for (int i = 0; i < 6; i++) {
		uint8_t k = phys_keys[i];
		if (k < 4 || key_killed(k)) continue;        // 0..3: none / error codes
		bool have = false;
		int free_slot = -1;
		for (int j = 0; j < 6; j++) {
			if (keys[j] == k) have = true;
			if (!keys[j] && free_slot < 0) free_slot = j;
		}
		if (!have && free_slot >= 0) keys[free_slot] = k;
	}
}
