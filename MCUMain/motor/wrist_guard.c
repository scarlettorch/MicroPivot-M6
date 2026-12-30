/* SPDX-License-Identifier: Apache-2.0 */
#include "wrist_guard.h"
#include <math.h>

static bool positive(const char **s, uint32_t *v)
{
	*v = 0;
	if (**s == '0') {
		return false;
	}
	while (**s >= '0' && **s <= '9') {
		uint32_t d = *(*s)++ - '0';
		if (*v > (UINT32_MAX - d) / 10) {
			return false;
		}
		*v = 10 * *v + d;
	}
	return *v != 0;
}

bool wrist_renew(struct wrist_lease *p, const char *args, uint64_t now)
{
	uint32_t token, seq;
	if (now >= p->due_us || !positive(&args, &token) || *args++ != ' ' ||
	    !positive(&args, &seq) || *args || token != p->token || seq != p->seq + 1 ||
	    now > UINT64_MAX - WRIST_LEASE_US) {
		p->token = 0;
		return false;
	}
	p->seq = seq;
	p->due_us = now + WRIST_LEASE_US;
	return true;
}

static bool mapping(const struct m6_dm_axis *a, unsigned i)
{
	return i < 6 && a->id == i + 1 && !a->master && a->mode == DM_MIT &&
	       a->sign == (i == 4 ? -1 : 1) && a->timeout_ticks == 2000 &&
	       a->mapping.position == 12.5f && a->mapping.velocity == (i < 3 ? 10 : 30) &&
	       a->mapping.torque == (i < 3 ? 28 : 10);
}

bool wrist_ok(const struct m6_dm_axis *a, unsigned i, const struct m6_dm_sample *s, bool powered,
	      float q, float q0, float pm0)
{
	const struct dm_feedback *m = &s->motor;
	bool on = powered && i == WRIST_J6;
	float dq = (q - q0) / WRIST_RAD;
	float dp = a->sign * (m->position - pm0) / WRIST_RAD;
	float limit = on ? 0.30f : 0.12f;
	return mapping(a, i) && m->state == (on ? 1 : 0) && m->mos_temperature < 55 &&
	       m->motor_temperature < 55 && fabsf(pm0) < 12 && fabsf(m->velocity) <= 0.05f &&
	       fabsf(m->torque) <= (i == WRIST_J6 ? 0.12f : 0.35f) && fabsf(dp) <= limit &&
	       fabsf(dq) <= limit && fabsf(dp - dq) <= 0.12f &&
	       (!on || (dp >= -0.10f && dq >= -0.10f));
}

static bool pack(const struct m6_dm_axis *a, float pm, bool jog, unsigned elapsed_ms,
		 uint8_t data[8], bool centered)
{
	if (!mapping(a, WRIST_J6) || !(fabsf(pm) < 12) ||
	    elapsed_ms >= (jog ? WRIST_JOG_MS : WRIST_HOLD_MS)) {
		return false;
	}
	unsigned half = WRIST_JOG_MS / 2;
	float t = jog ? (float)(elapsed_ms > half ? WRIST_JOG_MS - elapsed_ms : elapsed_ms) / half
		      : 0;
	float delta = WRIST_MAX_DEG * WRIST_RAD * t * t * (3 - 2 * t);
	/* Fixed experimental unloaded gains. P/V/T quantization means zero requested
	 * velocity and feedforward can have a small bias. No gravity compensation. */
	struct dm_setpoint sp = {.position = pm + delta, .kp = 8.0f, .kd = 0.15f};
#ifdef M6_WRIST_RESPONSE
	/* Same fixed gains for the hold and jog. Preserve the legacy replay. */
	if (centered) {
		sp.kp = 24.0f;
		sp.kd = 0.32f;
	}
#endif
	if (dm_pack_setpoint(DM_MIT, &a->mapping, &sp, data) != 8) {
		return false;
	}
	if (centered) {
		/* Use the nearest P code and resolve the zero-speed tie opposite
		 * the zero-torque tie to reduce the static bias. */
		uint32_t p = (uint32_t)lroundf((sp.position + 12.5f) * (65535.0f / 25.0f));
		if (p > 65535U || data[2] != 0x7f || (data[3] >> 4) != 0xf ||
		    (data[6] & 0xf) != 7 || data[7] != 0xff) {
			return false;
		}
		data[0] = p >> 8;
		data[1] = p & 255U;
		data[2] = 0x80;
		data[3] &= 0x0f;
	}
	return true;
}

#ifdef M6_WRIST_RESPONSE
/* Check the actual encoded fields against the most recent enabled reply.
 * This estimate cannot bound physical torque between samples. */
bool wrist_target_ok(const uint8_t d[8], const struct dm_feedback *m)
{
	unsigned p = (d[0] << 8) | d[1];
	unsigned v = (d[2] << 4) | (d[3] >> 4);
	unsigned kp = ((d[3] & 15) << 8) | d[4];
	unsigned kd = (d[5] << 4) | (d[6] >> 4);
	unsigned ff = ((d[6] & 15) << 8) | d[7];
	if (m->state != 1 || v != 2048 || kp != 196 || kd != 262 || ff != 2047) {
		return false;
	}
	float dp = p * (25.0f / 65535.0f) - 12.5f - m->position;
	float dv = 30.0f / 4095.0f - m->velocity;
	float effort = (kp * 500.0f * dp + kd * 5.0f * dv - 10.0f) / 4095.0f;
	return fabsf(m->velocity) <= 0.05f && fabsf(m->torque) <= 0.12f &&
	       fabsf(effort) <= 0.09f;
}
#endif

/* Retain the exact command encoding used for the archived trials. */
bool wrist_pack(const struct m6_dm_axis *a, float pm, bool jog, unsigned elapsed_ms,
		uint8_t data[8])
{
	return pack(a, pm, jog, elapsed_ms, data, false);
}

bool wrist_pack_centered(const struct m6_dm_axis *a, float pm, bool jog, unsigned elapsed_ms,
			 uint8_t data[8])
{
	return pack(a, pm, jog, elapsed_ms, data, true);
}
