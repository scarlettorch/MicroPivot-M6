/* SPDX-License-Identifier: Apache-2.0 */
#include "fixture.h"
#include <math.h>

bool fixture_hold(struct fixture_permit *p, uint32_t token, uint32_t seq, int64_t now)
{
	if (!token || p->token != token || !seq || seq != p->seq + 1 || now >= p->deadline) {
		p->token = 0;
		return false;
	}
	p->seq = seq;
	p->deadline = now + FIXTURE_LEASE_MS;
	return true;
}

bool fixture_mapping(const struct m6_dm_axis *a, unsigned i)
{
	return i < 6 && a->id == i + 1 && !a->master && a->mode == DM_MIT &&
	       a->sign == (i == 4 ? -1 : 1) && a->timeout_ticks == 2000 &&
	       a->mapping.position == 12.5f && a->mapping.velocity == (i < 3 ? 10 : 30) &&
	       a->mapping.torque == (i < 3 ? 28 : 10);
}

bool fixture_sample(const struct m6_dm_sample *s, unsigned i, bool active, float q, float q0,
		    float pm)
{
	const struct dm_feedback *f = &s->motor;
	bool on = i == 1 && active;
	float dq = q - q0;
	float dpm = (i == 4 ? -1 : 1) * (f->position - pm);
	/* Check both the output encoder and the control coordinate independently.
	 * 0.15 degrees refers to the commanded increment, NOT a bound on motion. */
	float limit = (on ? 0.30f : 0.12f) * FIXTURE_RAD;
	return i < 6 && f->state == (on ? 1 : 0) && f->motor_temperature < 55 &&
	       f->mos_temperature < 55 && fabsf(pm) < 12.0f && fabsf(f->velocity) <= 0.05f &&
	       fabsf(f->torque) <= 0.35f && fabsf(dq) <= limit && fabsf(dpm) <= limit &&
	       fabsf(dpm - dq) <= 0.12f * FIXTURE_RAD &&
	       (!on || (dq >= -0.10f * FIXTURE_RAD && dpm >= -0.10f * FIXTURE_RAD));
}

float fixture_delta(unsigned ms)
{
	if (ms >= FIXTURE_DURATION_MS) {
		return 0;
	}
	unsigned half = FIXTURE_DURATION_MS / 2;
	float t = (float)(ms > half ? FIXTURE_DURATION_MS - ms : ms) / half;
	return FIXTURE_PEAK * (t * t * (3 - 2 * t));
}

bool fixture_pack(const struct m6_dm_axis *axis, float pm, float delta, uint8_t data[8])
{
	if (!fixture_mapping(axis, 1) || !(fabsf(pm) < 12.0f) ||
	    !(delta >= 0 && delta <= FIXTURE_PEAK)) {
		return false;
	}
	/* Quantized MIT fields, zero requested velocity/feedforward. These gains
	 * are for an unloaded response test. There is no output torque limiter. */
	const struct dm_setpoint sp = {.position = pm + delta, .kp = 30, .kd = 0.5f};
	return dm_pack_setpoint(DM_MIT, &axis->mapping, &sp, data) == 8;
}
