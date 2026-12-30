/* SPDX-License-Identifier: Apache-2.0 */
#include "jog.h"
#include "fixture.h"
#include "lift_codes.h"
#include <math.h>
#include <string.h>

/* Bench profiles only, in model coordinates. No drive register or zero writes.
 * Level zero is a stationary hold. Zero feedforward including on the shoulder. */
bool jog_plan_init(struct jog_plan *p, unsigned index, int dir, unsigned level)
{
	if (!p) {
		return false;
	}
	*p = (struct jog_plan){0};
	if (index >= 6 || (dir != 1 && dir != -1) || level > 3) {
		return false;
	}
	const bool big = index < 3;
	const float deg[] = {0, .5f, 1, 2};
	/* For the half-degree step, limit the elastic travel before breakaway.
	 * Slower ramps alone do not limit speed once a joint starts moving. */
	const float half_kp[] = {190, 208, 205, 60, 60, 52};
	const float kp_big[] = {30, half_kp[index], 100, 200};
	const float kd_big[] = {.5f, 5.f, 4.6f, 4.6f};
	const float kp_small[] = {24, half_kp[index], 32, 40};
	const float kd_small[] = {.32f, index == 4 ? 2.2f : 1.5f, 1.65f, 1.8f};
	/* Debugging caps for plain jogs: the shoulder measured 1.89 N m against
	 * the old 1.90 N m level-1 limit, and the fallen wrist rejects the old
	 * 0.32 N m cap. The staged approach and sweep paths keep their own
	 * limits below. Hold caps are unchanged. */
	const float cap_big[] = {.45f, 3.0f, 3.5f, 6.0f};
	const float cap_small[] = {.18f, .65f, .82f, 1.2f};
	*p = (struct jog_plan){.index = index,
			       .level = level,
			       .direction = dir,
			       .degrees = deg[level],
			       .ramp_ms = level == 3          ? 3200
					  : level == 2        ? 2000
					  : big || index == 4 ? 1600
							      : 1000,
			       .kp = big ? kp_big[level] : kp_small[level],
			       .kd = big ? kd_big[level] : kd_small[level],
			       .effort_limit = big ? cap_big[level] : cap_small[level]};
	return true;
}

/* An approach is a single bounded forward step. Only J2..J5 need travel
 * from the measured starting pose. No absolute target can be set over USB. */
bool jog_advance_init(struct jog_plan *p, unsigned index, unsigned level)
{
	if (index < 1 || index > 4 || !level || level > 3 || !jog_plan_init(p, index, 1, 1)) {
		return false;
	}
	/* The measured staged paths keep the original level-1 budget. */
	p->effort_limit = index < 3 ? 1.90f : JOG_SMALL_APPROACH_NM;
	const float degrees[] = {0, .5f, 1, 2};
	const unsigned ramp[] = {0, 1200, 1600, 2240};
	p->level = level;
	p->advance = true;
	p->degrees = degrees[level];
	p->ramp_ms = ramp[level];
	return true;
}

unsigned jog_blend_ms(const struct jog_plan *p)
{
	return p->home_leg || (p->index == 4 && p->glide && p->level == JOG_J5_SWEEP_LEVEL)
		       ? JOG_J5_SWEEP_BLEND_MS : 600U;
}

/* At 10 deg / 14.64 s J5 advances nearly one 16-bit MIT position code
 * per four ticks. Stay below the first nonzero-to-nonzero velocity-code
 * transition (0.8395 deg/s) throughout acceleration and braking. */
bool jog_glide_init(struct jog_plan *p, unsigned index, unsigned level)
{
	const float degrees[] = {0, .5f, 1, 2, 4, 6, 10};
	bool sweep = index == 4 && level == JOG_J5_SWEEP_LEVEL;
	if (!level || (!sweep && (level > 5 || (index == 4 && level > 3))) ||
	    (index == 3 && level > 2) ||
	    !jog_advance_init(p, index, 1)) {
		return false;
	}
	p->glide = true;
	p->level = level;
	p->degrees = degrees[level];
	unsigned ms = sweep ? JOG_J5_SWEEP_CRUISE_EQUIV_MS
			    : (unsigned)(p->degrees * (index < 3 ? 800 : 1600));
	p->ramp_ms = jog_blend_ms(p) + (ms < 800 ? 800 : ms);
	return true;
}

/* One forward leg of the measured approach. No arbitrary angles over USB.
 * J1 and J6 are already at the station, and remain monitored throughout. */
bool jog_home_leg_init(struct jog_plan *p, unsigned index, unsigned level)
{
	const unsigned maximum[] = {0, 3, 5, 2, 5, 0};
	const float degrees[] = {0, .5f, 1.f, 2.f, 4.f, 6.f};
	if (index >= 6 || !level || level > maximum[index] || !jog_advance_init(p, index, 1)) {
		return false;
	}
	p->home_leg = p->glide = true;
	p->level = level;
	p->degrees = degrees[level];
	unsigned ms = (unsigned)(p->degrees * (index < 3 ? 800 : 1464));
	p->ramp_ms = jog_blend_ms(p) + (ms < 800 ? 800 : ms);
	return true;
}

/* Fixed offsets use signed, output-side coordinates captured after J6 trim.
 * Each new leg re-anchors its trajectory only, never the encoder offsets. */
float jog_home_gap(unsigned i, float q, float pm)
{
	const float offset[] = {-.14013f, .81868f, .34771f, .27549f, JOG_J5_ORIGIN_DEG, .95096f};
	return fabsf((q - m6_dm_reference[i].sign * pm) / RAD_PER_DEG - offset[i]);
}

static bool home_path(const struct jog_plan *p)
{
	struct jog_plan expected;
	if (!jog_home_leg_init(&expected, p->index, p->level) || !p->advance || !p->glide ||
	    p->direction != 1 || p->degrees != expected.degrees || p->ramp_ms != expected.ramp_ms ||
	    p->kp != expected.kp || p->kd != expected.kd || p->effort_limit != expected.effort_limit) {
		return false;
	}
	const float start[] = {-92.8961f, 34.25442f, 47.92479f, 2.26072f, .93646f, -92.31828f};
	const float goal[] = {-92.67337f, 56.43652f, 117.f, 5.32833f, 65.51208f, -92.44454f};
	float q[6];
	for (unsigned i = 0; i < 6; ++i) {
		q[i] = p->q0[i] / RAD_PER_DEG;
		if (!(jog_home_gap(i, p->q0[i], p->pm0[i]) <= JOG_J5_ENTRY_LIMIT_DEG)) {
			return false;
		}
		if (i == 0 || i == 5) {
			if (!(fabsf(q[i] - goal[i]) <= JOG_PAD_DEG)) {
				return false;
			}
		} else if (!(q[i] >= start[i] - JOG_PAD_DEG && q[i] <= goal[i] + JOG_PAD_DEG)) {
			return false;
		}
	}
	if (!(q[p->index] + p->degrees <= goal[p->index])) {
		return false;
	}
	for (unsigned end = 0; end < 2; ++end) {
		float f = (q[2] - start[2]) / (goal[2] - start[2]);
		for (unsigned i = 1; i <= 4; ++i) {
			float error = q[i] - start[i] - f * (goal[i] - start[i]);
			if (!(fabsf(error) < (i == 3 ? 2.f : 4.f))) {
				return false;
			}
		}
		if (!end) {
			q[p->index] += p->degrees;
		}
	}
	return true;
}

/* Two separately requested wrist legs from measured start regions. Each
 * uses the gains and duration of the corresponding J6 outbound trial. */
bool jog_wrist_home_init(struct jog_plan *p, unsigned level)
{
	if ((level != 2 && level != 3) || !jog_plan_init(p, 5, -1, level)) {
		return false;
	}
	p->advance = true;
	return true;
}

/* J5 alone, from the measured wrist entry. Do not re-zero the relative
 * offset across separate steps or power cycles. J5 sign is negative.
 * Origin is the median of q - signed PM after the J6 trim, in degrees. */
bool jog_j5_entry(const struct jog_plan *p)
{
	return !p->home_leg && p->advance && p->glide && p->index == 4 &&
	       (p->level == JOG_J5_SWEEP_LEVEL || p->q0[4] < -RAD_PER_DEG);
}

bool jog_j5_sweep(const struct jog_plan *p)
{
	return jog_j5_entry(p) && p->level == JOG_J5_SWEEP_LEVEL;
}

float jog_track_limit(const struct jog_plan *p)
{
	if (p->home_leg || jog_j5_sweep(p)) {
		return JOG_J5_SWEEP_TRACK_DEG;
	}
	return jog_j5_entry(p) ? JOG_J5_TRACK_DEG : 1.55f;
}

bool jog_entry_aligned(const struct jog_plan *p, float q, float pm)
{
	if (p->home_leg) {
		return jog_home_gap(p->index, q, pm) <= JOG_J5_ENTRY_LIMIT_DEG;
	}
	if (!jog_j5_entry(p)) {
		return true;
	}
	return fabsf((q + pm) / RAD_PER_DEG - JOG_J5_ORIGIN_DEG) <= JOG_J5_ENTRY_LIMIT_DEG;
}

bool jog_advance_path(const struct jog_plan *p)
{
	if (p && p->home_leg) {
		return home_path(p);
	}
	if (p && p->advance && p->index == 5) {
		const float near[] = {-92.96f, 34.29f, 47.99f, 5.21f, -6.13f,
				      p->level == 3 ? -89.82f : -91.56f};
		struct jog_plan expected;
		if (!jog_wrist_home_init(&expected, p->level) || p->direction != -1 || p->glide ||
		    p->level != expected.level || p->degrees != expected.degrees ||
		    p->ramp_ms != expected.ramp_ms || p->kp != expected.kp ||
		    p->kd != expected.kd || p->effort_limit != expected.effort_limit) {
			return false;
		}
		for (unsigned i = 0; i < 6; ++i) {
			if (!(fabsf(p->q0[i] / RAD_PER_DEG - near[i]) < .25f)) {
				return false;
			}
		}
		return true;
	}
	/* The operator's staging point leaves 3 degrees before the elbow limit. */
	const float low[] = {-95, -1, -1, -6, -1, -95};
	const float high[] = {-90, 56.44f, 117, 5.33f, 65.52f, -90};
	if (!p || !p->advance || p->index < 1 || p->index > 4 || p->direction != 1 ||
	    !(p->degrees > 0)) {
		return false;
	}
	bool sweep = p->glide && p->index == 4 && p->level == JOG_J5_SWEEP_LEVEL;
	bool new_park = sweep && fabsf(p->q0[4] / RAD_PER_DEG - JOG_PARK_J5_DEG) < .20f;
	if (sweep) {
		/* A single forward profile from the parked test pose, never a repeat
		 * from the end pose. The entire sweep uses the entry checks. */
		float q5 = p->q0[4] / RAD_PER_DEG;
		if (!jog_j5_entry(p) ||
		    !(new_park || fabsf(q5 + 5.68f) < .20f || fabsf(q5 + 3.54f) < .20f ||
		      fabsf(q5 + 2.76f) < .20f || fabsf(q5 + 1.75f) < .20f ||
		      fabsf(q5 + .28f) < .20f || fabsf(q5 - 4.30f) < .20f ||
		      fabsf(q5 - 14.26f) < .20f) ||
		    jog_duration(p) != JOG_J5_SWEEP_MS) {
			return false;
		}
	} else if (p->degrees > (p->glide ? 6 : 2)) {
		return false;
	}
	if (p->glide) {
		struct jog_plan expected;
		if (!jog_glide_init(&expected, p->index, p->level) ||
		    p->ramp_ms != expected.ramp_ms || p->degrees != expected.degrees ||
		    p->kp != expected.kp || p->kd != expected.kd ||
		    p->effort_limit != expected.effort_limit) {
			return false;
		}
	}
	/* Bring the bent wrist into the original approach interval with the
	 * other five axes parked. Existing profiles, feedback and workcell
	 * checks apply. The wrist must approach the stage monotonically. */
	if (jog_j5_entry(p)) {
		/* Do not mix the new wrist pose with the former sweep starts. */
		const float parked[] = {-92.96f, 34.29f, 47.99f,
					new_park ? JOG_PARK_J4_DEG : 5.21f, 0.f, -92.44f};
		for (unsigned i = 0; i < 6; ++i) {
			if (i != 4 && !(fabsf(p->q0[i] / RAD_PER_DEG - parked[i]) <
					(i == 5 ? .65f : .35f))) {
				return false;
			}
		}
		return jog_entry_aligned(p, p->q0[4], p->pm0[4]) &&
		       (sweep || (p->q0[4] >= -6.5f * RAD_PER_DEG && p->degrees <= 2.f &&
				  p->q0[4] / RAD_PER_DEG + p->degrees <= 1.f));
	}
	for (unsigned i = 0; i < 6; ++i) {
		float q = p->q0[i] / RAD_PER_DEG;
		if (!(q >= low[i] &&
		      (i == p->index ? q + p->degrees <= high[i] : q <= high[i] + JOG_PAD_DEG))) {
			return false;
		}
	}
	return true;
}

unsigned jog_duration(const struct jog_plan *p)
{
	if (p->advance) {
		return JOG_HOLD_MS + p->ramp_ms + JOG_END_MS;
	}
	return p->level ? JOG_HOLD_MS + 2 * p->ramp_ms + JOG_DWELL_MS + JOG_END_MS : JOG_HOLD_MS;
}

/* Integral of a quintic speed transition, mirrored for deceleration.
 * Zero speed, acceleration and jerk at rest. Constant speed in the middle. */
static float glide_fraction(unsigned elapsed, unsigned duration, unsigned blend)
{
	if (elapsed >= duration) {
		return 1;
	}
	bool decel = elapsed > duration / 2;
	float t = decel ? duration - elapsed : elapsed;
	float u = t / blend;
	float area = t >= blend ? t - .5f * blend : t * u * u * u * (2.5f + u * (u - 3));
	float f = area / (duration - blend);
	return decel ? 1 - f : f;
}

float jog_delta(const struct jog_plan *p, unsigned ms)
{
	if (p->advance && ms > JOG_HOLD_MS) {
		if (p->glide) {
			return p->degrees * RAD_PER_DEG *
			       glide_fraction(ms - JOG_HOLD_MS, p->ramp_ms, jog_blend_ms(p));
		}
		float t = fminf(1.f, (float)(ms - JOG_HOLD_MS) / p->ramp_ms);
		return p->direction * p->degrees * RAD_PER_DEG * t * t * (3 - 2 * t);
	}
	if (!p->level || ms <= JOG_HOLD_MS || ms >= jog_duration(p) - JOG_END_MS) {
		return 0;
	}
	unsigned forward = ms - JOG_HOLD_MS, back = jog_duration(p) - JOG_END_MS - ms;
	float t = fminf(1.f, (float)(forward < back ? forward : back) / p->ramp_ms);
	return p->direction * p->degrees * RAD_PER_DEG * t * t * (3 - 2 * t);
}

/* Derivative of glide_fraction. Only continuous profiles use velocity
 * tracking. The two dwell windows and every diagnostic stay at zero. */
float jog_rate(const struct jog_plan *p, unsigned ms)
{
	if (!p->glide || !p->advance || p->ramp_ms < 1200 || ms <= JOG_HOLD_MS ||
	    ms >= JOG_HOLD_MS + p->ramp_ms) {
		return 0;
	}
	unsigned t = ms - JOG_HOLD_MS;
	unsigned transition = jog_blend_ms(p);
	float u = fminf(1.f, fminf(t, p->ramp_ms - t) / transition);
	float blend = u * u * u * (10 + u * (-15 + 6 * u));
	return p->degrees * RAD_PER_DEG * 1000.f / (p->ramp_ms - transition) * blend;
}

/* The shoulder and elbow can stick near the end of the short return leg.
 * Raise stiffness smoothly only on that leg, keeping the same setpoints,
 * effort budget, speed and position checks. No integral term or overtravel. */
float jog_kp(const struct jog_plan *p, unsigned ms)
{
	unsigned start = JOG_HOLD_MS + p->ramp_ms + JOG_DWELL_MS;
	if (p->advance || p->level != 1 || (p->index != 1 && p->index != 2) || ms <= start) {
		return p->kp;
	}
	float t = fminf(1.f, (float)(ms - start) / p->ramp_ms);
	return p->kp + (270.f - p->kp) * t * t * (3 - 2 * t);
}

bool jog_pack(const struct jog_plan *p, const struct m6_dm_axis *axis, const struct dm_feedback *fb,
	      enum jog_action action, unsigned ms, uint8_t data[8], struct jog_effort *rejected)
{
	if (rejected) {
		*rejected = (struct jog_effort){0};
	}
	if (!p || !axis || !fb || !data || !fixture_mapping(axis, p->index) || !p->ramp_ms ||
	    ms >= jog_duration(p) || ms % JOG_TICK_MS || !(fabsf(p->pm0[p->index]) < 12.f) ||
	    fb->state != (action == JOG_TRACK)) {
		return false;
	}
	float pm = p->pm0[p->index];
	if (action == JOG_ON) {
		memset(data, 0xff, 7);
		data[7] = 0xfc;
		return true;
	}
	if (action == JOG_PRIME) {
		const struct dm_setpoint neutral = {.position = pm};
		return dm_pack_setpoint(DM_MIT, &axis->mapping, &neutral, data) == 8;
	}
	if (action != JOG_TRACK) {
		return false;
	}
	const struct dm_setpoint sp = {
		.position = pm + axis->sign * jog_delta(p, ms), .kp = jog_kp(p, ms), .kd = p->kd};
	uint16_t code;
	if (!m6_position_nearest(sp.position, &code) ||
	    dm_pack_setpoint(DM_MIT, &axis->mapping, &sp, data) != 8) {
		return false;
	}
	data[0] = code >> 8;
	data[1] = code;
	/* Match the signed reference velocity. Keep the old opposing zero
	 * ties on holds. Do not add torque feedforward or change the PD gains. */
	float rate = axis->sign * jog_rate(p, ms);
	if (!(fabsf(rate) <= .022f)) {
		return false;
	}
	unsigned v = rate == 0 ? 2048U
			       : (unsigned)lroundf(2047.5f * (1.f + rate / axis->mapping.velocity));
	/* The first tiny negative J5 rate can round to the positive zero
	 * tie in float arithmetic. Select the nearest code on its own side. */
	if ((p->home_leg || jog_j5_sweep(p)) && rate < 0.f && v == 2048U) {
		v = 2047U;
	}
	data[2] = v >> 4;
	data[3] = ((v & 15) << 4) | (data[3] & 15);
	float dp = code * (25.f / 65535.f) - 12.5f - fb->position;
	float desired_v = ((int)(2 * v) - 4095) * (axis->mapping.velocity / 4095.f);
	float dv = desired_v - fb->velocity;
	float kp = ((data[3] & 15) * 256 + data[4]) * (500.f / 4095.f);
	float kd = (data[5] * 16 + (data[6] >> 4)) * (5.f / 4095.f);
	float estimate = kp * dp + kd * dv - axis->mapping.torque / 4095.f;
	/* Allow extra damping only while moving, with negative mechanical power.
	 * Check the same command without the measured velocity contribution:
	 * a blocked joint must never get the extra budget. No gains or CAN
	 * fields change. Measured torque always retains its original limit. */
	float limit = p->effort_limit;
	float at_rest = kp * dp + kd * desired_v - axis->mapping.torque / 4095.f;
	if (p->degrees > 0.f && ms > JOG_HOLD_MS &&
	    fabsf(fb->velocity) > JOG_STILL_SPEED_RAD_S &&
	    fabsf(fb->velocity) <= JOG_ACTIVE_SPEED_RAD_S && estimate * fb->velocity < 0.f &&
	    fabsf(kp * dp) < limit && fabsf(at_rest) < limit) {
		/* DM-J4340P-2EC and DM-J4310-2EC nameplate ceilings. */
		limit = fminf(JOG_BRAKE_FACTOR * limit, p->index < 3 ? 12.f : 3.5f);
	}
	if (rejected && isfinite(estimate) && fabsf(estimate) >= limit) {
		*rejected = (struct jog_effort){axis->sign * estimate, limit};
	}
	return fabsf(estimate) < limit && fabsf(fb->torque) < p->effort_limit;
}

static const char *motor_check(const struct jog_plan *p, unsigned i, const struct dm_feedback *fb,
			       bool active, float reference, float passive_limit)
{
	bool on = active && i == p->index;
	if (fb->state != on) {
		return "drive";
	}
	if (fb->mos_temperature >= 55 || fb->motor_temperature >= 55) {
		return "temperature";
	}
	if (!(fabsf(fb->velocity) <= (on ? JOG_ACTIVE_SPEED_RAD_S : passive_limit))) {
		return "velocity";
	}
	if (!(fabsf(fb->torque) < (on ? p->effort_limit : (i < 3 ? .35f : .12f)))) {
		return "effort";
	}
	float dp = m6_dm_reference[i].sign * (fb->position - p->pm0[i]) / RAD_PER_DEG;
	if (!on) {
		return fabsf(dp) <= JOG_OTHER_DEG ? NULL : "drift";
	}
	if (!(fabsf(dp) <= p->degrees + JOG_PAD_DEG && dp * p->direction >= -JOG_PAD_DEG)) {
		return "travel";
	}
	return fabsf(reference / RAD_PER_DEG - dp) <= jog_track_limit(p) ? NULL : "tracking";
}

const char *jog_motor_check(const struct jog_plan *p, unsigned i, const struct dm_feedback *fb,
			    bool active, float reference)
{
	return motor_check(p, i, fb, active, reference, JOG_STILL_SPEED_RAD_S);
}

static const char *check_sample(const struct jog_plan *p, unsigned i, const struct dm_feedback *fb,
				float q, bool active, float reference, float passive_limit)
{
	const char *why = motor_check(p, i, fb, active, reference, passive_limit);
	if (why) {
		return why;
	}
	bool on = active && i == p->index;
	float dq = (q - p->q0[i]) / RAD_PER_DEG;
	float dp = m6_dm_reference[i].sign * (fb->position - p->pm0[i]) / RAD_PER_DEG;
	/* Home legs and parked J5 check both channels against the trajectory and
	 * a fixed offset. Retain passive drift checks and all diagnostic limits. */
	if (!(on && (p->home_leg || jog_j5_entry(p))) &&
	    !(fabsf(dp - dq) <= (on ? JOG_GAP_DEG : .15f))) {
		return "encoders";
	}
	if (p->home_leg && !(jog_home_gap(i, q, fb->position) <= JOG_J5_ENTRY_LIMIT_DEG)) {
		return "cumulative_encoders";
	}
	if (i == p->index && !jog_entry_aligned(p, q, fb->position)) {
		return "cumulative_encoders";
	}
	if (!on) {
		return fabsf(dq) <= JOG_OTHER_DEG ? NULL : "drift";
	}
	if (!(fabsf(dq) <= p->degrees + JOG_PAD_DEG && dq * p->direction >= -JOG_PAD_DEG)) {
		return "travel";
	}
	if (!(fabsf(reference / RAD_PER_DEG - dq) <= jog_track_limit(p))) {
		return "tracking";
	}
	return NULL;
}

const char *jog_check(const struct jog_plan *p, unsigned i, const struct dm_feedback *fb, float q,
		      bool active, float reference)
{
	return check_sample(p, i, fb, q, active, reference, JOG_STILL_SPEED_RAD_S);
}

/* A disabled 30 rad/s wrist reports 0.03663 then 0.05128 rad/s at the
 * 0.05 threshold. Only the immediately adjacent code can be confirmed
 * on the next sample. The caller requires a clean history on this axis. */
const char *jog_confirm_wrist(const struct jog_plan *p, unsigned i, const struct dm_feedback *fb,
			     float q, float previous_out_deg, float previous_motor_deg)
{
	if (!p->home_leg || i < 3 || i >= 6 || i == p->index) {
		return "velocity";
	}
	float dq = (q - p->q0[i]) / RAD_PER_DEG;
	float dp = m6_dm_reference[i].sign * (fb->position - p->pm0[i]) / RAD_PER_DEG;
	if (!(fabsf(dq) <= .06f && fabsf(dp) <= .06f &&
	      fabsf(dq - previous_out_deg) <= .04f && fabsf(dp - previous_motor_deg) <= .04f)) {
		return "velocity";
	}
	return check_sample(p, i, fb, q, true, 0, .05130f);
}
