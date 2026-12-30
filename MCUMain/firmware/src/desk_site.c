/* SPDX-License-Identifier: Apache-2.0 */
#include "desk_site.h"
#include "desk_limits.h"

#include "../core/gravity.h"
#include "../motor/six_axis.h"
#include "h723_can.h"
#include "station.h"
#include "stop_input.h"
#include "joint_config.h"

#include <math.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

/* Desk commissioning. Each entry uses output-side radians, seconds, Nm. The
 * PD gains are the measured single-axis jog values; the effort and tracking
 * envelopes stay inside the DM-J4340P-2EC / DM-J4310-2EC wire ranges. */
#define DESK_EPOCH 1U
#define DESK_TOOL 1U
#define DESK_ZONE 1U
#define DESK_PERMIT_US 5000000U
#define DESK_DEADLINE_MARGIN_US 25000000U

static kin_model_t desk_model;
static m6_commissioning desk_cfg;
static bool desk_ready;
static m6_tool_profile desk_tool = M6_TOOL_PROFILE_DEFAULT;
static uint32_t desk_tool_revision = DESK_TOOL;

static atomic_t job_pending, next_pending, inhibited, arm_edge, start_level, power,
	withdrawing, next_error, target_seq, target_done_seq;
static m6_move pending_move;
static m6_move pending_next_move;

static bool desk_stopped_now(void)
{
	return atomic_get(&inhibited) != 0 || m6_aux_stopped();
}

static void apply_tool(void)
{
	if (!desk_ready) {
		return;
	}
	m6_tool_profile_model(&desk_model, &desk_tool);
	/* Keep the compiled workcell margin, but never let the installed physical
	 * tool be narrower than the protocol descriptor says it is. */
	desk_cfg.cell = trip_cell;
	if (desk_tool.radius_mm > desk_cfg.cell.tool_radius_mm) {
		desk_cfg.cell.tool_radius_mm = desk_tool.radius_mm;
	}
	desk_cfg.tool_revision = desk_tool_revision;
	desk_cfg.passive.tool_revision = desk_tool_revision;
}

bool m6_desk_stopped(void)
{
	return desk_stopped_now();
}

static bool desk_bounds(m6_commissioning *p)
{
	p->passive.inset_rad = M6_DESK_INSET_DEG * RAD_PER_DEG;
	for (unsigned i = 0; i < 6; ++i) {
		float lo, hi, home;
		bool hv, configured;
		if (!m6_joint_config_get(i, &home, &hv, &lo, &hi, &configured)) return false;
		p->passive.command_bounds[i] = configured;
		float inset = configured ? 0.f : M6_DESK_INSET_DEG;
		p->passive.min_rad[i] = (lo + inset) * RAD_PER_DEG;
		p->passive.max_rad[i] = (hi - inset) * RAD_PER_DEG;
	}
	return true;
}

bool m6_desk_setup(const kin_model_t *model)
{
	if (!model || desk_ready) {
		return desk_ready;
	}
	desk_model = *model;
	m6_commissioning *p = &desk_cfg;
	*p = (m6_commissioning){0};
#if defined(M6_DESK_POS_VEL)
	p->control_mode = DM_POSITION;
#ifdef M6_DESK_FIXED_TARGET
	p->posvel_fixed_target = true;
	/* XOUT alone can report arrival while PM is still decelerating. */
	p->posvel_done_pm_rad = M6_DESK_DONE_PM_DEG * RAD_PER_DEG;
#endif
#endif
	p->epoch = DESK_EPOCH;
	p->tool_revision = desk_tool_revision;
	p->zone_revision = DESK_ZONE;
	p->cell = trip_cell;
	p->retention = M6_PASSIVE_RETENTION;
	for (unsigned i = 0; i < 6; ++i) {
		p->kp[i] = (const float[]){190, 208, 205, 60, 60, 52}[i];
		p->kd[i] = (const float[]){5, 4.6f, 4.6f, 2.2f, 1.5f, 1.8f}[i];
		p->limits.speed_rad_s[i] = i < 3 ? .30f : (i == 4 ? 1.0f : .45f);
		p->limits.effort_nm[i] = i < 3 ? 3.0f : .65f;
		/* J5 swings at up to 0.43 rad/s after disable away from its natural
		 * rest (~69 degrees), so the desk stop envelope for J5 alone allows
		 * the fall to finish inside the observation window. */
		p->limits.tracking_rad[i] = desk_tracking[i];
		p->limits.settle_rad[i] = desk_settle[i];
		/* Disabled drives report a short settling burst (measured 0.076 rad/s
		 * on J3 right after withdraw) before the mechanism comes to rest. */
		p->limits.still_rad_s[i] = i == 4 ? .9f : .15f;
#if defined(M6_DESK_POS_VEL)
		/* Output-axis motion parameters. The runtime desk-tune command can
		 * override these before the next alignment; values are written to the
		 * drives' RAM when the next job enters POS_VEL. */
		p->limits.speed_rad_s[i] = i < 3 ? 2.0f : 4.0f;
		/* POS_VEL's internal position loop supplies holding torque. It uses
		 * more current than the old external PD profile while loaded. */
		p->limits.effort_nm[i] = i < 3 ? 6.0f : 2.0f;
		p->posvel_speed_rad_s[i] = .55f;
		p->posvel_accel_rad_s2[i] = 1.0f;
		p->posvel_decel_rad_s2[i] = 1.0f;
		p->posvel_arrive_rad[i] = i == 4 ? .03f : .02f;
		/* Reversing J4 left 2.05 deg on XOUT with PM within 0.02 deg.
		 * The wider window also requires PM confirmation on every tick. */
		if (i == 3 && p->posvel_fixed_target) {
			p->posvel_fixed_arrive_rad[i] = M6_DESK_J4_DEG * RAD_PER_DEG;
		}
		p->posvel_still_rad_s[i] = i < 3 ? .15f : .20f;
		/* Selected per-axis drive-loop gains. J4/J5 and the loaded large
		 * axes use higher damping and a lower speed-filter bandwidth; J6
		 * keeps the factory response after the all-axis trial increased its
		 * output ripple at one low pose. */
		p->posvel_gain_override = true;
		p->posvel_deta[i] = i == 5 ? 4.0f : 8.0f;
		p->posvel_v_bw[i] = i == 5 ? 40.0f : 25.0f;
		p->posvel_kp_apr[i] = 54.0f;
		p->posvel_ki_apr[i] = 0.0f;
#endif
#if defined(M6_DESK_POS_VEL)
		/* POS_VEL reverses the wrist load through the gear train. Measured
		 * J4 PM/XOUT disagreement reached 2.0126 degrees during a large
		 * direction reversal. Allow 2.81 degrees for J4/J5 and 1.72 degrees
		 * elsewhere; output/target tracking remains independently bounded. */
		p->encoder_disagreement_rad[i] = i == 3 || i == 4 ? .105f : .030f;
#else
		p->encoder_disagreement_rad[i] = .014f;
#endif
		p->max_feedforward_nm[i] = i < 3 ? 2.5f : .4f;
		p->max_effort_step_nm[i] = i < 3 ? 2.0f : .45f;
		p->max_temperature_c[i] = 60;
		p->passive.max_drift_rad[i] = p->limits.settle_rad[i];
	}
	if (!desk_bounds(p)) return false;
	p->limits.stable_cycles = 20;
	p->limits.settle_timeout_cycles = 1200;
	p->passive.epoch = DESK_EPOCH;
	p->passive.tool_revision = desk_tool_revision;
	p->passive.zone_revision = DESK_ZONE;
#if defined(M6_DESK_POS_VEL)
	p->passive.observe_us = 1200000U;
#else
	p->passive.observe_us = 400000U;
#endif
	desk_ready = true;
	apply_tool();
	return true;
}

bool m6_desk_set_tool(const m6_tool_profile *tool, uint32_t revision)
{
	if (!m6_tool_profile_valid(tool) || !revision || atomic_get(&job_pending) ||
	    atomic_get(&next_pending) || atomic_get(&power)) {
		return false;
	}
	desk_tool = *tool;
	desk_tool_revision = revision;
	apply_tool();
	return true;
}

bool m6_desk_set_tuning(float accel, float decel, float speed, float still)
{
	if (!desk_ready || !isfinite(accel) || !isfinite(decel) ||
	    !isfinite(speed) || !isfinite(still) || !(accel > 0 && accel <= 1) ||
	    !(decel > 0 && decel <= 1) || !(speed > 0 && speed < 10) ||
	    !(still > 0 && still <= 1)) {
		return false;
	}
	for (unsigned i = 0; i < 6; ++i) {
		desk_cfg.posvel_accel_rad_s2[i] = accel;
		desk_cfg.posvel_decel_rad_s2[i] = decel;
		desk_cfg.posvel_speed_rad_s[i] = speed;
		desk_cfg.posvel_still_rad_s[i] = still;
	}
	return true;
}

void m6_desk_get_tuning(float out[4])
{
	if (!out) {
		return;
	}
	out[0] = desk_cfg.posvel_accel_rad_s2[0];
	out[1] = desk_cfg.posvel_decel_rad_s2[0];
	out[2] = desk_cfg.posvel_speed_rad_s[0];
	out[3] = desk_cfg.posvel_still_rad_s[0];
}

bool m6_desk_set_gains(float deta, float v_bw, float kp_apr, float ki_apr)
{
	if (!desk_ready || !isfinite(deta) || !isfinite(v_bw) ||
	    !isfinite(kp_apr) || !isfinite(ki_apr) ||
	    !(deta >= 1 && deta <= 30) || !(v_bw > 0 && v_bw <= 500) ||
	    !(kp_apr >= 0 && ki_apr >= 0)) {
		return false;
	}
	desk_cfg.posvel_gain_override = true;
	for (unsigned i = 0; i < 6; ++i) {
		desk_cfg.posvel_deta[i] = deta;
		desk_cfg.posvel_v_bw[i] = v_bw;
		desk_cfg.posvel_kp_apr[i] = kp_apr;
		desk_cfg.posvel_ki_apr[i] = ki_apr;
	}
	return true;
}

bool m6_desk_set_axis_gains(unsigned axis, float deta, float v_bw,
                            float kp_apr, float ki_apr)
{
	if (!desk_ready || axis < 1 || axis > 6 ||
	    !isfinite(deta) || !isfinite(v_bw) || !isfinite(kp_apr) ||
	    !isfinite(ki_apr) || !(deta >= 1 && deta <= 30) ||
	    !(v_bw > 0 && v_bw <= 500) || !(kp_apr >= 0 && ki_apr >= 0)) {
		return false;
	}
	unsigned i = axis - 1;
	if (!desk_cfg.posvel_gain_override) {
		for (unsigned k = 0; k < 6; ++k) {
			desk_cfg.posvel_deta[k] = 4.0f;
			desk_cfg.posvel_v_bw[k] = 40.0f;
			desk_cfg.posvel_kp_apr[k] = 54.0f;
			desk_cfg.posvel_ki_apr[k] = 0.0f;
		}
	}
	desk_cfg.posvel_gain_override = true;
	desk_cfg.posvel_deta[i] = deta;
	desk_cfg.posvel_v_bw[i] = v_bw;
	desk_cfg.posvel_kp_apr[i] = kp_apr;
	desk_cfg.posvel_ki_apr[i] = ki_apr;
	return true;
}

void m6_desk_get_gains(float out[4])
{
	if (!out) {
		return;
	}
	out[0] = desk_cfg.posvel_gain_override ? desk_cfg.posvel_deta[0] : 0;
	out[1] = desk_cfg.posvel_gain_override ? desk_cfg.posvel_v_bw[0] : 0;
	out[2] = desk_cfg.posvel_gain_override ? desk_cfg.posvel_kp_apr[0] : 0;
	out[3] = desk_cfg.posvel_gain_override ? desk_cfg.posvel_ki_apr[0] : 0;
}

bool m6_desk_pending(void)
{
	return atomic_get(&job_pending) != 0;
}

void m6_desk_clear(void)
{
	atomic_set(&job_pending, 0);
	atomic_set(&next_pending, 0);
	atomic_set(&next_error, 0);
	atomic_set(&arm_edge, 0);
	atomic_set(&start_level, 0);
	atomic_set(&power, 0);
	atomic_set(&withdrawing, 0);
	atomic_set(&inhibited, 0);
}

static bool desk_motion(const float goal_deg[6], uint32_t duration_ms, m6_move *out)
{
	if (!desk_ready || !m6_joint_config_ready() || !goal_deg || !out || desk_stopped_now() ||
	    duration_ms < 1000U || duration_ms > 120000U ||
	    duration_ms % M6_LIFT_PERIOD_MS) {
		return false;
	}
	for (unsigned i = 0; i < 6; ++i) {
		float minimum, maximum, home;
		bool hv, configured;
		if (!m6_joint_config_get(i, &home, &hv, &minimum, &maximum, &configured)) return false;
		float pad = desk_target_pad_deg(i, configured);
		if (!(goal_deg[i] >= minimum + pad && goal_deg[i] <= maximum - pad)) return false;
	}
	return m6_joint_target(out, goal_deg, duration_ms);
}

bool m6_desk_submit(const float goal_deg[6], uint32_t duration_ms)
{
	if (atomic_get(&job_pending) || !desk_motion(goal_deg, duration_ms, &pending_move)) {
		return false;
	}
	atomic_set(&job_pending, 1);
	return true;
}

bool m6_desk_submit_next(const float goal_deg[6], uint32_t duration_ms)
{
	if (atomic_get(&next_pending) || desk_stopped_now() ||
	    !desk_motion(goal_deg, duration_ms, &pending_next_move)) {
		return false;
	}
	atomic_set(&next_error, 0);
	atomic_set(&next_pending, 1);
	return true;
}

bool m6_desk_next_pending(void)
{
	return atomic_get(&next_pending) != 0;
}

bool m6_desk_take_next(m6_move *move)
{
	if (!move || !atomic_get(&next_pending)) {
		return false;
	}
	*move = pending_next_move;
	atomic_set(&next_pending, 0);
	atomic_inc(&target_seq);
	return true;
}

void m6_desk_reject_next(void)
{
	atomic_set(&next_error, 1);
}

bool m6_desk_next_error(void)
{
	return atomic_get(&next_error) != 0;
}

unsigned m6_desk_target_seq(void)
{
	return (unsigned)atomic_get(&target_seq);
}

void m6_desk_target_done(void)
{
	atomic_inc(&target_done_seq);
}

unsigned m6_desk_target_done_seq(void)
{
	return (unsigned)atomic_get(&target_done_seq);
}

static bool site_read(void *ctx, m6_site_inputs *v)
{
	ARG_UNUSED(ctx);
	*v = (m6_site_inputs){0};
	uint64_t now = m6_can_now_us();
	bool powered = atomic_get(&power) != 0;
	/* After the disable frames, keep reporting power until all six drives
	 * actually report disabled. The session's stop observer demands state 0
	 * on the very first observation. */
	if (atomic_get(&withdrawing)) {
		if (m6_can_all_disabled(now + 3000U)) {
			atomic_set(&withdrawing, 0);
			atomic_set(&power, 0);
			powered = false;
		} else {
			powered = true;
		}
	}
	v->sampled_us = now;
	v->epoch = DESK_EPOCH;
	v->tool_revision = desk_tool_revision;
	v->zone_revision = DESK_ZONE;
	v->consent = true;
	v->cell_ok = true;
	v->tcp_clear = true;
	v->group_permitted = true;
	v->permitted_axis = 0;
	v->permit_until_us = now + DESK_PERMIT_US;
	v->power_inhibited = !powered;
	v->power_confirmed = powered;
	v->restrained = false;
	v->support_ok = false;
	v->arm = atomic_get(&arm_edge) != 0;
	v->start = atomic_get(&start_level) != 0;
	return true;
}

static bool site_permitted(void *ctx, uint32_t epoch, uint32_t tool, uint32_t zone)
{
	ARG_UNUSED(ctx);
	return epoch == DESK_EPOCH && tool == desk_tool_revision && zone == DESK_ZONE &&
	       !desk_stopped_now();
}

/* The desk drives stay energized and boot disabled, so the power transition
 * must also switch the MIT enable state on all six axes. Frames use the
 * reference IDs and the caller's absolute deadline. */
static bool desk_power_frames(bool enable, uint64_t deadline_us)
{
	struct m6_dm_frame tx = {.len = 8};
	memset(tx.data, 0xff, 7);
	if (enable) {
		tx.data[7] = 0xfb; /* clear latched errors first */
		for (unsigned i = 0; i < M6_DM_AXES; ++i) {
			tx.id = m6_can_command_id(i);
			struct m6_dm_frame rx;
			if (!m6_can_site_transfer(&tx, &rx, deadline_us)) {
				return false;
			}
		}
		tx.data[7] = 0xfc;
	} else {
		tx.data[7] = 0xfd;
	}
	for (unsigned i = 0; i < M6_DM_AXES; ++i) {
		tx.id = m6_can_command_id(i);
		struct m6_dm_frame rx;
		if (!m6_can_site_transfer(&tx, &rx, deadline_us)) {
			return false;
		}
	}
	return true;
}

static bool site_take_power(void *ctx, const m6_group *g, uint64_t deadline_us)
{
	ARG_UNUSED(ctx);
	ARG_UNUSED(g);
	if (desk_stopped_now()) {
		return false;
	}
	if (!desk_power_frames(true, deadline_us)) {
		return false;
	}
	atomic_set(&arm_edge, 0);
	atomic_set(&power, 1);
	return true;
}

static bool site_withdraw_power(void *ctx, uint64_t deadline_us)
{
	ARG_UNUSED(ctx);
	if (!desk_power_frames(false, deadline_us)) {
		return false;
	}
	atomic_set(&start_level, 0);
	atomic_set(&withdrawing, 1);
	return true;
}

static bool site_feedforward(void *ctx, const m6_group *g, float nm[6])
{
	ARG_UNUSED(ctx);
	if (!g || !nm) {
		return false;
	}
	/* POS_VEL runs entirely in the drives' position/speed/current loops;
	 * the session still samples this hook, but its values are not encoded. */
	if (m6_commissioning_mode(&g->calibration) == DM_POSITION) {
		for (unsigned i = 0; i < 6; ++i) {
			nm[i] = 0.0f;
		}
		return true;
	}
	float out[6];
	if (!m6_gravity_bare(g->last_output_rad, out)) {
		return false;
	}
	for (unsigned i = 0; i < 6; ++i) {
		float cap = desk_cfg.max_feedforward_nm[i];
		nm[i] = fmaxf(-cap, fminf(cap, out[i]));
	}
	return true;
}

static bool site_stop_all(void *ctx)
{
	ARG_UNUSED(ctx);
	/* Best effort: ask the drives to disable now. The CAN watchdog still
	 * covers a dead bus or a partial transfer. */
	desk_power_frames(false, m6_can_now_us() + 2U * 1000U * M6_LIFT_PERIOD_MS);
	atomic_set(&inhibited, 1);
	atomic_set(&start_level, 0);
	atomic_set(&power, 0);
	atomic_set(&withdrawing, 0);
	return true;
}

static const m6_session_ops desk_site = {
	.read = site_read,
	.permitted = site_permitted,
	.take_power = site_take_power,
	.withdraw_power = site_withdraw_power,
	.feedforward = site_feedforward,
	.stop_all = site_stop_all,
	/* Lead the observation scan so its end lands one period after the
	 * previous scan end: spacing = period - lead + scan time. */
	.observation_lead_us = 3000,
	.stop_window_us = 3000000,
};

bool m6_desk_take(m6_joint_job *job)
{
	if (!job || !desk_ready || !atomic_get(&job_pending)) {
		return false;
	}
	/* A completed session leaves the stop latch set from the bus handback.
	 * The worker is the only user between sessions, so a fresh job starts
	 * from a clear desk latch. The aux contact stays an independent veto. */
	atomic_set(&inhibited, 0);
	atomic_set(&arm_edge, 0);
	atomic_set(&start_level, 0);
	atomic_set(&power, 0);
	atomic_set(&withdrawing, 0);
	atomic_inc(&target_seq);
	*job = (m6_joint_job){
		.move = pending_move,
		.calibration = desk_cfg,
		.model = desk_model,
		.site = desk_site,
		.deadline_us =
			UINT64_MAX,
		.hold_after_target = true,
		.cancel_requested = m6_desk_stopped,
	};
	/* SET_JOINT_LIMIT can change Flash between sessions without a reboot. */
	if (!desk_bounds(&job->calibration)) return false;
	atomic_set(&job_pending, 0);
	return true;
}

bool m6_desk_arm(void)
{
	atomic_set(&arm_edge, 1);
	return true;
}

bool m6_desk_start(bool on)
{
	if (!desk_ready || desk_stopped_now()) {
		return false;
	}
	atomic_set(&start_level, on ? 1 : 0);
	return true;
}

bool m6_desk_cancel(void)
{
	atomic_set(&inhibited, 1);
	atomic_set(&start_level, 0);
	return true;
}

bool m6_desk_power(void)
{
	return atomic_get(&power) != 0;
}

bool m6_desk_armed(void)
{
	return atomic_get(&arm_edge) != 0;
}

bool m6_desk_started(void)
{
	return atomic_get(&start_level) != 0;
}

bool m6_desk_withdrawing(void)
{
	return atomic_get(&withdrawing) != 0;
}

void m6_desk_reset_stop(void)
{
	atomic_set(&inhibited, 0);
}
