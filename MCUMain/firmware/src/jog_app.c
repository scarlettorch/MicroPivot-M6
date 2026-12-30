/* SPDX-License-Identifier: Apache-2.0 */
/* Dedicated one-axis bench app. No CAN output at boot, no queued moves.
 * USB owns preparation, then only the worker can use CAN until it has stopped. */
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/random/random.h>
#include <zephyr/shell/shell.h>
#include "app.h"
#include "arm_can.h"
#include "fixture.h"
#include "jog_app.h"
#include "station.h"
#include "joint_limits.h"
#include "wrist_guard.h"

BUILD_ASSERT(!IS_ENABLED(CONFIG_MCU_OTA) && !IS_ENABLED(CONFIG_CAN_SHELL));
BUILD_ASSERT(IS_ENABLED(CONFIG_TIMER_HAS_64BIT_CYCLE_COUNTER));
#define VEC    "[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f]"
#define SIX(v) (double)v[0], (double)v[1], (double)v[2], (double)v[3], (double)v[4], (double)v[5]
enum phase {
	IDLE,
	READY,
	RUN,
	STOPPING,
	DONE,
	FAULT
};
static const char *const names[] = {"idle", "ready", "run", "stopping", "done", "fault"};
static enum phase phase;
static struct k_spinlock guard;
static struct wrist_lease lease;
static struct jog_plan plan;
static bool cancelled;
uint64_t trial_cycle_end;
K_SEM_DEFINE(begin_jog, 0, 1);

struct result {
	const char *reason;
	unsigned cycles, axis;
	float peak, last, peak_nm, max_speed, other, other_gap;
	float out_deg, pm_deg, back_deg, gap_deg, pm_peak, entry_peak;
	float other_speed, max_lag;
	struct jog_effort rejected;
	unsigned speed_axis, active_ticks, cruise_ticks;
	bool disabled;
};
static struct result result;

/* Single writer. USB only reads completed cycles and the valid part of
 * the last scan after confirmed disable. No extra CAN requests in RUN. */
#define TRACE_N (JOG_J5_SWEEP_MS / JOG_TICK_MS)
BUILD_ASSERT(JOG_J5_SWEEP_MS % JOG_TICK_MS == 0);
BUILD_ASSERT(JOG_J5_CONFIRM_TICKS > JOG_J5_WINDOW_TICKS && JOG_J5_CONFIRM_TICKS < TRACE_N);
struct trace_tick {
	float ref, output[6], motor[6], velocity[6], effort[6];
	/* Active-axis motor deltas, ordered TRACK reply, STATUS reply, PM.
	 * Only the received prefix is valid on a partial fault tick. */
	float drive[3];
	uint8_t mask, replies;
};
static struct trace_tick history[TRACE_N];
static unsigned recorded;

static void record_axis(struct trace_tick *tick, unsigned i)
{
	const struct reading *a = &axes[i];
	tick->output[i] = (a->q - plan.q0[i]) / RAD_PER_DEG;
	tick->motor[i] = a->axis.sign * (a->sample.motor.position - plan.pm0[i]) / RAD_PER_DEG;
	tick->velocity[i] = a->sample.velocity_rad_s;
	tick->effort[i] = a->sample.effort_nm;
	tick->mask |= 1U << i;
}

uint64_t trial_now(void)
{
	return k_cyc_to_us_floor64(k_cycle_get_64());
}

bool trial_allowed(void)
{
	k_spinlock_key_t k = k_spin_lock(&guard);
	bool ok = phase == RUN && lease.token && !cancelled && trial_now() < lease.due_us;
	k_spin_unlock(&guard, k);
	return ok;
}

/* Re-use the commissioning checks only when the USB shell owns the bus.
 * No automatic change on boot, queries, preparation or fault recovery. */
bool jog_inhibited(void)
{
	k_spinlock_key_t k = k_spin_lock(&guard);
	bool ok = phase == IDLE || (phase == DONE && result.disabled);
	k_spin_unlock(&guard, k);
	return ok;
}

#ifndef M6_J6_CHECK
#define inhibited jog_inhibited()
#define locked    jog_inhibited
#include "timeout_check.h"
#include "timeout_setup.h"
#include "commissioning.h"
#undef locked
#undef inhibited
#endif

/* Start and finish with a complete scan. Never accept a different mapping or
 * a disabled watchdog. A missed read cannot be replaced by cached feedback. */
static const char *scan(bool anchor, unsigned *failed, bool read_only)
{
	for (unsigned n = 1; n <= 6; ++n) {
		unsigned i = (plan.index + n) % 6;
		*failed = i + 1;
		struct reading *a = &axes[i];
		int reg;
		if (read_axis(a, true, &reg)) {
			return "read";
		}
		if (a->axis.timeout_ticks != 2000) {
			return "watchdog";
		}
		if (!fixture_mapping(&a->axis, i) || a->ratio != (i < 3 ? 40 : 10)) {
			return "mapping";
		}
		if (!(fabsf(a->q) < model.joints[i].maximum - 2 * RAD_PER_DEG) ||
		    (!read_only && !m6_config_inside(i, a->q, 0))) {
			return "joint_margin";
		}
		if (!(fabsf(a->pm) < 12 &&
		      fabsf(a->pm - a->sample.motor.position) < .08f * RAD_PER_DEG)) {
			return "alignment";
		}
		if (anchor) {
			plan.q0[i] = a->q;
			plan.pm0[i] = a->pm;
		}
		const char *why = jog_check(&plan, i, &a->sample.motor, a->q, false, 0);
		if (why) {
			return why;
		}
	}
	*failed = 0;
	return NULL;
}

static bool path_ok(void)
{
	if (plan.advance && !jog_advance_path(&plan)) {
		return false;
	}
	m6_path p = {.n = 1};
	float error[6];
	float pad = plan.home_leg || jog_j5_sweep(&plan) ? JOG_J5_SWEEP_TRACK_DEG : JOG_PAD_DEG;
	for (unsigned i = 0; i < 6; ++i) {
		p.q[0][i] = p.q[1][i] = plan.q0[i];
		error[i] = (i == plan.index ? pad : JOG_OTHER_DEG) * RAD_PER_DEG;
	}
	p.q[1][plan.index] += plan.direction * plan.degrees * RAD_PER_DEG;
#ifdef M6_J6_CHECK
	float lo, hi;
	if (plan.index != WRIST_J6 || plan.advance || plan.direction != -1 ||
	    plan.level != 2 || plan.degrees != 1.f ||
	    !m6_joint_config_limit(5, &lo, &hi) ||
	    !(fabsf(plan.q0[5] - (lo + hi) * .5f) <= .25f * RAD_PER_DEG) ||
	    !m6_config_inside(5, p.q[1][5], 2.f * RAD_PER_DEG)) {
		return false;
	}
#endif
	/* Use this jog profile's validated displacement bounds. J6 is
	 * passive when another axis is selected. */
	return m6_config_path_inside(&p, error) &&
	       m6_path_in_cell(&trip_cell, &model, &p, error);
}

/* Include both motor replies, the PM register and the two OFF scans. */
static void record_entry(struct result *r, float q, float pm)
{
	if (plan.home_leg) {
		r->entry_peak = fmaxf(r->entry_peak, jog_home_gap(plan.index, q, pm));
	} else if (jog_j5_entry(&plan)) {
		float off = (q + pm) / RAD_PER_DEG;
		r->entry_peak = fmaxf(r->entry_peak, fabsf(off - JOG_J5_ORIGIN_DEG));
	}
}

static const char *observe(struct result *r, unsigned i, float ref)
{
	const struct reading *a = &axes[i];
	if (!m6_config_inside(i, a->q, 0)) {
		return "joint_limit";
	}
	if (i == plan.index) {
		float dp = a->axis.sign * (a->sample.motor.position - plan.pm0[i]) / RAD_PER_DEG;
		float dq = (a->q - plan.q0[i]) / RAD_PER_DEG;
		r->gap_deg = fmaxf(r->gap_deg, fabsf(dp - dq));
		record_entry(r, a->q, a->sample.motor.position);
		r->pm_peak = fmaxf(r->pm_peak, dp * plan.direction);
		r->peak_nm = fmaxf(r->peak_nm, fabsf(a->sample.motor.torque));
		r->max_speed = fmaxf(r->max_speed, fabsf(a->sample.motor.velocity));
		r->max_lag = fmaxf(r->max_lag, fabsf(ref / RAD_PER_DEG - dq));
	} else {
		float speed = fabsf(a->sample.motor.velocity);
		if (speed > r->other_speed) {
			r->other_speed = speed;
			r->speed_axis = i + 1;
		}
		float dp = a->axis.sign * (a->sample.motor.position - plan.pm0[i]);
		r->other_gap = fmaxf(r->other_gap, fabsf(dp - (a->q - plan.q0[i])) / RAD_PER_DEG);
		r->other = fmaxf(r->other, fabsf(a->q - plan.q0[i]) / RAD_PER_DEG);
	}
	const char *why = jog_check(&plan, i, &a->sample.motor, a->q, true, ref);
	if (!plan.home_leg || i < 3 || i == plan.index || recorded < 2) {
		return why;
	}
	const struct trace_tick *prev = &history[recorded - 2];
	if (!why && fabsf(prev->velocity[i]) > JOG_STILL_SPEED_RAD_S) {
		return jog_confirm_wrist(&plan, i, &a->sample.motor, a->q, prev->output[i],
					 prev->motor[i]);
	}
	if (!why || strcmp(why, "velocity") || recorded >= jog_duration(&plan) / JOG_TICK_MS) {
		return why;
	}
	/* Do not filter repeated events or accept a missing preceding sample.
	 * Record the raw peak, and keep OFF scans and drive diagnostics strict. */
	for (unsigned back = 1; back < recorded && back <= JOG_J5_WINDOW_TICKS; ++back) {
		const struct trace_tick *old = &history[recorded - 1 - back];
		if (!(old->mask & (1U << i)) || !(fabsf(old->velocity[i]) <= JOG_STILL_SPEED_RAD_S)) {
			return why;
		}
	}
	return jog_confirm_wrist(&plan, i, &a->sample.motor, a->q, prev->output[i], prev->motor[i]);
}

/* The short window bounds excursions only. In particular, do not require
 * a minimum encoder span during a catch-up or a temporary reversal. Check
 * forward progress on a full independent interval, once per tick. */
static const char *sweep_progress(unsigned n)
{
	unsigned j = plan.index;
	if (n < JOG_J5_WINDOW_TICKS) {
		return NULL;
	}
	const struct trace_tick *now = &history[n], *old = &history[n - JOG_J5_WINDOW_TICKS];
	float out = now->output[j] - old->output[j];
	float motor = now->drive[2] - old->drive[2];
	if (!(fabsf(out) <= JOG_J5_WINDOW_LIMIT_DEG && fabsf(motor) <= JOG_J5_WINDOW_LIMIT_DEG)) {
		return "rapid_motion";
	}
	if (n < JOG_J5_CONFIRM_TICKS) {
		return NULL;
	}
	const struct trace_tick *prior = &history[n - JOG_J5_CONFIRM_TICKS];
	if (now->ref - prior->ref < .30f) {
		return NULL;
	}
	bool output_ok = now->output[j] - prior->output[j] >= JOG_J5_MIN_PROGRESS_DEG;
	bool motor_ok = now->drive[2] - prior->drive[2] >= JOG_J5_MIN_PROGRESS_DEG;
	return output_ok && motor_ok ? NULL : "no_progress";
}

static const char *cycle(unsigned ms, struct result *r)
{
	if (recorded >= TRACE_N) {
		return "trace_capacity";
	}
	unsigned j = plan.index;
	struct reading *a = &axes[j];
	float ref = jog_delta(&plan, ms);
	struct trace_tick *tick = &history[recorded++];
	*tick = (struct trace_tick){.ref = ref / RAD_PER_DEG};
	r->axis = j + 1;
	uint32_t ticks;
	if (request(a, M6_DM_TIMEOUT, &ticks) || ticks != 2000) {
		return "watchdog";
	}
	const char *why = jog_output(j, JOG_TRACK, &plan, ms, trial_cycle_end, &r->rejected);
	if (why) {
		return why;
	}
	tick->drive[0] = a->axis.sign * (a->sample.motor.position - plan.pm0[j]) / RAD_PER_DEG;
	tick->replies = 1;
	/* TRACK updates the motor only. Check that reply immediately, then
	 * pair it with THIS tick's XOUT, never with the previous tick's scan.
	 * Keep both motor replies checked against the same fresh output. */
	why = jog_motor_check(&plan, j, &a->sample.motor, true, ref);
	if (why) {
		return why;
	}
	if (!a->ready || read_output_angle(a)) {
		return "feedback";
	}
	record_axis(tick, j);
	why = observe(r, j, ref);
	if (why) {
		return why;
	}
	for (unsigned n = 0; n < 6; ++n) {
		unsigned i = (j + n) % 6;
		r->axis = i + 1;
		struct reading *b = &axes[i];
		int reg;
		if (i == j ? request(b, M6_DM_STATUS, NULL) : read_axis(b, false, &reg)) {
			return "feedback";
		}
		record_axis(tick, i);
		if (i == j) {
			tick->drive[1] = tick->motor[j];
			tick->replies = 2;
		}
		why = observe(r, i, ref);
		if (why) {
			return why;
		}
	}
	r->axis = j + 1;
	uint32_t raw;
	if (request(a, M6_DM_PM, &raw)) {
		return "pm";
	}
	float pm = dm_bits_float(raw);
	float dp = (pm - plan.pm0[j]) * a->axis.sign / RAD_PER_DEG;
	if (isfinite(dp)) {
		tick->drive[2] = dp;
		tick->replies = 3;
	}
	if (!(fabsf(pm - a->sample.motor.position) < .15f * RAD_PER_DEG)) {
		return "pm_mismatch";
	}
	if ((plan.home_leg || jog_j5_entry(&plan)) &&
	    !(fabsf(ref / RAD_PER_DEG - dp) <= jog_track_limit(&plan))) {
		return "tracking";
	}
	float dq = (a->q - plan.q0[j]) / RAD_PER_DEG;
	record_entry(r, a->q, pm);
	if (!jog_entry_aligned(&plan, a->q, pm)) {
		return "cumulative_encoders";
	}
	r->peak = fmaxf(r->peak, dq * plan.direction);
	if (plan.home_leg || jog_j5_sweep(&plan)) {
		why = sweep_progress(recorded - 1);
		if (why) {
			return why;
		}
	}
	unsigned blend = jog_blend_ms(&plan);
	if (plan.glide && ms >= JOG_HOLD_MS + blend && ms < JOG_HOLD_MS + plan.ramp_ms - blend) {
		++r->cruise_ticks;
		if (a->sample.velocity_rad_s > .005f) {
			++r->active_ticks;
		}
	}
	if (ms < JOG_HOLD_MS && (fabsf(dq) > .14f || fabsf(dp) > .14f)) {
		return "hold_drift";
	}
	/* 160 ms means distinguish sustained response from a single noisy sample. */
	const unsigned mid = JOG_HOLD_MS + plan.ramp_ms;
	const float scale = (float)JOG_TICK_MS / JOG_DWELL_MS;
	if (ms >= mid && ms < mid + JOG_DWELL_MS) {
		r->out_deg += dq * scale;
		r->pm_deg += dp * scale;
	}
	if (ms >= jog_duration(&plan) - JOG_DWELL_MS) {
		r->back_deg += dq * scale;
	}
	++r->cycles;
	return NULL;
}

static const char *run(struct result *r, bool *touched)
{
	/* Several fresh host packets must arrive before FC. */
	uint64_t start = trial_now();
	while (trial_now() - start < 64000) {
		if (!trial_allowed()) {
			return "cancelled";
		}
		k_msleep(2);
	}
	k_spinlock_key_t k = k_spin_lock(&guard);
	bool fresh = lease.seq >= 3;
	k_spin_unlock(&guard, k);
	if (!fresh) {
		return "heartbeat";
	}
	const char *why = scan(false, &r->axis, false);
	if (why) {
		return why;
	}
	if (!trial_allowed()) {
		return "cancelled";
	}
	unsigned j = plan.index;
	r->axis = j + 1;
	struct reading *a = &axes[j];
	/* Re-anchor just before enabling after the host reviewed the start. */
	plan.pm0[j] = a->pm;
	plan.q0[j] = a->q;
	if (!path_ok()) {
		return "workcell";
	}
	record_entry(r, a->q, a->pm);
	*touched = true;
	if (jog_output(j, JOG_PRIME, &plan, 0, trial_now() + 2000, NULL) ||
	    jog_check(&plan, j, &a->sample.motor, a->q, false, 0)) {
		return "prime";
	}
	if (jog_output(j, JOG_ON, &plan, 0, trial_now() + 2000, NULL) ||
	    jog_check(&plan, j, &a->sample.motor, a->q, true, 0)) {
		return "enable";
	}
	start = trial_now();
	for (unsigned ms = 0; ms < jog_duration(&plan); ms += JOG_TICK_MS) {
		uint64_t due = start + 1000U * ms;
		if (trial_now() > due + 1000) {
			return "late";
		}
		trial_cycle_end = due + 1000U * JOG_TICK_MS;
		why = cycle(ms, r);
		if (why) {
			return why;
		}
		if (trial_now() >= trial_cycle_end) {
			return "deadline";
		}
		while (trial_now() < trial_cycle_end) {
			if (!trial_allowed()) {
				return "cancelled";
			}
			k_busy_wait(20);
		}
	}
	r->axis = 0;
	return NULL;
}

static void execute(void)
{
	recorded = 0;
	struct result r = {0};
	bool touched = false;
	const char *why = run(&r, &touched);
	trial_cycle_end = 0;
	k_spinlock_key_t k = k_spin_lock(&guard);
	if (cancelled || trial_now() >= lease.due_us) {
		why = "cancelled";
	}
	phase = STOPPING;
	lease.token = 0;
	k_spin_unlock(&guard, k);
	unsigned j = plan.index;
	bool fd = !touched || (!jog_output(j, JOG_OFF, NULL, 0, trial_now() + 3000, NULL) &&
			       !axes[j].sample.motor.state);
	k_msleep(160);
	/* Confirm OFF independently of tracking error. Do not feed an uncertain
	 * drive with repeated status requests if the FD was not acknowledged. */
	r.disabled = fd;
	for (unsigned pass = 0; pass < 2 && r.disabled; ++pass) {
		for (unsigned n = 0; n < 6; ++n) {
			unsigned i = (j + n) % 6;
			int reg;
			if (read_axis(&axes[i], false, &reg) || axes[i].sample.motor.state) {
				r.disabled = false;
				r.axis = i + 1;
				break;
			}
			if (!why && fabsf(axes[i].sample.motor.velocity) > JOG_STILL_SPEED_RAD_S) {
				why = "not_still";
				r.axis = i + 1;
			}
			if (i == j) {
				float pm = axes[i].sample.motor.position;
				record_entry(&r, axes[i].q, pm);
				if (!why && !jog_entry_aligned(&plan, axes[i].q, pm)) {
					why = "cumulative_encoders";
					r.axis = j + 1;
				}
				float dp = axes[j].axis.sign * (pm - plan.pm0[j]) / RAD_PER_DEG;
				if (!why && (plan.home_leg || jog_j5_entry(&plan)) &&
				    !(fabsf(dp - plan.degrees) <= (plan.home_leg ? JOG_PAD_DEG :
								    jog_track_limit(&plan)))) {
					why = "residual";
					r.axis = j + 1;
				}
			}
			if (!why && i != j) {
				why = jog_check(&plan, i, &axes[i].sample.motor, axes[i].q, false,
						0);
				if (why) {
					r.axis = i + 1;
				}
			}
		}
		if (!pass) {
			k_msleep(40);
		}
	}
	if (!r.disabled) {
		why = "disable_unconfirmed";
	}
	if (r.disabled) {
		r.last = (axes[j].q - plan.q0[j]) / RAD_PER_DEG;
		float expected = plan.advance ? plan.direction * plan.degrees : 0;
		float residual = jog_j5_entry(&plan) ? jog_track_limit(&plan) : (plan.level ? .65f : .15f);
		if (!why && fabsf(r.last - expected) > residual) {
			why = "residual";
		}
		if (!why && plan.advance &&
		    (!(plan.direction * r.last > .06f && plan.direction * r.out_deg > .06f &&
		       plan.direction * r.pm_deg > .06f) ||
		     fabsf(r.last - r.back_deg) > .15f)) {
			why = "not_retained";
			r.axis = j + 1;
		}
	}
	k = k_spin_lock(&guard);
	if (cancelled && !why) {
		why = "cancelled";
	}
	r.reason = why ? why : "complete";
	result = r;
	phase = why ? FAULT : DONE;
	k_spin_unlock(&guard, k);
}

static void worker(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);
	for (;;) {
		k_sem_take(&begin_jog, K_FOREVER);
		execute();
	}
}
K_THREAD_DEFINE(jog_thread, 16384, worker, NULL, NULL, NULL, K_PRIO_PREEMPT(2), 0, 0);

static int reject(const struct shell *sh, const char *why, unsigned axis)
{
	shell_print(sh, "{\"ok\":false,\"error\":\"%s\",\"axis\":%u}", why, axis);
	return -EPERM;
}

static int trace_read(const struct shell *sh, const char *s)
{
	if (!s[0] || (s[0] == '0' && s[1])) {
		return reject(sh, "trace_index", 0);
	}
	unsigned n = 0;
	for (; *s; ++s) {
		if (*s < '0' || *s > '9' || (n = n * 10 + (*s - '0')) >= recorded) {
			return reject(sh, "trace_index", 0);
		}
	}
	const struct trace_tick *t = &history[n];
	char drive[96] = {0};
	size_t used = 0;
	for (unsigned i = 0; i < t->replies; ++i) {
		int count = snprintf(drive + used, sizeof(drive) - used, "%s%.5f",
				     i ? "," : "", (double)t->drive[i]);
		if (count <= 0 || (size_t)count >= sizeof(drive) - used) {
			return reject(sh, "trace_buffer", 0);
		}
		used += count;
	}
	char buf[768];
	int len = snprintf(buf, sizeof(buf),
			   "{\"ok\":true,\"n\":%u,\"ms\":%u,\"ref\":%.5f,\"mask\":%u,\"out\":" VEC
			   ",\"motor\":" VEC ",\"v\":" VEC ",\"effort\":" VEC ",\"drive\":[%s]}",
			   n, n * JOG_TICK_MS, (double)t->ref, t->mask, SIX(t->output),
			   SIX(t->motor), SIX(t->velocity), SIX(t->effort), drive);
	if (len <= 0 || len >= sizeof(buf)) {
		return reject(sh, "trace_buffer", 0);
	}
	shell_print(sh, "%s", buf);
	return 0;
}

/* Readback remains available with the arm outside the jog envelope. No changes
 * to references, leases or fault state, and no activity on an uncertain bus. */
static int axis_detail(const struct shell *sh, unsigned i)
{
	struct reading *a = &axes[i];
	int reg;
	if (read_axis(a, true, &reg)) {
		return reject(sh, "read", i + 1);
	}
	struct dm_feedback *fb = &a->sample.motor;
	char buf[480];
	int n = snprintf(buf, sizeof(buf),
			 "{\"ok\":true,\"id\":%u,\"drive_state\":%u,\"timeout_ticks\":%u,"
			 "\"mode_id\":%u,\"ratio\":%.2f,\"q_deg\":%.5f,\"limit_deg\":%.3f,"
			 "\"pm_rad\":%.7f,\"mit_rad\":%.7f,\"speed_rad_s\":%.5f,\"effort_nm\":%.5f,"
			 "\"motor_c\":%u,\"mos_c\":%u,\"mapping_ok\":%s}",
			 i + 1, fb->state, a->axis.timeout_ticks, a->axis.mode, (double)a->ratio,
			 (double)(a->q / RAD_PER_DEG),
			 (double)(model.joints[i].maximum / RAD_PER_DEG), (double)a->pm,
			 (double)fb->position, (double)fb->velocity, (double)fb->torque,
			 fb->motor_temperature, fb->mos_temperature,
			 fixture_mapping(&a->axis, i) ? "true" : "false");
	if (n <= 0 || n >= sizeof(buf)) {
		return reject(sh, "buffer", i + 1);
	}
	shell_print(sh, "%s", buf);
	return 0;
}

static int prepare(const struct shell *sh, const char *s)
{
	bool read_only = !strcmp(s, "state");
	struct jog_plan next;
#ifdef M6_J6_CHECK
	/* A distinct verb prevents an old jog client from starting the test. */
	if (!read_only && (phase != IDLE || strcmp(s, "cable-test"))) {
		return reject(sh, "j6_only", 0);
	}
	if (!jog_plan_init(&next, WRIST_J6, -1, 2)) {
		return reject(sh, "plan", 6);
	}
#else
	bool trim = !strcmp(s, "wrist-trim");
	bool wrist_home = trim || !strcmp(s, "wrist-home");
	bool home_leg = !strncmp(s, "homestp ", 8);
	bool glide = home_leg || !strncmp(s, "profile ", 8);
	bool advance = glide || !strncmp(s, "advance ", 8);
	if (!read_only && !wrist_home &&
	    (strlen(s) != 13 || (!advance && strncmp(s, "prepare ", 8)) || s[8] < '1' ||
	     s[8] > '6' || s[9] != ' ' || (s[10] != '+' && s[10] != '-') || s[11] != ' ' ||
	     s[12] < '0' || s[12] > (glide ? '6' : '3') || (advance && s[10] != '+'))) {
		return reject(sh, "syntax", 0);
	}
	if (wrist_home ? !jog_wrist_home_init(&next, trim ? 2 : 3)
	    : home_leg ? !jog_home_leg_init(&next, s[8] - '1', s[12] - '0')
	    : glide   ? !jog_glide_init(&next, s[8] - '1', s[12] - '0')
	    : advance ? !jog_advance_init(&next, s[8] - '1', s[12] - '0')
		      : !jog_plan_init(&next, read_only ? 0 : s[8] - '1',
				       read_only || s[10] == '+' ? 1 : -1,
				       read_only ? 0 : s[12] - '0')) {
		return reject(sh, "plan", 0);
	}
#endif
	struct jog_plan previous = plan;
	plan = next;
	unsigned axis = 0;
	const char *why = scan(true, &axis, read_only);
	/* Some parked starts overlap previous endpoints. Do not chain sweeps. */
	if (!why && !read_only && phase == DONE && jog_j5_sweep(&previous) &&
	    jog_j5_sweep(&plan) &&
	    fabsf((plan.q0[4] - previous.q0[4]) / RAD_PER_DEG - previous.degrees) <=
		    JOG_J5_SWEEP_TRACK_DEG) {
		why = "sweep_complete";
		axis = 5;
	}
	if (!why && !read_only) {
		k_msleep(40);
		why = scan(false, &axis, false);
		if (!why && !path_ok()) {
			why = "workcell";
		}
	}
	if (why) {
		plan = previous;
		return reject(sh, why, axis);
	}
	float q[6];
	for (unsigned i = 0; i < 6; ++i) {
		q[i] = plan.q0[i] / RAD_PER_DEG;
	}
	char buf[512];
	if (read_only) {
		plan = previous;
		snprintf(buf, sizeof(buf),
			 "{\"ok\":true,\"q_deg\":" VEC
			 ",\"drive_state\":[0,0,0,0,0,0],\"timeout_ticks\":2000}",
			 SIX(q));
	} else {
		uint32_t token = sys_rand32_get();
		if (!token) {
			plan = previous;
			return reject(sh, "entropy", 0);
		}
		lease = (struct wrist_lease){.token = token, .due_us = trial_now() + 2000000};
		phase = READY;
		cancelled = false;
		snprintf(buf, sizeof(buf),
			 "{\"ok\":true,\"phase\":\"ready\",\"token\":%u,\"axis\":%u,\"delta_deg\":%"
			 ".2f,\"duration_ms\":%u,\"advance\":%s,\"glide\":%s,\"home_leg\":%s,\"q_deg\":" VEC "}",
			 token, plan.index + 1, (double)(plan.degrees * plan.direction),
			 jog_duration(&plan), plan.advance ? "true" : "false",
			 plan.glide ? "true" : "false", plan.home_leg ? "true" : "false", SIX(q));
	}
	shell_print(sh, "%s", buf);
	return 0;
}

static int cmd_jog(const struct shell *sh, size_t argc, char **argv)
{
	if (!mcu_base_app_comm_ready()) {
		return reject(sh, "starting", 0);
	}
	const char *s =
		argc == 2 && sh->ctx->cmd_buff_len < CONFIG_SHELL_CMD_BUFF_SIZE - 1 ? argv[1] : "";
	bool stop = !strcmp(s, "estop"), pulse = !strncmp(s, "pulse ", 6), start = false;
	bool query = !strcmp(s, "info") || !strcmp(s, "result");
	k_spinlock_key_t k = k_spin_lock(&guard);
	uint64_t now = trial_now();
	if (phase == READY && now >= lease.due_us) {
		phase = IDLE;
		lease.token = 0;
	}
	bool running = phase == RUN || phase == READY;
	if (running && pulse && !cancelled && wrist_renew(&lease, s + 6, now)) {
		start = phase == READY;
		phase = RUN;
	} else if (stop || (running && !query)) {
		cancelled = true;
		lease.token = 0;
		if (phase == READY) {
			phase = IDLE;
		}
	}
	enum phase snapshot = phase;
	uint32_t seq = lease.seq;
	struct result r = result;
	bool aborted = cancelled;
	k_spin_unlock(&guard, k);
	if (start) {
		k_sem_give(&begin_jog);
	}
	if (pulse || stop || query) {
		if (snapshot == DONE || snapshot == FAULT) {
			char rejected[80] = {0};
			if (r.rejected.limit_nm > 0.f) {
				snprintf(rejected, sizeof(rejected),
					 "\"rejected_nm\":%.5f,\"effort_limit_nm\":%.5f,",
					 (double)r.rejected.estimate_nm, (double)r.rejected.limit_nm);
			}
			char buf[1024];
			int count = snprintf(buf, sizeof(buf),
				 "{\"ok\":true,%s\"firmware\":\"jog-v7\",\"phase\":\"%s\",\"reason\":"
				 "\"%s\",\"disabled\":%s,\"axis\":%u,\"failed_axis\":%u,\"cycles\":"
				 "%u,\"peak_deg\":%.5f,\"out_deg\":%.5f,\"pm_deg\":%.5f,\"back_"
				 "deg\":%.5f,\"last_deg\":%.5f,\"peak_nm\":%.5f,\"speed_rad_s\":%."
				 "5f,\"other_deg\":%.5f,\"gap_deg\":%.5f,\"pm_peak_deg\":%.5f,"
				 "\"paired_xout\":true,%s"
				 "\"entry_guard\":true,\"drive_trace\":true,\"gap_limit_deg\":%.5f,"
				 "\"entry_limit_deg\":%.5f,\"entry_track_deg\":%.5f,\"entry_peak_deg\":%.5f,"
				 "\"entry_gap_log_only\":true,\"entry_active\":%s,%s"
				 "\"sweep_track_deg\":%.5f,\"progress_ms\":%u,\"confirm_ms\":%u,\"sweep_ms\":%u,"
				 "\"window_signed\":true,\"window_limit_deg\":%.5f,"
				 "\"min_progress_deg\":%.5f,\"brake_factor\":%u,\"trace_count\":%u,"
				 "\"other_speed\":%.5f,\"speed_axis\":%u,\"max_"
				 "lag_deg\":%.5f,"
				 "\"active_ticks\":%u,\"cruise_ticks\":%u,\"glide\":%s,"
				 "\"other_gap_deg\":%.5f,\"advance\":%s,\"zone_revision\":"
				 "\"" TRIP_REVISION "\"}",
				 rejected, names[snapshot], r.reason, r.disabled ? "true" : "false",
				 plan.index + 1, r.axis, r.cycles, (double)r.peak,
				 (double)r.out_deg, (double)r.pm_deg, (double)r.back_deg,
				 (double)r.last, (double)r.peak_nm, (double)r.max_speed,
				 (double)r.other, (double)r.gap_deg, (double)r.pm_peak,
#ifdef M6_J6_CHECK
				 "\"j6_check\":true,",
#else
				 plan.home_leg ? "" : "\"wrist_home\":true,\"wrist_trim\":true,",
#endif
				 (double)JOG_GAP_DEG, (double)JOG_J5_ENTRY_LIMIT_DEG,
				 (double)((plan.home_leg || jog_j5_entry(&plan)) ? jog_track_limit(&plan) : JOG_J5_TRACK_DEG),
				 (double)r.entry_peak, (plan.home_leg || jog_j5_entry(&plan)) ? "true" : "false",
				 plan.home_leg ? "\"home_leg\":true," : "",
				 (double)JOG_J5_SWEEP_TRACK_DEG, JOG_TICK_MS * JOG_J5_WINDOW_TICKS,
				 JOG_TICK_MS * JOG_J5_CONFIRM_TICKS, JOG_J5_SWEEP_MS,
				 (double)JOG_J5_WINDOW_LIMIT_DEG, (double)JOG_J5_MIN_PROGRESS_DEG,
				 JOG_BRAKE_FACTOR, recorded,
				 (double)r.other_speed, r.speed_axis, (double)r.max_lag,
				 r.active_ticks, r.cruise_ticks, plan.glide ? "true" : "false",
				 (double)r.other_gap, plan.advance ? "true" : "false");
			if (count <= 0 || count > sizeof(buf) - 3) {
				return reject(sh, "result_buffer", 0);
			}
			shell_print(sh, "%s", buf);
		} else {
#ifdef M6_J6_CHECK
			float lo, hi;
			if (!m6_joint_config_limit(5, &lo, &hi)) {
				return reject(sh, "configuration", 6);
			}
			shell_print(sh,
				    "{\"ok\":true,\"firmware\":\"jog-v7\",\"paired_xout\":true,"
				    "\"drive_trace\":true,\"j6_check\":true,\"phase\":\"%s\","
				    "\"seq\":%u,\"cancelled\":%s,\"j6_limits_deg\":[%.7f,%.7f],"
				    "\"j6_margin_deg\":%.3f,\"zone_revision\":\"" TRIP_REVISION "\"}",
				    names[snapshot], seq, aborted ? "true" : "false",
				    (double)(lo / RAD_PER_DEG), (double)(hi / RAD_PER_DEG), 2.0);
#else
			shell_print(sh,
				    "{\"ok\":true,\"firmware\":\"jog-v7\",\"paired_xout\":true,\"wrist_home\":true,"
				    "\"wrist_trim\":true,\"entry_guard\":true,\"drive_trace\":true,"
				    "\"gap_limit_deg\":%.5f,\"entry_limit_deg\":%.5f,"
				    "\"entry_track_deg\":%.5f,\"entry_gap_log_only\":true,"
				    "\"sweep_track_deg\":%.5f,\"progress_ms\":%u,\"confirm_ms\":%u,\"sweep_ms\":%u,"
				    "\"window_signed\":true,\"window_limit_deg\":%.5f,"
				    "\"min_progress_deg\":%.5f,\"brake_factor\":%u,\"j5_brake_nm\":%.5f,"
				    "\"park_j4_deg\":%.5f,\"park_j5_deg\":%.5f,\"home_steps\":true,\"wrist_confirm\":true,"
				    "\"phase\":\"%s\",\"seq\":"
				    "%u,\"cancelled\":%s,\"zone_revision\":\"" TRIP_REVISION "\"}",
				    (double)JOG_GAP_DEG, (double)JOG_J5_ENTRY_LIMIT_DEG,
				    (double)JOG_J5_TRACK_DEG, (double)JOG_J5_SWEEP_TRACK_DEG,
				    JOG_TICK_MS * JOG_J5_WINDOW_TICKS, JOG_TICK_MS * JOG_J5_CONFIRM_TICKS,
				    JOG_J5_SWEEP_MS, (double)JOG_J5_WINDOW_LIMIT_DEG,
				    (double)JOG_J5_MIN_PROGRESS_DEG, JOG_BRAKE_FACTOR,
				    (double)(JOG_SMALL_APPROACH_NM * JOG_BRAKE_FACTOR),
				    (double)JOG_PARK_J4_DEG, (double)JOG_PARK_J5_DEG, names[snapshot], seq,
				    aborted ? "true" : "false");
#endif
		}
		return 0;
	}
	if (running || snapshot == STOPPING) {
		return reject(sh, "busy", 0);
	}
	if ((snapshot == DONE || snapshot == FAULT) && r.disabled && !strncmp(s, "trace ", 6)) {
		return trace_read(sh, s + 6);
	}
	if ((snapshot != FAULT || r.disabled) && !strncmp(s, "axis ", 5) && s[5] >= '1' &&
	    s[5] <= '6' && !s[6]) {
		return axis_detail(sh, s[5] - '1');
	}
#ifndef M6_J6_CHECK
	if (snapshot == FAULT && r.disabled && !strcmp(s, "ack-fault")) {
		unsigned axis = 0;
		const char *why = scan(true, &axis, false);
		if (!why) {
			k_msleep(160);
			why = scan(false, &axis, false);
		}
		if (why) {
			return reject(sh, why, axis);
		}
		phase = IDLE;
		cancelled = false;
		shell_print(sh, "{\"ok\":true,\"phase\":\"idle\",\"disabled\":true}");
		return 0;
	}
#endif
	if (snapshot == FAULT && (!r.disabled || strcmp(s, "state"))) {
		return reject(sh, "fault", 0);
	}
#ifndef M6_J6_CHECK
	if (snapshot != FAULT &&
	    (!strcmp(s, "timeout-status") || !strcmp(s, "set-timeout-100ms"))) {
		return commission_timeout(sh, !strcmp(s, "set-timeout-100ms"));
	}
#endif
	return prepare(sh, s);
}
#ifdef M6_J6_CHECK
SHELL_CMD_ARG_REGISTER(m6, NULL, "J6: info, state, axis J, cable-test, pulse token seq, estop, result, trace N",
		       cmd_jog, 1, SHELL_OPT_ARG_RAW);
#else
SHELL_CMD_ARG_REGISTER(m6, NULL,
		       "Jog: info, state, axis J, prepare J +/- level, advance J + level, profile "
		       "J + level, homestp J + level, wrist-home, wrist-trim, pulse token seq, estop, result, "
		       "ack-fault, timeout-status, set-timeout-100ms",
		       cmd_jog, 1, SHELL_OPT_ARG_RAW);
#endif
