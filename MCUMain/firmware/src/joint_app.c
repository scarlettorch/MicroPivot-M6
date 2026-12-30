/* SPDX-License-Identifier: Apache-2.0 */
#include "joint_app.h"
#ifdef M6_PROTOCOL_USB
#include "control_v1.h"
#endif
#include "stop_input.h"
#include "h723_can.h"
#include "gravity.h"
#include "station.h"
#include "joint_config.h"
#include "joint_limits.h"
#if defined(M6_DESK_MOVE)
#include "desk_site.h"
#endif
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/atomic.h>

BUILD_ASSERT(!IS_ENABLED(CONFIG_MCU_OTA) && !IS_ENABLED(CONFIG_CAN_SHELL));
enum app_state { BOOT, LOCAL, MONITOR, RUNNING, DONE, FAULT };
static atomic_t state;
static kin_model_t preview_model;
static lift_control preview_plan;
/* Additional stop request only. The CAN worker owns the session. */
static atomic_t desk_inhibit;
static bool desk_stopped(void)
{
	return atomic_get(&desk_inhibit) != 0 || m6_aux_stopped();
}
static m6_joint_job selection;
static m6_session session;
/* This diagnostic latch is volatile. Never reset a session or a drive from
 * this path. The worker publishes it before handing off to the USB shell. */
static m6_monitor_error latch;
static m6_cycle_input in;
static unsigned watchdog_ok_mask;
#if defined(M6_DESK_MOVE)
static atomic_t desk_phase_pub;
static struct {
	enum m6_session_phase phase;
	enum m6_session_fault fault;
	unsigned disabled_mask;
	int bus_reason;
	int lift_fault;
	unsigned lift_axis;
	unsigned attempted_mask, confirmed_mask;
	unsigned states[6], stop_state, stop_cycles;
	unsigned seq;
} last_run;
#ifdef M6_PROTOCOL_USB
/* All writes from the two USB interfaces are serialized. Only joint_control
 * runs the CAN session. The lease is checked in that worker even if the USB
 * thread is stalled. A finished target stays under local powered hold. */
K_MUTEX_DEFINE(desk_access);
static atomic_t native_job, native_until, native_result, native_cancel;
static uint32_t native_start_deadline;
/* Published before the terminal result. The USB owner copies it to the
 * specific task's history entry before accepting another submission. */
static struct control_failure native_failure;
static bool native_expired(void)
{
	return atomic_get(&native_cancel) ||
	       (int32_t)(k_uptime_get_32() - (uint32_t)atomic_get(&native_until)) >= 0;
}

void control_renew(void)
{
	if (!atomic_get(&native_job) || !native_expired())
		atomic_set(&native_until, k_uptime_get_32() + M6_LEASE_MS);
}

static void native_finish(enum control_result result)
{
	if (atomic_get(&native_job)) {
		atomic_set(&native_result, result);
		atomic_clear(&native_job);
	}
}

enum control_result control_job(struct control_failure *failure)
{
	enum control_result result = atomic_get(&native_result);
	if (result == JOB_FAILED) *failure = native_failure;
	return result;
}

void control_stop(bool lock)
{
	atomic_set(&native_cancel, 1);
	if (lock) atomic_set(&desk_inhibit, 1);
	if (lock || atomic_get(&state) == RUNNING || m6_desk_pending()) m6_desk_cancel();
}

bool control_disable(void)
{
	return atomic_get(&state) == RUNNING && atomic_get(&desk_phase_pub) == M6_SESSION_HANDOFF &&
		!m6_desk_next_pending() && m6_desk_power() && m6_desk_start(false);
}

bool control_submit(const float goal[6], uint32_t ms, bool next)
{
	if (desk_stopped() || m6_desk_stopped() || latch.reason || m6_desk_pending() ||
	    m6_desk_next_pending() || atomic_get(&native_job)) return false;
	/* Prevent a phase transition between checking ownership and publishing
	 * the request on this single-core MCU. No blocking calls in this region. */
	k_sched_lock();
	bool ready = next ? atomic_get(&state) == RUNNING &&
		atomic_get(&desk_phase_pub) == M6_SESSION_HANDOFF && m6_desk_power() &&
		m6_desk_started() : atomic_get(&state) == MONITOR;
	bool ok = ready && (next ? m6_desk_submit_next(goal, ms) : m6_desk_submit(goal, ms));
	if (ok) {
		atomic_clear(&native_cancel);
		control_renew();
		native_start_deadline = k_uptime_get_32() + 15000U;
		native_failure = (struct control_failure){0};
		atomic_set(&native_result, JOB_QUEUED);
		atomic_set(&native_job, 1);
	}
	k_sched_unlock();
	return ok;
}
#endif

static void desk_loop(void);
static int desk_status(const struct shell *sh, enum app_state snapshot);
static int desk_telemetry(const struct shell *sh, enum app_state snapshot);
static int desk_params(const struct shell *sh);
static bool desk_float(const char *text, float *out)
{
	if (!text || !out) {
		return false;
	}
	bool negative = false;
	if (*text == '-') {
		negative = true;
		++text;
	} else if (*text == '+') {
		++text;
	}
	unsigned long whole = 0;
	const char *digits = text;
	while (*digits >= '0' && *digits <= '9') {
		whole = whole * 10 + (unsigned)(*digits - '0');
		if (whole > 100000UL) {
			return false;
		}
		++digits;
	}
	if (digits == text) {
		return false;
	}
	float value = (float)whole;
	if (*digits == '.') {
		++digits;
		float scale = .1f;
		while (*digits >= '0' && *digits <= '9') {
			value += scale * (float)(*digits - '0');
			scale *= .1f;
			++digits;
		}
	}
	if (*digits) {
		return false;
	}
	*out = negative ? -value : value;
	return true;
}
static bool desk_job_args(const char *rest, uint32_t *ms, float q[6])
{
	if (!rest || !ms || !q) {
		return false;
	}
	while (*rest == ' ') {
		++rest;
	}
	const char *digits = rest;
	unsigned long value = 0;
	while (*digits >= '0' && *digits <= '9') {
		value = value * 10 + (unsigned)(*digits - '0');
		if (value > 120000UL) {
			return false;
		}
		++digits;
	}
	if (digits == rest) {
		return false;
	}
	*ms = (uint32_t)value;
	for (int i = 0; i < 6; ++i) {
		while (*digits == ' ') {
			++digits;
		}
		const char *token = digits;
		while (*digits && *digits != ' ') {
			++digits;
		}
		size_t n = (size_t)(digits - token);
		char buf[32];
		if (!n || n >= sizeof(buf)) {
			return false;
		}
		memcpy(buf, token, n);
		buf[n] = 0;
		if (!desk_float(buf, &q[i])) {
			return false;
		}
	}
	while (*digits == ' ') {
		++digits;
	}
	return *digits == 0;
}

static bool desk_tuning_args(const char *rest, float value[4])
{
	if (!rest || !value) {
		return false;
	}
	for (int i = 0; i < 4; ++i) {
		while (*rest == ' ') {
			++rest;
		}
		const char *token = rest;
		while (*rest && *rest != ' ') {
			++rest;
		}
		size_t n = (size_t)(rest - token);
		char buf[32];
		if (!n || n >= sizeof(buf)) {
			return false;
		}
		memcpy(buf, token, n);
		buf[n] = 0;
		if (!desk_float(buf, &value[i])) {
			return false;
		}
	}
	while (*rest == ' ') {
		++rest;
	}
	return *rest == 0;
}

static bool desk_axis_gains_args(const char *rest, unsigned *axis, float value[4])
{
	if (!rest || !axis || !value) {
		return false;
	}
	while (*rest == ' ') {
		++rest;
	}
	const char *digits = rest;
	unsigned long number = 0;
	while (*digits >= '0' && *digits <= '9') {
		number = number * 10 + (unsigned)(*digits - '0');
		if (number > 6) {
			return false;
		}
		++digits;
	}
	if (digits == rest || number < 1 || *digits != ' ') {
		return false;
	}
	*axis = (unsigned)number;
	return desk_tuning_args(digits + 1, value);
}
#endif
static void boot_home_check(void);
static unsigned boot_retries;
static m6_monitor_error boot_first_error;

/* Read-only observation of motion, independent of the home path and of
 * power control. A quiet encoder window never issues a motion permit. */
enum { QUIET_MS = 3000, MAX_GAP_MS = 500 };
static struct {
	uint64_t begin, last;
	float low[6], high[6];
} quiet;

static const char *observe_stop(unsigned *elapsed_ms)
{
	uint64_t now = in.now_us;
	*elapsed_ms = 0;
	if (watchdog_ok_mask != 63) {
		quiet.last = 0;
		return "watchdog_mismatch";
	}
	if (!now || (quiet.last && (now <= quiet.last ||
	    now - quiet.last > MAX_GAP_MS * 1000U))) {
		quiet.last = 0;
		return "sample_gap";
	}
	for (unsigned i = 0; i < 6; ++i) {
		const m6_axis_input *a = &in.joint[i];
		float q = a->output_rad;
		quiet.low[i] = quiet.last ? fminf(quiet.low[i], q) : q;
		quiet.high[i] = quiet.last ? fmaxf(quiet.high[i], q) : q;
		if (!isfinite(q) || !(fabsf(a->sample.motor.velocity) <= .05f) ||
		    quiet.high[i] - quiet.low[i] >= .1f * RAD_PER_DEG) {
			quiet.last = 0;
			return "moving";
		}
	}
	if (!quiet.last) {
		quiet.begin = now;
	}
	quiet.last = now;
	uint64_t ms = (now - quiet.begin) / 1000U;
	*elapsed_ms = ms > UINT32_MAX ? UINT32_MAX : (unsigned)ms;
	return ms >= QUIET_MS ? "observed_still" : "sampling";
}

static bool disabled_scan(void)
{
	watchdog_ok_mask = 0;
	if (!m6_can_monitor(&in)) {
		quiet.last = 0;
		latch = m6_monitor_last_error();
		if (!latch.reason) {
			latch.reason = "disabled_scan";
		}
		return false;
	}
	for (unsigned i = 0; i < 6; ++i) {
		if (in.joint[i].axis.timeout_ticks == 2000) {
			watchdog_ok_mask |= 1U << i;
		}
	}
	return true;
}

/* An MCU reset while the drives are enabled makes the drives latch a
 * communication-loss error (state 0x0D) even though their feedback frames
 * keep arriving.  The explicit acknowledgement path may send the Damiao
 * clear-error frame and rescan; every other reader stays read-only. */
static bool scan_with_recovery(void)
{
	if (disabled_scan()) {
		return true;
	}
	m6_monitor_error failure = m6_monitor_last_error();
	if (!failure.reason || strcmp(failure.reason, "drive")) {
		return false;
	}
	if (!m6_can_clear_errors()) {
		return false;
	}
	return disabled_scan();
}

#ifdef M6_PROTOCOL_USB
bool control_read(struct control_sample *out)
{
	bool running = atomic_get(&state) == RUNNING;
	if (m6_desk_pending() || (!running && atomic_get(&state) != MONITOR)) return false;
	if (!running && (latch.reason || !disabled_scan())) {
		out->scan_error = latch.reason;
		out->scan_axis = latch.axis;
		return false;
	}
	out->stop_state = running ? "active" : observe_stop(&out->quiet_ms);
	out->aux = m6_aux_level();
	out->aux_latched = m6_aux_stopped();
	out->inhibited = atomic_get(&desk_inhibit) || m6_desk_stopped();
	out->fault = out->aux || out->aux_latched ? "aux_stop" :
		     out->inhibited ? "inhibited" : watchdog_ok_mask != 63 ? "watchdog" : NULL;
	out->watchdog = watchdog_ok_mask;
	k_sched_lock();
	if (running && (atomic_get(&state) != RUNNING || !m6_desk_power() ||
			session.last.confirmed_mask != 63 ||
			session.phase < M6_SESSION_HOLD || session.phase > M6_SESSION_HANDOFF ||
			m6_can_now_us() - session.last_tick_us > 2 * M6_LIFT_PERIOD_MS * 1000U)) {
		k_sched_unlock();
		return false;
	}
	out->phase = running ? (int)session.phase : -1;
	out->at = (running ? session.last_tick_us : in.now_us) / 1000;
	out->run_seq = last_run.seq;
	out->enabled = running;
	out->holding = running && session.phase == M6_SESSION_HANDOFF &&
			m6_desk_started() && !m6_desk_next_pending();
	for (unsigned i = 0; i < 6; ++i) {
		const m6_axis_input *a = &in.joint[i];
		const struct m6_dm_sample *v = running ? &session.last.replies[i] : &a->sample;
		out->q[i] = (running ? session.group.last_output_rad[i] : a->output_rad) / RAD_PER_DEG;
		out->target[i] = running ? session.group.motion.target_rad[i] / RAD_PER_DEG : 0;
		out->pm[i] = running ? v->motor.position : a->pm_rad;
		out->velocity[i] = v->velocity_rad_s;
		out->effort[i] = v->effort_nm;
		out->drive[i] = v->motor.state;
		out->mos[i] = v->motor.mos_temperature;
		out->motor[i] = v->motor.motor_temperature;
		out->id[i] = a->axis.id;
		out->master[i] = a->axis.master;
		out->sign[i] = a->axis.sign;
		out->mode[i] = running ? DM_POSITION : a->axis.mode;
		out->ratio[i] = a->ratio;
		out->timeout[i] = a->axis.timeout_ticks;
		out->pvt[i][0] = a->axis.mapping.position;
		out->pvt[i][1] = a->axis.mapping.velocity;
		out->pvt[i][2] = a->axis.mapping.torque;
		if (!isfinite(out->q[i]) || !isfinite(out->velocity[i]) ||
		    !isfinite(out->effort[i]) || !isfinite(out->pm[i]) ||
		    !isfinite(out->target[i]) || out->drive[i] != (unsigned)running) {
			k_sched_unlock();
			return false;
		}
	}
	k_sched_unlock();
	return true;
}
#endif

static bool transient_scan_error(const char *reason)
{
	return reason && (!strcmp(reason, "can_rx_timeout") || !strcmp(reason, "can_tx_timeout") ||
			  !strcmp(reason, "can_tx_error") || !strcmp(reason, "can_bus_off"));
}

/* A drive may finish booting later than the MCU. Retry only read requests
 * after a clean bus stop. Never reuse a partial sample or retry a job. */
static bool boot_scan(void)
{
	static const unsigned delays_ms[] = {250, 500, 1000, 2000};

	for (;;) {
		if (disabled_scan()) {
			latch = (m6_monitor_error){0};
			return true;
		}
		if (!boot_retries) {
			boot_first_error = latch;
		}
		if (boot_retries >= sizeof(delays_ms) / sizeof(delays_ms[0]) ||
		    !transient_scan_error(latch.reason)) {
			return false;
		}
		k_msleep(delays_ms[boot_retries++]);
		while (!m6_monitor_reopen()) {
			m6_monitor_error error = m6_monitor_last_error();
			if (error.reason) {
				latch = error;
			}
			if (!error.reason || strcmp(error.reason, "can_bus_off") ||
			    boot_retries >= sizeof(delays_ms) / sizeof(delays_ms[0])) {
				return false;
			}
			k_msleep(delays_ms[boot_retries++]);
		}
	}
}

/* No independent power or restraint signals are assigned on the base PCB. */
__weak bool m6_local_joint_job(m6_joint_job *out)
{
	ARG_UNUSED(out);
	return false;
}

static void wait_until(uint64_t due_us)
{
	/* Give the lower-priority USB shell a chance to post a cancellation
	 * during a long idle slot. Never rely on USB for an independent stop. */
	uint64_t now = m6_can_now_us();
	if (now < due_us && due_us - now > 3000U) {
#ifdef M6_PROTOCOL_USB
		k_msleep((int32_t)((due_us - now) / 1000U) - 2);
#else
		k_msleep(1);
#endif
	}
	/* The 1 kHz kernel tick is coarser than the session's jitter window.
	 * Keep interrupts enabled and let the session detect missed deadlines. */
	while (m6_can_now_us() < due_us) {
		arch_nop();
	}
}

static void joint_thread(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);
	atomic_set(&state, LOCAL);
	m6_aux_init();
	motion_model(&preview_model, 0);
	(void)m6_joint_config_init(&preview_model);
	if (!m6_local_joint_job(&selection)) {
		/* No job survives a reboot. The first complete scan is the boot pose. */
		k_msleep(750);
		if (boot_scan()) {
			boot_home_check();
		}
		atomic_set(&state, MONITOR);
#if defined(M6_DESK_MOVE)
		desk_loop();
#endif
		return;
	}
	if (desk_stopped()) {
		atomic_set(&state, FAULT);
		return;
	}
	selection.cancel_requested = desk_stopped;
	atomic_set(&state, RUNNING);
	bool ok = m6_joint_run(&session, &selection, wait_until);
	atomic_set(&state, ok ? DONE : FAULT);
}

#if defined(M6_DESK_MOVE)
/* One USB job at a time. The worker publishes the session phase so the host
 * can sequence arm and start edges without racing the alignment scan. */
static void desk_loop(void)
{
	m6_desk_setup(&preview_model);
	for (;;) {
		atomic_set(&state, MONITOR);
		while (!m6_desk_pending()) {
			k_msleep(5);
		}
		atomic_set(&desk_phase_pub, (atomic_val_t)M6_SESSION_LOCKED);
#ifdef M6_PROTOCOL_USB
		if (desk_stopped() || m6_desk_stopped() ||
		    (atomic_get(&native_job) && native_expired())) {
			m6_desk_clear();
			atomic_set(&desk_inhibit, 1);
			native_finish(JOB_CANCELLED);
			continue;
		}
#endif
		if (latch.reason || !m6_can_control_handover()) {
			if (!latch.reason) {
				latch = m6_monitor_last_error();
				if (!latch.reason) {
					latch.reason = "desk_handover";
				}
			}
			m6_desk_clear();
#ifdef M6_PROTOCOL_USB
			native_finish(JOB_FAILED);
#endif
			continue;
		}
		m6_joint_job job;
		if (!m6_desk_take(&job)) {
#ifdef M6_PROTOCOL_USB
			native_finish(JOB_FAILED);
#endif
			m6_can_monitor_handover();
			continue;
		}
		atomic_set(&state, RUNNING);
		memset(&session, 0, sizeof(session));
		m6_move request;
		bool ok = false;
		if (m6_joint_target(&request, job.move.goal, job.move.duration_ms) &&
		    m6_session_begin(&session, &job.site, &job.calibration, &job.model,
				     &request, job.deadline_us)) {
			session.hold_after_target = job.hold_after_target;
#ifdef M6_PROTOCOL_USB
			if (atomic_get(&native_job) && !native_expired() && !desk_stopped()) {
				m6_desk_arm();
				atomic_set(&native_result, JOB_RUNNING);
			}
#endif
			atomic_set(&desk_phase_pub, (atomic_val_t)session.phase);
			uint64_t due = session.last_tick_us;
			while (session.phase < M6_SESSION_STOPPED) {
				if (session.phase == M6_SESSION_OBSERVING) {
					due = session.next_observation_us;
				} else if (session.phase == M6_SESSION_INHIBITING) {
					due = m6_can_now_us() + 1000U * M6_LIFT_PERIOD_MS;
				} else {
					due += 1000U * M6_LIFT_PERIOD_MS;
				}
				wait_until(due);
#ifdef M6_PROTOCOL_USB
				if (atomic_get(&native_job)) {
					bool waiting_too_long = session.phase <= M6_SESSION_HOLD &&
						(int32_t)(k_uptime_get_32() - native_start_deadline) >= 0;
					if (native_expired() || desk_stopped() || waiting_too_long) {
						atomic_set(&desk_inhibit, 1);
						m6_desk_cancel();
					} else if (session.phase == M6_SESSION_HOLD &&
						   session.group.motion.stable >= session.group.calibration.limits.stable_cycles) {
						m6_desk_start(true);
					}
				}
#endif
				if (session.phase < M6_SESSION_INHIBITING &&
				    job.cancel_requested && job.cancel_requested()) {
					m6_session_abort(&session);
				}
				enum m6_session_phase before = session.phase;
				m6_session_tick(&session);
				bool target_done = before == M6_SESSION_MOVING &&
						   session.phase == M6_SESSION_HANDOFF;
				if (session.phase == M6_SESSION_HANDOFF &&
				    session.hold_after_target && m6_desk_next_pending()) {
					m6_move next;
					if (!m6_desk_take_next(&next) ||
					    !m6_session_retarget_posvel(&session, &next)) {
						m6_desk_reject_next();
#ifdef M6_PROTOCOL_USB
						native_finish(JOB_FAILED);
#endif
						/* Validation can finish after the 20 ms control
						 * slot. The previous target is still held, so
						 * resynchronise instead of faulting a rejected
						 * retarget on the next tick. */
						uint64_t now = m6_can_now_us();
						session.last_tick_us = now;
						session.permit_until_us = now + 5000000U;
						session.group.motion.last_us = 0;
						session.group.prepare_deadline_us = UINT64_MAX;
						due = now;
					} else {
#ifdef M6_PROTOCOL_USB
						if (atomic_get(&native_job)) atomic_set(&native_result, JOB_RUNNING);
#endif
						due = session.last_tick_us;
					}
				}
				atomic_set(&desk_phase_pub, (atomic_val_t)session.phase);
				if (target_done) {
					m6_desk_target_done();
#ifdef M6_PROTOCOL_USB
					native_finish(JOB_DONE);
#endif
				}
			}
			ok = session.phase == M6_SESSION_STOPPED &&
			     session.fault == M6_SESSION_OK &&
			     session.stop.disabled_mask == 0x3f &&
			     !session.stop_requested;
		}
		atomic_set(&state, ok ? DONE : FAULT);
#ifdef M6_PROTOCOL_USB
		if (!ok) atomic_set(&desk_inhibit, 1);
		if (atomic_get(&native_job) && session.group.limit_axis) {
			native_failure.limit_axis = session.group.limit_axis;
			native_failure.measured_deg = session.group.limit_q_rad / RAD_PER_DEG;
		}
		native_finish(atomic_get(&native_cancel) ? JOB_CANCELLED : JOB_FAILED);
		m6_desk_clear();
#endif
		atomic_set(&desk_phase_pub, (atomic_val_t)session.phase);
		last_run.phase = session.phase;
		last_run.fault = session.fault;
		last_run.disabled_mask = session.stop.disabled_mask;
		last_run.bus_reason = (int)session.last.reason;
		last_run.lift_fault = (int)session.group.motion.fault;
		last_run.lift_axis = session.group.motion.axis;
		last_run.attempted_mask = session.last.attempted_mask;
		last_run.confirmed_mask = session.last.confirmed_mask;
		last_run.stop_state = (unsigned)session.stop.state;
		last_run.stop_cycles = session.stop.stable_cycles;
		++last_run.seq;
		if (!m6_can_monitor_handover()) {
			latch = (m6_monitor_error){"desk_handback", 0, 0};
		} else {
			quiet.last = 0;
			for (unsigned attempt = 0; attempt < 10 && !disabled_scan(); ++attempt) {
				k_msleep(50);
			}
		}
		for (unsigned i = 0; i < 6; ++i) {
			last_run.states[i] = in.joint[i].sample.motor.state;
		}
		m6_desk_reset_stop();
	}
}
#endif

K_THREAD_DEFINE(joint_control, 16384, joint_thread, NULL, NULL, NULL,
		K_PRIO_PREEMPT(1), 0, SYS_FOREVER_MS);

void arm_start(void)
{
	k_thread_start(joint_control);
}

/* Off-line geometry and reference check only. No session, site callbacks,
 * power requests or CAN setpoints. Match the staged home in approach.py. */
static const float stage_deg[6] = {-92.67337f, 56.43652f, 117.f, 5.32833f, 65.51208f, -91.f};

static const char *stage_plan(const float q[6], uint32_t duration, bool wrist_first)
{
	m6_move move;
	float envelope[6];
	lift_limits limits = {.stable_cycles = 10, .settle_timeout_cycles = 200};
	for (int i = 0; i < 6; ++i) {
		limits.speed_rad_s[i] = i < 3 ? .35f : .5f;
		limits.still_rad_s[i] = m6_preview_still_rad_s(i);
		limits.settle_rad[i] = .001f;
		limits.tracking_rad[i] = .01f;
		limits.effort_nm[i] = i < 3 ? 12.f : 3.f;
		envelope[i] = 2.f * RAD_PER_DEG;
	}
	memset(&preview_plan, 0, sizeof(preview_plan));
	motion_model(&preview_model, 0);
	if (!duration || !(wrist_first ? m6_wrist_first_target(&move, stage_deg, duration)
				       : m6_joint_target(&move, stage_deg, duration))) {
		return "limits_or_duration";
	}
	if (!m6_begin_move(&preview_plan, &preview_model, q, &limits, &move, 1)) {
		return "trajectory";
	}
	if (!m6_config_path_inside(&preview_plan.path, envelope)) {
		return "joint_limit";
	}
	return m6_path_in_cell(&trip_cell, &preview_model, &preview_plan.path, envelope)
		       ? NULL : "workcell";
}

#define VECTOR "[%.7f,%.7f,%.7f,%.7f,%.7f,%.7f]"
#define VALUES(v) (double)v[0], (double)v[1], (double)v[2], (double)v[3], (double)v[4], (double)v[5]
/* Store numerical results only. Never persist a job, issue setpoints or
 * consume the boot pose as a live starting position. */
struct home_review {
	uint64_t stamp;
	uint32_t duration, ticks;
	unsigned watchdog_mask;
	const char *error;
	float start[6], middle[6], end[6], peak[6], tcp[6];
};
static struct home_review boot_review;

static void evaluate_home(struct home_review *r)
{
	float q[6], reference[6], gravity[6];
	*r = (struct home_review){.stamp = in.now_us, .watchdog_mask = watchdog_ok_mask};
	for (unsigned i = 0; i < 6; ++i) {
		q[i] = in.joint[i].output_rad;
		r->start[i] = q[i] / RAD_PER_DEG;
	}
	/* Compare both home strategies on the same conservative time budget. */
	r->duration = m6_wrist_duration_ms(q, stage_deg);
	r->error = stage_plan(q, r->duration, false);
	if (r->error) {
		return;
	}
	for (unsigned k = 0; k <= preview_plan.steps; ++k) {
		motion_sample(&preview_plan.path, k * M6_LIFT_PERIOD_MS / 1000.f, reference);
		if (!m6_gravity_bare(reference, gravity)) {
			r->error = "gravity";
			return;
		}
		for (unsigned i = 0; i < 6; ++i) {
			r->peak[i] = fmaxf(r->peak[i], fabsf(gravity[i]));
			if (k == preview_plan.steps / 2) {
				r->middle[i] = reference[i] / RAD_PER_DEG;
			}
		}
		r->ticks++;
	}
	for (unsigned i = 0; i < 6; ++i) {
		r->end[i] = reference[i] / RAD_PER_DEG;
	}
	motion_fk(&preview_model, reference, r->tcp);
}

static void boot_home_check(void)
{
	evaluate_home(&boot_review);
}

static int report_error(const struct shell *sh, m6_monitor_error error)
{
	shell_print(sh, "{\"ok\":false,\"error\":\"%s\",\"axis\":%u,\"drive_state\":%u,"
		    "\"actuation\":false,\"motion_permitted\":false}",
		    error.reason ? error.reason : "disabled_scan", error.axis, error.drive_state);
	return -EIO;
}

static int scan_error(const struct shell *sh)
{
	return report_error(sh, latch);
}

/* A manual, single disabled scan after a timeout. Never replace the original
 * fault, publish the sample as live, acknowledge a stop, or restart a job. */
static int probe_drives(const struct shell *sh)
{
	if (!transient_scan_error(latch.reason)) {
		return report_error(sh, (m6_monitor_error){"no_can_timeout", 0, 0});
	}
	quiet.last = 0;
	m6_cycle_input sample;
	if (!m6_monitor_reopen() || !m6_can_monitor(&sample)) {
		return report_error(sh, m6_monitor_last_error());
	}
	shell_print(sh, "{\"ok\":true,\"actuation\":false,\"motion_permitted\":false,"
		    "\"fault\":1,\"sample_us\":%llu,\"observed_disabled_mask\":63,"
		    "\"timeout_ticks\":[%u,%u,%u,%u,%u,%u]}",
		    (unsigned long long)sample.now_us,
		    sample.joint[0].axis.timeout_ticks, sample.joint[1].axis.timeout_ticks,
		    sample.joint[2].axis.timeout_ticks, sample.joint[3].axis.timeout_ticks,
		    sample.joint[4].axis.timeout_ticks, sample.joint[5].axis.timeout_ticks);
	return 0;
}

/* No timer or background producer. Each accepted reply gives the host a
 * single-use sample stamp for the next read. Expiry cannot be renewed. The
 * shared preview_plan is invalidated before any other shell command. */
enum { DRY_GAP_MS = 150 };
static struct {
	uint64_t begin, last;
	uint32_t duration;
	float origin[6];
} dry;

static int dry_error(const struct shell *sh, const char *why)
{
	dry.last = 0;
	shell_print(sh, "{\"ok\":false,\"actuation\":false,\"motion_permitted\":false,"
		    "\"error\":\"%s\"}", why);
	return -EINVAL;
}

/* Read-only hardware timing audit. The trajectory and gravity estimates are
 * outputs to the logger only. Keep the real disabled samples separate.
 * One short window per request, no queued work between shell messages. */
enum { AUDIT_PERIOD_US = 1000 * M6_LIFT_PERIOD_MS, AUDIT_BATCH = 20 };
static struct {
	uint64_t token;
	unsigned edge, tick;
	float origin[6];
} audit;

static int audit_home(const struct shell *sh, const char *cmd)
{
	bool first = !strcmp(cmd, "home-audit");
	uint64_t last = audit.token;
	audit.token = 0;
	quiet.last = 0;
	if (latch.reason) {
		return scan_error(sh);
	}
	if (first) {
		audit.edge = m6_aux_events();
		audit.tick = 0;
		if (m6_aux_level() != 0 || atomic_get(&desk_inhibit)) {
			return dry_error(sh, "audit_stop");
		}
		if (!disabled_scan()) {
			return scan_error(sh);
		}
		if (watchdog_ok_mask != 63) {
			return dry_error(sh, "watchdog_mismatch");
		}
		for (unsigned j = 0; j < 6; ++j) {
			audit.origin[j] = in.joint[j].output_rad;
		}
		uint32_t duration = m6_wrist_duration_ms(audit.origin, stage_deg);
		const char *error = stage_plan(audit.origin, duration, false);
		if (error) {
			return dry_error(sh, error);
		}
	} else {
		char key[48];
		snprintf(key, sizeof(key), "audit-next %llu", (unsigned long long)last);
		uint64_t now = m6_can_now_us();
		if (!last || strcmp(key, cmd) || now <= last || now - last >= 150000U) {
			return dry_error(sh, "audit_sequence");
		}
	}
	unsigned start = audit.tick, worst = 0, overruns = 0;
	float ref[6], gravity[6], measured[6], peak[6] = {0}, drift = 0;
	uint64_t due = m6_can_now_us();
	while (audit.tick <= preview_plan.steps && audit.tick - start < AUDIT_BATCH) {
		wait_until(due);
		uint64_t begin = m6_can_now_us();
		if (m6_aux_level() != 0 || audit.edge != m6_aux_events() || atomic_get(&desk_inhibit)) {
			return dry_error(sh, "audit_stop");
		}
		if (!m6_monitor_timing_cycle(&in, audit.tick)) {
			watchdog_ok_mask = 0;
			latch = m6_monitor_last_error();
			if (!latch.reason) {
				latch.reason = "can";
			}
			return scan_error(sh);
		}
		motion_sample(&preview_plan.path, audit.tick * M6_LIFT_PERIOD_MS / 1000.f, ref);
		if (!m6_config_pose_inside(ref, 2.f * RAD_PER_DEG) ||
		    !m6_gravity_bare(ref, gravity)) {
			return dry_error(sh, "audit_reference");
		}
		for (unsigned j = 0; j < 6; ++j) {
			const m6_axis_input *a = &in.joint[j];
			if (!(fabsf(a->output_rad - audit.origin[j]) < .1f * RAD_PER_DEG) ||
			    !(fabsf(a->sample.motor.velocity) <= .05f)) {
				return dry_error(sh, "moving");
			}
			measured[j] = a->output_rad / RAD_PER_DEG;
			drift = fmaxf(drift, fabsf(a->output_rad - audit.origin[j]) / RAD_PER_DEG);
			peak[j] = fmaxf(peak[j], fabsf(gravity[j]));
		}
		if (m6_aux_level() != 0 || audit.edge != m6_aux_events()) {
			return dry_error(sh, "audit_stop");
		}
		uint64_t us = m6_can_now_us() - begin;
		if (us > worst) {
			worst = (unsigned)us;
		}
		overruns += us >= AUDIT_PERIOD_US;
		++audit.tick;
		due = begin + AUDIT_PERIOD_US;
	}
	bool done = audit.tick > preview_plan.steps;
	float origin[6];
	for (unsigned j = 0; j < 6; ++j) {
		origin[j] = audit.origin[j] / RAD_PER_DEG;
		ref[j] /= RAD_PER_DEG;
	}
	if (done && !disabled_scan()) {
		return scan_error(sh);
	}
	if (watchdog_ok_mask != 63 || m6_aux_level() != 0 || audit.edge != m6_aux_events()) {
		return dry_error(sh, "audit_changed");
	}
	audit.token = done ? 0 : m6_can_now_us();
	char buf[992];
	int n = snprintf(buf, sizeof(buf),
			 "{\"ok\":true,\"actuation\":false,\"motion_permitted\":false,"
			 "\"kind\":\"home-audit\",\"zone_revision\":\"" TRIP_REVISION "\","
			 "\"observed_disabled_mask\":63,\"watchdog_ok_mask\":63,"
			 "\"start\":%u,\"next\":%u,\"samples\":%u,\"period_us\":%u,"
			 "\"token\":%llu,\"max_us\":%u,\"overruns\":%u,\"drift_deg\":%.7f,"
			 "\"origin_deg\":" VECTOR ",\"q_deg\":" VECTOR ",\"reference_deg\":" VECTOR
			 ",\"gravity_nm\":" VECTOR ",\"peak_nm\":" VECTOR "}",
			 start, audit.tick, preview_plan.steps + 1, (unsigned)AUDIT_PERIOD_US,
			 (unsigned long long)audit.token, worst, overruns, (double)drift,
			 VALUES(origin), VALUES(measured), VALUES(ref), VALUES(gravity), VALUES(peak));
	if (n <= 0 || (size_t)n >= sizeof(buf)) {
		audit.token = 0;
		return dry_error(sh, "size");
	}
	shell_print(sh, "%s", buf);
	return 0;
}

static bool dry_fresh(uint64_t now)
{
	return dry.last && now >= dry.last && now - dry.last < DRY_GAP_MS * 1000U;
}

static int dry_frame(const struct shell *sh, const char *cmd)
{
	bool first = !strcmp(cmd, "dry-home");
	if (m6_aux_stopped()) {
		return dry_error(sh, "aux_stop");
	}
	if (desk_stopped()) {
		return dry_error(sh, "desk_inhibit");
	}
	if (first) {
		dry.last = quiet.last = 0;
	} else {
		char expected[40];
		snprintf(expected, sizeof(expected), "dry-next %llu", (unsigned long long)dry.last);
		if (!dry.last || strcmp(cmd, expected)) {
			return dry_error(sh, "dry_sequence");
		}
		if (!dry_fresh(m6_can_now_us())) {
			return dry_error(sh, "dry_timeout");
		}
	}
	if (latch.reason || !disabled_scan()) {
		dry.last = 0;
		return scan_error(sh);
	}
	if (watchdog_ok_mask != 63) {
		return dry_error(sh, "watchdog_mismatch");
	}
	float measured[6], ref[6];
	for (int i = 0; i < 6; ++i) {
		const m6_axis_input *a = &in.joint[i];
		measured[i] = a->output_rad / RAD_PER_DEG;
		if (!(fabsf(a->sample.motor.velocity) <= .05f) ||
		    (!first && !(fabsf(measured[i] - dry.origin[i]) < .1f))) {
			return dry_error(sh, "moving");
		}
	}
	if (first) {
		struct home_review r;
		evaluate_home(&r);
		if (r.error) {
			return dry_error(sh, r.error);
		}
		memcpy(dry.origin, r.start, sizeof(dry.origin));
		dry.duration = r.duration;
		/* Start the lease after the one-time trajectory calculation. */
		dry.begin = m6_can_now_us();
	}
	if (m6_aux_stopped()) {
		return dry_error(sh, "aux_stop");
	}
	uint64_t now = first ? dry.begin : in.now_us;
	if (!first && (!dry_fresh(now) || now == dry.last)) {
		return dry_error(sh, "dry_timeout");
	}
	uint32_t elapsed = (now - dry.begin) / 1000U;
	if (elapsed >= dry.duration) {
		elapsed = dry.duration;
	}
	dry.last = elapsed < dry.duration ? now : 0;
	motion_sample(&preview_plan.path, elapsed / 1000.f, ref);
	for (int i = 0; i < 6; ++i) {
		ref[i] /= RAD_PER_DEG;
	}
	char buf[640];
	int n = snprintf(buf, sizeof(buf),
			 "{\"ok\":true,\"actuation\":false,\"motion_permitted\":false,"
			 "\"zone_revision\":\"" TRIP_REVISION "\",\"observed_disabled_mask\":63,"
			 "\"watchdog_ok_mask\":63,\"sample_us\":%llu,\"stamp_us\":%llu,"
			 "\"elapsed_ms\":%u,\"duration_ms\":%u,\"q_deg\":" VECTOR
			 ",\"reference_deg\":" VECTOR "}", (unsigned long long)in.now_us,
			 (unsigned long long)now, (unsigned)elapsed, (unsigned)dry.duration,
			 VALUES(measured), VALUES(ref));
	if (n <= 0 || (size_t)n >= sizeof(buf)) {
		return dry_error(sh, "size");
	}
	shell_print(sh, "%s", buf);
	return 0;
}

static int review_home(const struct shell *sh, bool boot)
{
	struct home_review live;
	const struct home_review *r = &boot_review;
	if (latch.reason) {
		return scan_error(sh);
	}
	if (!boot) {
		quiet.last = 0;
		if (!disabled_scan()) {
			return scan_error(sh);
		}
		evaluate_home(&live);
		r = &live;
	}
	if (!r->stamp || r->error) {
		shell_print(sh, "{\"ok\":false,\"actuation\":false,\"motion_permitted\":false,"
			    "\"error\":\"%s\"}", r->error ? r->error : "no_boot_sample");
		return -EINVAL;
	}
	float j6_lo, j6_hi;
	if (!m6_joint_config_limit(5, &j6_lo, &j6_hi)) {
		return report_error(sh, (m6_monitor_error){"configuration", 6, 0});
	}
	char buf[960];
	int n = snprintf(buf, sizeof(buf),
			 "{\"ok\":true,\"actuation\":false,\"motion_permitted\":false,"
			 "\"kind\":\"MOVEJ\",\"source\":\"%s\",\"sample_us\":%llu,"
			 "\"j6_limits_deg\":[%.7f,%.7f],\"j6_margin_deg\":%.3f,"
			 "\"zone_revision\":\"" TRIP_REVISION "\",\"observed_disabled_mask\":63,"
			 "\"watchdog_ok_mask\":%u,\"duration_ms\":%u,\"motion_timeout_ms\":%u,"
			 "\"samples\":%u,\"period_ms\":%u,\"q_deg\":" VECTOR ",\"mid_deg\":" VECTOR
			 ",\"end_deg\":" VECTOR ",\"tcp\":" VECTOR ",\"peak_gravity_nm\":" VECTOR "}",
			 boot ? "boot" : "live", (unsigned long long)r->stamp,
			 (double)(j6_lo / RAD_PER_DEG), (double)(j6_hi / RAD_PER_DEG), 2.0,
			 r->watchdog_mask,
			 (unsigned)r->duration, (unsigned)m6_move_budget_ms(r->duration),
			 (unsigned)r->ticks, (unsigned)M6_LIFT_PERIOD_MS, VALUES(r->start),
			 VALUES(r->middle), VALUES(r->end), VALUES(r->tcp), VALUES(r->peak));
	if (n <= 0 || (size_t)n >= sizeof(buf)) {
		shell_print(sh, "{\"ok\":false,\"error\":\"size\"}");
		return -EINVAL;
	}
	shell_print(sh, "%s", buf);
	return 0;
}

static const char *acknowledge_checks(void)
{
	quiet.last = 0;
	unsigned events = m6_aux_events();
	if (m6_aux_level() != 0) {
		return "aux_stop";
	}
	bool pending = latch.reason != NULL;
	if (pending && !m6_monitor_reopen()) {
		m6_monitor_error failure = m6_monitor_last_error();
		if (failure.reason) {
			latch = failure;
		}
		return "scan";
	}
	/* Do not use a successful path preview as evidence that a fault
	 * disappeared. Re-read the actual drive states even outside the model. */
	if (!scan_with_recovery()) {
		return "scan";
	}
	float q[6], speed[6];
	for (unsigned i = 0; i < 6; ++i) {
		q[i] = in.joint[i].output_rad;
		speed[i] = in.joint[i].sample.motor.velocity;
	}
	k_msleep(160);
	if (!scan_with_recovery()) {
		return "scan";
	}
	for (unsigned i = 0; i < 6; ++i) {
		const m6_axis_input *a = &in.joint[i];
		if (!(fabsf(q[i] - a->output_rad) < .1f * RAD_PER_DEG &&
		      fabsf(speed[i]) <= .05f && fabsf(a->sample.motor.velocity) <= .05f)) {
			latch = (m6_monitor_error){"moving", i + 1, 0};
			return "scan";
		}
	}
#if defined(M6_DESK_POS_VEL)
	/* Only an explicit acknowledgement may repair volatile TIMEOUT.
	 * Boot, STATE, PLAN and EXECUTE remain unable to do so. */
	if (watchdog_ok_mask != 63) {
		if (m6_aux_level() != 0 || m6_aux_events() != events ||
		    atomic_get(&state) != MONITOR || m6_desk_power() ||
		    m6_desk_pending() || m6_desk_next_pending()) {
			return "aux_stop";
		}
		watchdog_ok_mask = 0;
		if (!m6_monitor_restore_watchdogs()) {
			latch = m6_monitor_last_error();
			if (!latch.reason) {
				latch.reason = "watchdog_setup";
			}
			return "scan";
		}
		if (!disabled_scan()) {
			return "scan";
		}
		for (unsigned i = 0; i < 6; ++i) {
			const m6_axis_input *a = &in.joint[i];
			if (a->axis.timeout_ticks != 2000 ||
			    !(fabsf(q[i] - a->output_rad) < .1f * RAD_PER_DEG &&
			      fabsf(a->sample.motor.velocity) <= .05f)) {
				latch = (m6_monitor_error){"watchdog_verify", i + 1, 0};
				return "scan";
			}
		}
	}
#endif
	if (!m6_aux_ack(events)) {
		return "aux_stop";
	}
	latch = (m6_monitor_error){0};
	atomic_set(&desk_inhibit, 0);
#if defined(M6_DESK_MOVE)
	m6_desk_reset_stop();
#endif
	return NULL;
}

#ifdef M6_PROTOCOL_USB
bool control_clear(void)
{
	return atomic_get(&state) == MONITOR && !m6_desk_pending() && !acknowledge_checks();
}
#endif

static int acknowledge(const struct shell *sh)
{
	bool pending = latch.reason != NULL;
	const char *err = acknowledge_checks();
	if (err) return !strcmp(err, "scan") ? scan_error(sh) : dry_error(sh, err);
	shell_print(sh, "{\"ok\":true,\"cleared\":%s,\"fault\":0,\"observed_disabled_mask\":63,"
		    "\"watchdog_ok_mask\":%u,\"actuation\":false,\"motion_permitted\":false}",
		    pending ? "true" : "false", watchdog_ok_mask);
	return 0;
}

static int timing(const struct shell *sh)
{
	quiet.last = 0;
	enum { COUNT = 120, PERIOD_US = 1000U * M6_LIFT_PERIOD_MS };
	if (latch.reason || !disabled_scan()) {
		return scan_error(sh);
	}
	/* Per-axis observations use the existing read slots. Keep peak velocity
	 * paired with the XOUT change in the same cycle, in drive coordinates
	 * for speed and model coordinates for angles. No extra CAN traffic. */
	float start[6], prev[6], drift = 0, peak_speed[6] = {0}, peak_step[6] = {0};
	float lo[6], hi[6], span[6], torque[6] = {0};
	unsigned above[6] = {0}, excursions[6] = {0}, peak_cycle[6] = {0}, hot[6] = {0};
	for (int i = 0; i < 6; ++i) {
		start[i] = prev[i] = lo[i] = hi[i] = in.joint[i].output_rad;
	}
	uint32_t min_us = UINT32_MAX, max_us = 0, total = 0, overruns = 0;
	unsigned old_excess = 0, preview_excess = 0, quiet_run = 0, longest_run = 0;
	uint64_t due = m6_can_now_us();
	for (unsigned n = 0; n < COUNT; ++n) {
		wait_until(due);
		uint64_t begin = m6_can_now_us();
		if (!m6_monitor_timing_cycle(&in, n)) {
			latch = m6_monitor_last_error();
			if (!latch.reason) {
				latch.reason = "can";
			}
			return scan_error(sh);
		}
		uint32_t us = (uint32_t)(m6_can_now_us() - begin);
		min_us = us < min_us ? us : min_us;
		max_us = us > max_us ? us : max_us;
		total += us;
		overruns += us >= PERIOD_US;
		bool old_high = false, preview_high = false;
		for (int i = 0; i < 6; ++i) {
			const struct dm_feedback *m = &in.joint[i].sample.motor;
			float q = in.joint[i].output_rad;
			float speed = fabsf(m->velocity);
			drift = fmaxf(drift, fabsf(q - start[i]));
			lo[i] = fminf(lo[i], q);
			hi[i] = fmaxf(hi[i], q);
			torque[i] = fmaxf(torque[i], fabsf(m->torque));
			unsigned temp = m->mos_temperature > m->motor_temperature ?
					m->mos_temperature : m->motor_temperature;
			hot[i] = temp > hot[i] ? temp : hot[i];
			if (speed > fabsf(peak_speed[i])) {
				peak_speed[i] = m->velocity;
				peak_cycle[i] = n + 1;
				peak_step[i] = (q - prev[i]) / RAD_PER_DEG;
			}
			prev[i] = q;
			if (!(speed <= .01f)) {
				above[i]++;
				old_high = true;
			}
			if (!(speed <= m6_preview_still_rad_s(i))) {
				excursions[i]++;
				preview_high = true;
			}
		}
		old_excess += old_high;
		preview_excess += preview_high;
		quiet_run = preview_high ? 0 : quiet_run + 1;
		longest_run = quiet_run > longest_run ? quiet_run : longest_run;
		due = begin + PERIOD_US;
	}
	if (!disabled_scan()) {
		return scan_error(sh);
	}
	for (int i = 0; i < 6; ++i) {
		span[i] = (hi[i] - lo[i]) / RAD_PER_DEG;
	}
#define COUNTS "[%u,%u,%u,%u,%u,%u]"
#define SIX(v) v[0], v[1], v[2], v[3], v[4], v[5]
	char buf[992];
	int size = snprintf(buf, sizeof(buf),
		    "{\"ok\":true,\"actuation\":false,\"motion_permitted\":false,"
		    "\"status_only_proxy\":true,\"observed_disabled_mask\":63,"
		    "\"cycles\":%u,\"reads_per_cycle\":19,\"budget_us\":%u,"
		    "\"min_us\":%u,\"mean_us\":%u,\"max_us\":%u,\"overruns\":%u,"
		    "\"max_delta_deg\":%.5f,\"watchdog_ok_mask\":%u,"
		    "\"over_0_01\":%u,\"over_preview\":%u,\"longest_preview_run\":%u,"
		    "\"axis_over_0_01\":" COUNTS ",\"axis_over_preview\":" COUNTS
		    ",\"peak_cycle\":" COUNTS ",\"max_temp_c\":" COUNTS
		    ",\"peak_raw_rad_s\":" VECTOR ",\"peak_step_deg\":" VECTOR
		    ",\"span_deg\":" VECTOR ",\"max_abs_nm\":" VECTOR "}",
		    (unsigned)COUNT, (unsigned)PERIOD_US, min_us, total / COUNT,
		    max_us, overruns, (double)(drift / RAD_PER_DEG), watchdog_ok_mask,
		    old_excess, preview_excess, longest_run, SIX(above), SIX(excursions),
		    SIX(peak_cycle), SIX(hot), VALUES(peak_speed), VALUES(peak_step),
		    VALUES(span), VALUES(torque));
#undef SIX
#undef COUNTS
	if (size <= 0 || (size_t)size >= sizeof(buf)) {
		shell_print(sh, "{\"ok\":false,\"error\":\"size\"}");
		return -EINVAL;
	}
	shell_print(sh, "%s", buf);
	return 0;
}

static int inspect(const struct shell *sh)
{
	float q[6], deg[6], pm[6], velocity[6], gravity[6];
	char buf[960], estimate[112] = "null";
	if (latch.reason || !disabled_scan()) {
		return scan_error(sh);
	}
	for (int i = 0; i < 6; ++i) {
		const m6_axis_input *a = &in.joint[i];
		q[i] = a->output_rad;
		deg[i] = q[i] / RAD_PER_DEG;
		pm[i] = a->pm_rad;
		velocity[i] = a->sample.motor.velocity;
	}
	bool valid = m6_gravity_bare(q, gravity);
	unsigned quiet_ms;
	const char *stop = observe_stop(&quiet_ms);
	uint32_t duration = m6_wrist_duration_ms(q, stage_deg);
	if (valid) {
		snprintf(estimate, sizeof(estimate), VECTOR, VALUES(gravity));
	}
	int n = snprintf(buf, sizeof(buf),
			 "{\"ok\":true,\"actuation\":false,\"motion_permitted\":false,"
			 "\"zone_revision\":\"" TRIP_REVISION "\",\"observed_disabled_mask\":63,"
			 "\"sample_us\":%llu,\"q_deg\":" VECTOR ",\"pm_rad\":" VECTOR
			 ",\"speed_rad_s\":" VECTOR ",\"gravity_model_nm\":%s,"
			 "\"stage_deg\":" VECTOR ",\"duration_ms\":%u,\"motion_timeout_ms\":%u,"
			 "\"watchdog_ok_mask\":%u,"
			 "\"stop_state\":\"%s\",\"quiet_ms\":%u,"
			 "\"timeout_ticks\":[%u,%u,%u,%u,%u,%u],"
			 "\"wrist_first_path_ok\":%s}",
			 (unsigned long long)in.now_us, VALUES(deg), VALUES(pm), VALUES(velocity),
			 estimate, VALUES(stage_deg), (unsigned)duration,
			 (unsigned)m6_move_budget_ms(duration), watchdog_ok_mask,
			 stop, quiet_ms,
			 in.joint[0].axis.timeout_ticks, in.joint[1].axis.timeout_ticks,
			 in.joint[2].axis.timeout_ticks, in.joint[3].axis.timeout_ticks,
			 in.joint[4].axis.timeout_ticks, in.joint[5].axis.timeout_ticks,
			 valid && !stage_plan(q, duration, true) ? "true" : "false");
	if (n <= 0 || (size_t)n >= sizeof(buf)) {
		shell_print(sh, "{\"ok\":false,\"error\":\"size\"}");
		return -EINVAL;
	}
	shell_print(sh, "%s", buf);
	return 0;
}

/* Report the local, powered task entry without arming it.  A USB command is
 * deliberately unable to create a job or acknowledge a stop.  The only
 * producer for m6_local_joint_job is an installation-specific local binding
 * that must provide calibrated site callbacks and a separate operator edge.
 * Keeping this report in the monitor path makes an absent binding explicit
 * while preserving the same read-only checks used before a local hand-off. */
static int home_task(const struct shell *sh)
{
	if (latch.reason) {
		return scan_error(sh);
	}
	if (!disabled_scan()) {
		return scan_error(sh);
	}
	float q[6];
	for (unsigned i = 0; i < 6; ++i) {
		q[i] = in.joint[i].output_rad;
	}
	uint32_t duration = m6_wrist_duration_ms(q, stage_deg);
	const char *plan_error = stage_plan(q, duration, true);
	int aux = m6_aux_level();
	unsigned quiet_ms = 0;
	const char *stop_state = observe_stop(&quiet_ms);
	bool quiet_ok = !strcmp(stop_state, "observed_still");
	shell_print(sh,
		"{\"ok\":true,\"actuation\":false,\"motion_permitted\":false,"
		"\"entry\":\"local-six-axis-home\",\"dispatch\":\"local-only\","
		"\"local_binding\":false,\"ready\":false,"
		"\"reason\":\"local_site_binding_missing\","
		"\"aux_contact\":\"%s\",\"aux_latched\":%s,"
		"\"desk_inhibit\":%s,\"observed_disabled_mask\":%u,"
		"\"watchdog_ok_mask\":%u,\"quiet_observation\":%s,"
		"\"duration_ms\":%u,\"plan_error\":\"%s\"}",
		aux < 0 ? "error" : aux ? "open" : "closed",
		m6_aux_stopped() ? "true" : "false",
		atomic_get(&desk_inhibit) ? "true" : "false",
		watchdog_ok_mask, watchdog_ok_mask,
		quiet_ok ? "true" : "false", (unsigned)duration,
		plan_error ? plan_error : "none");
	return 0;
}
#undef VECTOR
#undef VALUES

/* USB never constructs jobs or grants site permissions. Only publish the
 * session fields after the sole writer has published a terminal state. */
static int status_inner(const struct shell *sh, size_t argc, char **argv)
{
	static const char *const names[] = {
		"boot", "local", "monitor", "running", "complete", "fault"
	};
	enum app_state snapshot = atomic_get(&state);
	bool valid = argc == 2 && sh->ctx->cmd_buff_len < CONFIG_SHELL_CMD_BUFF_SIZE - 1;
	if (snapshot == MONITOR && valid &&
	    (!strcmp(argv[1], "home-audit") || !strncmp(argv[1], "audit-next ", 11))) {
		dry.last = 0;
		return audit_home(sh, argv[1]);
	}
	audit.token = 0;
	if (valid && !strcmp(argv[1], "desk-stop")) {
		atomic_set(&desk_inhibit, 1);
#if defined(M6_DESK_MOVE)
		m6_desk_cancel();
#endif
		dry.last = 0;
		/* Receipt only. Never report stopped motors without feedback. */
		shell_print(sh, "{\"ok\":true,\"desk_inhibit\":true,\"dry_active\":false}");
		return 0;
	}
#if defined(M6_DESK_MOVE)
	if (valid && argc == 2 && !strcmp(argv[1], "desk-status")) {
		return desk_status(sh, snapshot);
	}
	if (valid && argc == 2 && !strcmp(argv[1], "desk-telemetry")) {
		return desk_telemetry(sh, snapshot);
	}
	if (valid && argc == 2 && !strcmp(argv[1], "desk-params")) {
		if (snapshot != MONITOR) {
			return dry_error(sh, "desk_busy");
		}
		return desk_params(sh);
	}
	if (valid && !strncmp(argv[1], "desk-tune ", 10)) {
		if (snapshot != MONITOR || m6_desk_pending()) {
			return dry_error(sh, "desk_busy");
		}
		float value[4];
		if (!desk_tuning_args(argv[1] + 10, value) ||
		    !m6_desk_set_tuning(value[0], value[1], value[2], value[3])) {
			return dry_error(sh, "desk_tune");
		}
		shell_print(sh,
			"{\"ok\":true,\"desk_tune\":true,\"accel\":%.4f,"
			"\"decel\":%.4f,\"speed\":%.4f,\"still\":%.4f}",
			(double)value[0], (double)value[1], (double)value[2],
			(double)value[3]);
		return 0;
	}
	if (valid && !strncmp(argv[1], "desk-gains ", 11)) {
		if (snapshot != MONITOR || m6_desk_pending()) {
			return dry_error(sh, "desk_busy");
		}
		float value[4];
		if (!desk_tuning_args(argv[1] + 11, value) ||
		    !m6_desk_set_gains(value[0], value[1], value[2], value[3])) {
			return dry_error(sh, "desk_gains");
		}
		shell_print(sh,
			"{\"ok\":true,\"desk_gains\":true,\"deta\":%.4f,"
			"\"v_bw\":%.4f,\"kp_apr\":%.4f,\"ki_apr\":%.4f}",
			(double)value[0], (double)value[1], (double)value[2],
			(double)value[3]);
		return 0;
	}
	if (valid && !strncmp(argv[1], "desk-gains-axis ", 16)) {
		if (snapshot != MONITOR || m6_desk_pending()) {
			return dry_error(sh, "desk_busy");
		}
		unsigned axis;
		float value[4];
		if (!desk_axis_gains_args(argv[1] + 16, &axis, value) ||
		    !m6_desk_set_axis_gains(axis, value[0], value[1], value[2],
		                            value[3])) {
			return dry_error(sh, "desk_gains_axis");
		}
		shell_print(sh,
			"{\"ok\":true,\"desk_gains_axis\":true,\"axis\":%u,"
			"\"deta\":%.4f,\"v_bw\":%.4f,\"kp_apr\":%.4f,\"ki_apr\":%.4f}",
			axis, (double)value[0], (double)value[1], (double)value[2],
			(double)value[3]);
		return 0;
	}
	if (valid && argc == 2 && !strcmp(argv[1], "desk-clear")) {
		if (snapshot != MONITOR) {
			return dry_error(sh, "desk_busy");
		}
#ifdef M6_PROTOCOL_USB
		if (!control_clear()) return dry_error(sh, "fault");
#else
		atomic_set(&desk_inhibit, 0);
		m6_desk_clear();
		latch = (m6_monitor_error){0};
#endif
		quiet.last = 0;
		shell_print(sh, "{\"ok\":true,\"desk_clear\":true,\"actuation\":false}");
		return 0;
	}
	if (valid && argc == 2 && !strcmp(argv[1], "desk-clear-drives")) {
		if (snapshot != MONITOR || atomic_get(&desk_inhibit)) {
			return dry_error(sh, "desk_busy");
		}
		if (!m6_can_clear_errors()) {
			return dry_error(sh, "can_clear");
		}
		quiet.last = 0;
		if (!disabled_scan()) {
			return scan_error(sh);
		}
		if (watchdog_ok_mask == 63) {
			latch = (m6_monitor_error){0};
		}
		shell_print(sh,
			"{\"ok\":true,\"desk_clear_drives\":true,"
			"\"observed_disabled_mask\":%u,\"watchdog_ok_mask\":%u}",
			latch.reason ? 0U : 63U, watchdog_ok_mask);
		return 0;
	}
	if (valid && argc == 2 && !strcmp(argv[1], "desk-arm")) {
		if (!m6_desk_arm()) {
			return dry_error(sh, "desk_arm");
		}
		shell_print(sh, "{\"ok\":true,\"desk_arm\":true,\"actuation\":true}");
		return 0;
	}
	if (valid && argc == 2 && !strcmp(argv[1], "desk-start")) {
		if (!m6_desk_start(true)) {
			return dry_error(sh, "desk_start");
		}
		shell_print(sh, "{\"ok\":true,\"desk_start\":true,\"actuation\":true}");
		return 0;
	}
	if (valid && argc == 2 && !strcmp(argv[1], "desk-release")) {
		m6_desk_start(false);
		shell_print(sh, "{\"ok\":true,\"desk_start\":false,\"actuation\":true}");
		return 0;
	}
	if (valid && !strncmp(argv[1], "desk-job ", 9)) {
		if (snapshot != MONITOR || desk_stopped() || m6_desk_pending()) {
			return dry_error(sh, "desk_busy");
		}
		uint32_t ms;
		float q[6];
		if (!desk_job_args(argv[1] + 8, &ms, q) || !m6_desk_submit(q, ms)) {
			return dry_error(sh, "desk_job");
		}
		shell_print(sh, "{\"ok\":true,\"desk_job\":true,\"duration_ms\":%u}", ms);
		return 0;
	}
	if (valid && !strncmp(argv[1], "desk-next ", 10)) {
		if (snapshot != RUNNING || atomic_get(&desk_phase_pub) != M6_SESSION_HANDOFF ||
		    !m6_desk_started() || desk_stopped() || m6_desk_next_pending()) {
			return dry_error(sh, "desk_busy");
		}
		uint32_t ms;
		float q[6];
		if (!desk_job_args(argv[1] + 9, &ms, q) ||
		    !m6_desk_submit_next(q, ms)) {
			return dry_error(sh, "desk_next");
		}
		shell_print(sh, "{\"ok\":true,\"desk_next\":true,\"duration_ms\":%u}", ms);
		return 0;
	}
#endif
	if (snapshot == MONITOR && valid &&
	    (!strcmp(argv[1], "dry-home") || !strncmp(argv[1], "dry-next ", 9))) {
		return dry_frame(sh, argv[1]);
	}
	dry.last = 0;
	if (snapshot == MONITOR && argc == 2 &&
	    sh->ctx->cmd_buff_len < CONFIG_SHELL_CMD_BUFF_SIZE - 1) {
		if (!strcmp(argv[1], "dry-release")) {
			shell_print(sh, "{\"ok\":true,\"dry_active\":false,\"actuation\":false,"
				    "\"motion_permitted\":false}");
			return 0;
		}
		if (!strcmp(argv[1], "inspect")) {
			return inspect(sh);
		}
#ifdef M6_PROTOCOL_USB
		if (!strncmp(argv[1], "probe-axis ", 11) && argv[1][11] >= '1' &&
		    argv[1][11] <= '6' && !argv[1][12]) {
			unsigned axis = argv[1][11] - '0', drive = 0, mode = 0, ticks = 0;
			int reg = -2;
			if (!latch.reason || m6_desk_power() || m6_desk_pending() ||
			    m6_desk_next_pending()) {
				return dry_error(sh, "no_scan_fault");
			}
			quiet.last = 0;
			bool ok = m6_monitor_probe_axis(axis, &drive, &mode, &ticks, &reg);
			const char *reason = ok ? "none" : m6_monitor_last_error().reason;
			shell_print(sh, "{\"ok\":%s,\"axis\":%u,\"drive_state\":%u,"
				    "\"mode_id\":%u,\"timeout_ticks\":%u,\"error\":\"%s\","
				    "\"failed_reg\":%d,\"actuation\":false,\"motion_permitted\":false}",
				    ok ? "true" : "false", axis, drive, mode, ticks,
				    reason ? reason : "can", ok ? 0 : reg);
			return ok ? 0 : -EIO;
		}
#endif
		if (!strcmp(argv[1], "probe-drives")) {
			return probe_drives(sh);
		}
		if (!strcmp(argv[1], "home-boot") || !strcmp(argv[1], "home-preview")) {
			return review_home(sh, !strcmp(argv[1], "home-boot"));
		}
		if (!strcmp(argv[1], "timing")) {
			return timing(sh);
		}
		if (!strcmp(argv[1], "home-task")) {
			return home_task(sh);
		}
		if (!strcmp(argv[1], "ack-fault")) {
			return acknowledge(sh);
		}
		if (!strcmp(argv[1], "info")) {
			float j6_lo, j6_hi;
			if (!m6_joint_config_limit(5, &j6_lo, &j6_hi)) {
				return report_error(sh, (m6_monitor_error){"configuration", 6, 0});
			}
			int level = m6_aux_level();
			struct m6_aux_stats stats = m6_aux_diagnostics();
			/* PE2 is optional.  Keep the legacy fields in the shell schema so
			 * older desktop tools can parse the reply, but report the actual
			 * build instead of claiming a GPIO that is not present. */
#if defined(M6_AUX_INPUT) && M6_AUX_INPUT
			const char *aux_pin = "H1.7/PE2";
#else
			const char *aux_pin = "disabled";
#endif
			shell_print(sh, "{\"ok\":true,\"firmware\":\"joint-program\",\"axes\":6,"
				    "\"usb_motion\":"
#if defined(M6_DESK_MOVE)
				    "true"
#else
				    "false"
#endif
				    ",\"control_mode\":"
#if defined(M6_DESK_POS_VEL)
				    "\"pos_vel\""
#else
				    "\"mit\""
#endif
				    ",\"state\":\"monitor\",\"phase\":-1,"
				    "\"motion_permitted\":false,\"stop_feedback\":\"encoder\","
				    "\"boot_retries\":%u,\"boot_first_error\":\"%s\","
				    "\"boot_first_axis\":%u,\"local_job\":false,"
				    "\"desk_inhibit\":%s,\"dry_gap_ms\":%u,"
				    "\"aux_pin\":\"%s\",\"aux_contact\":\"%s\","
				    "\"aux_latched\":%s,\"aux_generation\":%u,"
				    "\"aux_irq\":%u,\"irq_high\":%u,\"irq_low\":%u,"
				    "\"irq_error\":%u,\"last_irq_us\":%llu,"
				    "\"j6_limits_deg\":[%.7f,%.7f],\"j6_margin_deg\":%.3f,"
				    "\"power_feedback\":false,\"drive_probe\":true,\"home_audit\":true,"
				    "\"stop_window_ms\":%u,\"max_gap_ms\":%u,"
				    "\"fault\":%d,\"reason\":\"%s\",\"axis\":%u,\"drive_state\":%u,"
				    "\"observed_disabled_mask\":%u,\"watchdog_ok_mask\":%u}",
				    boot_retries, boot_first_error.reason ? boot_first_error.reason : "none",
				    boot_first_error.axis, atomic_get(&desk_inhibit) ? "true" : "false",
				    (unsigned)DRY_GAP_MS, aux_pin,
				    level < 0 ? "error" : level ? "open" : "closed",
				    m6_aux_stopped() ? "true" : "false", m6_aux_events(),
				    stats.interrupts, stats.high, stats.low, stats.read_error,
				    (unsigned long long)stats.last_us,
				    (double)(j6_lo / RAD_PER_DEG), (double)(j6_hi / RAD_PER_DEG),
				    2.0, (unsigned)QUIET_MS, (unsigned)MAX_GAP_MS,
				    latch.reason ? 1 : 0, latch.reason ? latch.reason : "none",
				    latch.axis, latch.drive_state, latch.reason ? 0U : 63U, watchdog_ok_mask);
			return 0;
		}
	}
	if (argc != 2 || strcmp(argv[1], "info") ||
	    sh->ctx->cmd_buff_len >= CONFIG_SHELL_CMD_BUFF_SIZE - 1) {
		shell_print(sh, "{\"ok\":false,\"error\":\"info_only\"}");
		return -EINVAL;
	}
	bool terminal = snapshot == DONE || snapshot == FAULT;
	shell_print(sh, "{\"ok\":true,\"firmware\":\"joint-program\",\"axes\":6,"
		    "\"usb_motion\":false,\"state\":\"%s\",\"phase\":%d,"
		    "\"fault\":%d,\"axis\":%u,\"observed_disabled_mask\":%u}",
		    names[snapshot], terminal ? (int)session.phase : -1,
		    terminal ? (int)session.fault : -1,
		    terminal ? session.group.motion.axis : 0U,
		    terminal ? (unsigned)session.stop.disabled_mask : 0U);
	return 0;
}

#if defined(M6_DESK_MOVE)
#define DESK_VEC "[%.7f,%.7f,%.7f,%.7f,%.7f,%.7f]"
#define DESK_VALUES(v) (double)v[0], (double)v[1], (double)v[2], (double)v[3], (double)v[4], (double)v[5]
static int desk_telemetry(const struct shell *sh, enum app_state snapshot)
{
	float q[6], ref[6], velocity[6], effort[6], trim[6];
	unsigned reply_state[6];
	bool running = snapshot == RUNNING;
	for (unsigned i = 0; i < 6; ++i) {
		q[i] = session.group.last_output_rad[i] / RAD_PER_DEG;
		ref[i] = session.group.motion.target_rad[i] / RAD_PER_DEG;
		velocity[i] = session.last.replies[i].velocity_rad_s;
		effort[i] = session.last.replies[i].effort_nm;
		trim[i] = session.group.posvel_trim[i] / RAD_PER_DEG;
		reply_state[i] = session.last.replies[i].motor.state;
	}
	shell_print(sh,
		"{\"ok\":true,\"state\":\"%s\",\"session_phase\":%d,"
		"\"motion_phase\":%d,\"ticks\":%u,\"stable\":%u,"
		"\"run_seq\":%u,\"q_deg\":" DESK_VEC ",\"target_deg\":" DESK_VEC
		",\"velocity_rad_s\":" DESK_VEC ",\"effort_nm\":" DESK_VEC
		",\"target_speed_rad_s\":" DESK_VEC
			",\"posvel_trim_deg\":" DESK_VEC
		",\"reply_state\":[%u,%u,%u,%u,%u,%u],"
		"\"confirmed_mask\":%u}",
		running ? "running" : "monitor",
		running ? (int)session.phase : (int)atomic_get(&desk_phase_pub),
		running ? (int)session.group.motion.phase : -1,
		session.group.motion.ticks, session.group.motion.stable, last_run.seq,
		DESK_VALUES(q), DESK_VALUES(ref), DESK_VALUES(velocity),
		DESK_VALUES(effort), DESK_VALUES(session.group.posvel_speed),
			DESK_VALUES(trim),
		reply_state[0], reply_state[1], reply_state[2], reply_state[3],
		reply_state[4], reply_state[5], session.last.confirmed_mask);
	return 0;
}

static int desk_params(const struct shell *sh)
{
	m6_drive_tuning tuning[6];
	if (!m6_can_drive_tuning(tuning, m6_can_now_us() + 500000U)) {
		return dry_error(sh, "drive_params");
	}
	char buf[1400];
	int used = snprintf(buf, sizeof(buf), "{\"ok\":true,\"axes\":[");
	for (unsigned i = 0; i < 6; ++i) {
		const m6_drive_tuning *t = &tuning[i];
		int n = snprintf(buf + used, sizeof(buf) - (size_t)used,
			"%s{\"axis\":%u,\"acc\":%.4f,\"dec\":%.4f,"
			"\"i_bw\":%.4f,\"kp_asr\":%.4f,"
			"\"ki_asr\":%.4f,\"kp_apr\":%.4f,\"ki_apr\":%.4f,"
			"\"gref\":%.4f,\"deta\":%.4f,\"v_bw\":%.4f,"
			"\"iq_c1\":%.4f,\"vl_c1\":%.4f}",
			i ? "," : "", i + 1U, (double)t->acc, (double)t->dec,
			(double)t->i_bw, (double)t->kp_asr,
			(double)t->ki_asr, (double)t->kp_apr, (double)t->ki_apr,
			(double)t->gref, (double)t->deta, (double)t->v_bw,
			(double)t->iq_c1, (double)t->vl_c1);
		if (n <= 0 || (size_t)n >= sizeof(buf) - (size_t)used) {
			shell_print(sh, "{\"ok\":false,\"error\":\"size\"}");
			return -EINVAL;
		}
		used += n;
	}
	int n = snprintf(buf + used, sizeof(buf) - (size_t)used, "]}");
	if (n <= 0 || (size_t)n >= sizeof(buf) - (size_t)used) {
		shell_print(sh, "{\"ok\":false,\"error\":\"size\"}");
		return -EINVAL;
	}
	shell_print(sh, "%s", buf);
	return 0;
}

static int desk_status(const struct shell *sh, enum app_state snapshot)
{
	static const char *const names[] = {
		"boot", "local", "monitor", "running", "done", "fault"
	};
	bool terminal = snapshot == DONE || snapshot == FAULT;
	int level = m6_aux_level();
	uint8_t dbg_states[6] = {0};
	unsigned dbg_calls = 0, dbg_ok = 0;
	m6_can_stop_debug(dbg_states, &dbg_calls, &dbg_ok);
	float dbg_disc[6] = {0}, dbg_vel[6] = {0}, dbg_torque[6] = {0}, dbg_out[6] = {0};
	uint64_t dbg_age[6] = {0};
	m6_can_stop_debug_details(dbg_disc, dbg_vel, dbg_torque, dbg_out, dbg_age);
	uint32_t tx_id = 0, rx_id = 0;
	uint8_t xfer_stage = 0, tx_bytes[8] = {0}, rx_bytes[8] = {0};
	m6_can_transfer_debug(&tx_id, &rx_id, &xfer_stage, rx_bytes, tx_bytes);
	uint32_t cmd_tx_id = 0;
	uint8_t cmd_stage = 0, cmd_mode = 0;
	m6_can_command_debug(&cmd_tx_id, &cmd_stage, &cmd_mode);
	shell_print(sh,
		"{\"ok\":true,\"firmware\":\"joint-program\",\"desk_motion\":true,"
		"\"state\":\"%s\",\"phase\":%d,\"fault\":%d,\"axis\":%u,"
		"\"disabled_mask\":%u,\"pending\":%s,\"power\":%s,"
		"\"target_seq\":%u,\"target_done_seq\":%u,"
		"\"next_pending\":%s,\"next_error\":%s,"
		"\"armed\":%s,\"started\":%s,\"inhibited\":%s,"
		"\"withdrawing\":%s,"
		"\"last_phase\":%d,\"last_fault\":%d,\"last_disabled_mask\":%u,"
		"\"begin_stage\":%u,"
		"\"last_bus_reason\":%d,\"last_attempted_mask\":%u,"
		"\"last_confirmed_mask\":%u,"
		"\"align_stage\":%u,\"align_substage\":%u,"
		"\"xfer_stage\":%u,\"xfer_tx_id\":%u,\"xfer_rx_id\":%u,"
		"\"cmd_stage\":%u,\"cmd_tx_id\":%u,\"cmd_mode\":%u,"
		"\"lift_fault\":%d,\"lift_axis\":%u,"
		"\"group_debug\":%u,"
		"\"fresh_debug\":%u,"
		"\"replan_debug\":%u,"
		"\"last_states\":[%u,%u,%u,%u,%u,%u],"
		"\"stop_state\":%u,\"stop_cycles\":%u,"
		"\"stop_dbg_states\":[%u,%u,%u,%u,%u,%u],"
		"\"stop_dbg_calls\":%u,\"stop_dbg_ok\":%u,"
		"\"run_seq\":%u,"
		"\"stop_dbg_disc_deg\":[%.4f,%.4f,%.4f,%.4f,%.4f,%.4f],"
		"\"stop_dbg_vel\":[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f],"
		"\"stop_dbg_torque\":[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f],"
		"\"stop_dbg_out\":[%.4f,%.4f,%.4f,%.4f,%.4f,%.4f],"
		"\"stop_dbg_age\":[%llu,%llu,%llu,%llu,%llu,%llu],"
		"\"aux_contact\":\"%s\",\"aux_latched\":%s,"
		"\"watchdog_ok_mask\":%u,\"usb_motion\":true}",
		names[snapshot],
		terminal ? (int)session.phase : (int)atomic_get(&desk_phase_pub),
		terminal ? (int)session.fault : -1,
		terminal ? session.group.motion.axis : 0U,
		terminal ? (unsigned)session.stop.disabled_mask : 0U,
		m6_desk_pending() ? "true" : "false",
		m6_desk_power() ? "true" : "false",
		m6_desk_target_seq(),
		m6_desk_target_done_seq(),
		m6_desk_next_pending() ? "true" : "false",
		m6_desk_next_error() ? "true" : "false",
		m6_desk_armed() ? "true" : "false",
		m6_desk_started() ? "true" : "false",
		m6_desk_stopped() ? "true" : "false",
		m6_desk_withdrawing() ? "true" : "false",
		(int)last_run.phase, (int)last_run.fault, last_run.disabled_mask,
		session.begin_stage,
		last_run.bus_reason, last_run.attempted_mask, last_run.confirmed_mask,
		m6_can_align_stage(), m6_can_align_substage(),
		xfer_stage, tx_id, rx_id,
		cmd_stage, cmd_tx_id, cmd_mode,
		last_run.lift_fault, last_run.lift_axis,
		m6_group_debug_code(),
		m6_fresh_debug_code(),
		m6_replan_debug_code(),
		last_run.states[0], last_run.states[1], last_run.states[2],
		last_run.states[3], last_run.states[4], last_run.states[5],
		last_run.stop_state, last_run.stop_cycles,
		dbg_states[0], dbg_states[1], dbg_states[2],
		dbg_states[3], dbg_states[4], dbg_states[5],
		dbg_calls, dbg_ok,
		last_run.seq,
		(double)(dbg_disc[0] / RAD_PER_DEG), (double)(dbg_disc[1] / RAD_PER_DEG),
		(double)(dbg_disc[2] / RAD_PER_DEG), (double)(dbg_disc[3] / RAD_PER_DEG),
		(double)(dbg_disc[4] / RAD_PER_DEG), (double)(dbg_disc[5] / RAD_PER_DEG),
		(double)dbg_vel[0], (double)dbg_vel[1], (double)dbg_vel[2],
		(double)dbg_vel[3], (double)dbg_vel[4], (double)dbg_vel[5],
		(double)dbg_torque[0], (double)dbg_torque[1], (double)dbg_torque[2],
		(double)dbg_torque[3], (double)dbg_torque[4], (double)dbg_torque[5],
		(double)dbg_out[0], (double)dbg_out[1], (double)dbg_out[2],
		(double)dbg_out[3], (double)dbg_out[4], (double)dbg_out[5],
		(unsigned long long)dbg_age[0], (unsigned long long)dbg_age[1],
		(unsigned long long)dbg_age[2], (unsigned long long)dbg_age[3],
		(unsigned long long)dbg_age[4], (unsigned long long)dbg_age[5],
		level < 0 ? "error" : level ? "open" : "closed",
		m6_aux_stopped() ? "true" : "false",
		watchdog_ok_mask);
	return 0;
}
#endif

static int status(const struct shell *sh, size_t argc, char **argv)
{
#ifdef M6_PROTOCOL_USB
	if (argc == 2 && !strcmp(argv[1], "desk-stop")) {
		control_stop(true);
		shell_print(sh, "{\"ok\":true,\"desk_inhibit\":true}");
		return 0;
	}
	k_mutex_lock(&desk_access, K_FOREVER);
	bool readonly = argc == 2 && (!strcmp(argv[1], "desk-status") ||
		!strcmp(argv[1], "desk-telemetry") || !strcmp(argv[1], "info"));
	int result = (!readonly && (atomic_get(&native_job) || m6_desk_pending())) ?
		dry_error(sh, "desk_busy") : status_inner(sh, argc, argv);
	k_mutex_unlock(&desk_access);
	return result;
#else
	return status_inner(sh, argc, argv);
#endif
}

SHELL_CMD_ARG_REGISTER(m6, NULL, "info inspect probe-drives home-boot home-preview timing home-task ack-fault "
		       "dry-home dry-next dry-release desk-stop home-audit audit-next"
#if defined(M6_DESK_MOVE)
			" desk-job desk-next desk-arm desk-start desk-release desk-clear"
#ifdef M6_PROTOCOL_USB
			" probe-axis"
#endif
			" desk-clear-drives desk-status desk-telemetry desk-params"
			" desk-tune desk-gains desk-gains-axis"
#endif
		       ,
		       status, 1, SHELL_OPT_ARG_RAW);
