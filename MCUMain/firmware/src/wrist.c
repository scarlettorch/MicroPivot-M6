/* SPDX-License-Identifier: Apache-2.0 */
/* Local two-stage test of an independently supported, unloaded bare wrist.
 * No USB-specified angle, axis, current or gain. One trial of each kind per
 * boot. Neither the workcell file nor the external cutoff is a board input. */
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/random/random.h>
#include <zephyr/shell/shell.h>
#include "arm_can.h"
#include "wrist.h"

BUILD_ASSERT(!IS_ENABLED(CONFIG_MCU_OTA) && !IS_ENABLED(CONFIG_CAN_SHELL));
BUILD_ASSERT(IS_ENABLED(CONFIG_TIMER_HAS_64BIT_CYCLE_COUNTER));
#define SOURCE    "\"source\":\"wrist\""
#define VECTOR    "[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f]"
#define VALUES(v) (double)v[0], (double)v[1], (double)v[2], (double)v[3], (double)v[4], (double)v[5]
enum stage {
	LOCKED,
	READY,
	STARTING,
	ACTIVE,
	STOPPING,
	HELD,
	DONE,
	FAULT
};
static const char *const names[] = {"locked",   "ready", "starting", "active",
				    "stopping", "held",  "done",     "fault"};
static enum stage stage;
static struct k_spinlock guard;
static struct wrist_lease lease, closing_lease;
static uint64_t first;
uint64_t wrist_cycle_end;
static float home[6], base_pm[6], held_q[6], held_pm[6];
static bool jog, confirmed, abort_requested;
static const char *reason = "none";
static float peak, peak_nm, last;
/* The worker owns samples. The full archive stays unavailable until off is
 * confirmed. Only a valid renewal can see a copy of the latest complete row. */
uint16_t wrist_target_code;
struct wrist_point {
	uint32_t us;
	uint16_t code;
	float mit, xout, torque;
#ifdef M6_WRIST_RESPONSE
	float pm;
#endif
};
BUILD_ASSERT(WRIST_JOG_MS >= WRIST_HOLD_MS && WRIST_JOG_MS % 5 == 0);
static struct wrist_point samples[WRIST_JOG_MS / 5];
#ifdef M6_WRIST_RESPONSE
/* Run after the FD and stationary checks, never in the stop path. Require
 * sustained motion on both encoders and an actual return, not just a peak. */
static bool round_trip(unsigned count)
{
	enum { WINDOW = 20, MID = (WRIST_JOG_MS / 5 - WINDOW) / 2 };
	if (count != ARRAY_SIZE(samples)) {
		return false;
	}
	float x_out = 0, x_back = 0, p_out = 0, p_back = 0;
	for (unsigned i = 0; i < WINDOW; i++) {
		const struct wrist_point *middle = &samples[MID + i];
		const struct wrist_point *end = &samples[count - WINDOW + i];
		x_out += middle->xout - samples[i].xout;
		x_back += middle->xout - end->xout;
		p_out += middle->pm - samples[i].pm;
		p_back += middle->pm - end->pm;
	}
	const float minimum = WINDOW * 0.06f * WRIST_RAD;
	return x_out >= minimum && x_back >= minimum && p_out >= minimum && p_back >= minimum;
}
#endif
static unsigned published;
static float origin_pm, origin_q;
static struct {
	uint32_t us;
	int32_t xout_udeg, target_udeg, torque_unm;
} live;
K_SEM_DEFINE(begin_wrist, 0, 1);

uint64_t wrist_now(void)
{
	return k_cyc_to_us_floor64(k_cycle_get_64());
}

static bool permitted(void)
{
	return lease.token && wrist_now() < lease.due_us && (stage == STARTING || stage == ACTIVE);
}

bool wrist_allowed(void)
{
	k_spinlock_key_t key = k_spin_lock(&guard);
	bool ok = stage == ACTIVE && permitted();
	k_spin_unlock(&guard, key);
	return ok;
}

bool wrist_inhibited(void)
{
	k_spinlock_key_t key = k_spin_lock(&guard);
	bool ok =
		stage == LOCKED || stage == HELD || stage == DONE || (stage == FAULT && confirmed);
	k_spin_unlock(&guard, key);
	return ok;
}

const char *wrist_phase(void)
{
	k_spinlock_key_t key = k_spin_lock(&guard);
	const char *out = names[stage];
	k_spin_unlock(&guard, key);
	return out;
}

static bool valid_axis(int i, bool powered)
{
	struct reading *a = &axes[i];
	return a->ready && a->ratio == (i < 3 ? 40 : 10) &&
	       fabsf(a->q) < model.joints[i].maximum - 2 * WRIST_RAD &&
	       wrist_ok(&a->axis, i, &a->sample, powered, a->q, home[i], base_pm[i]);
}

/* Always read J6 last, immediately before the first direct command. */
static int scan(bool full, bool anchor)
{
	for (int i = 0; i < 6; ++i) {
		struct reading *a = &axes[i];
		int reg;
		if (read_axis(a, full, &reg)) {
			return i + 1;
		}
		if (anchor) {
			home[i] = a->q;
			base_pm[i] = a->pm;
		}
		if (!valid_axis(i, false) ||
		    (full && !(fabsf(a->pm - base_pm[i]) <= 0.10f * WRIST_RAD))) {
			return i + 1;
		}
	}
	return 0;
}

static bool recheck(bool require_held)
{
	if (scan(true, false)) {
		return false;
	}
	for (int i = 0; i < 6; i++) {
		if (axes[i].axis.timeout_ticks != 2000 ||
		    !(fabsf(axes[i].q - home[i]) <= 0.10f * WRIST_RAD)) {
			return false;
		}
		if (require_held && (!(fabsf(axes[i].q - held_q[i]) <= 0.12f * WRIST_RAD) ||
				     !(fabsf(axes[i].pm - held_pm[i]) <= 0.12f * WRIST_RAD))) {
			return false;
		}
	}
	return true;
}

/* Exclude the two known supported poses. Model Z does not sense clearance. */
static bool raised(float tcp[6])
{
	float q[6];
	for (int i = 0; i < 6; ++i) {
		q[i] = axes[i].q;
	}
	motion_fk(&model, q, tcp);
	return isfinite(tcp[2]) && tcp[2] > 20.0f;
}

static bool observe_off(void)
{
	/* Do not keep polling in the face of any uncertain or enabled drive.
	 * Include a quiet interval longer than the configured CAN timeout. */
	int reg;
	struct reading *a = &axes[WRIST_J6];
	if (read_axis(a, false, &reg) || !valid_axis(WRIST_J6, false)) {
		return false;
	}
	k_msleep(150);
	for (int n = 0; n < 4; n++) {
		if (scan(n == 3, false)) {
			return false;
		}
		if (n < 3) {
			k_msleep(5);
		}
	}
	return true;
}

static int reject(const struct shell *sh, const char *why, int id)
{
	shell_print(sh, "{\"ok\":false," SOURCE ",\"error\":\"%s\",\"id\":%d}", why, id);
	return -EPERM;
}

/* An idempotent command to an already disabled J6. Never starts a trial. */
static int off_test(const struct shell *sh)
{
	int id = scan(true, true);
	if (id || !recheck(false)) {
		return reject(sh, "preflight", id);
	}
	uint64_t start = wrist_now();
	int rc = wrist_output(WRIST_OFF, 0, false, 0, start + 3000);
	uint64_t elapsed = wrist_now() - start;
	if (rc || !valid_axis(WRIST_J6, false) || !observe_off()) {
		confirmed = false;
		stage = FAULT;
		reason = "disable_unconfirmed";
		return reject(sh, reason, 6);
	}
	shell_print(sh,
		    "{\"ok\":true," SOURCE ",\"operation\":\"check_off\",\"id\":6,"
		    "\"disabled\":true,\"initial_state\":0,\"reply_state\":0,\"reply_us\":%u,"
		    "\"quiet_ms\":150,\"scans\":4,\"drive_state\":[0,0,0,0,0,0],"
		    "\"last_deg\":%.5f}",
		    (unsigned)elapsed, (double)((axes[5].q - home[5]) / WRIST_RAD));
	return 0;
}

static int prepare(const struct shell *sh, bool move, const m6_tool *tool)
{
	if (tool->id || tool->mass_g != -1) {
		return reject(sh, "bare_required", 0);
	}
	for (int i = 0; i < 6; i++) {
		if (tool->tcp[i] != 0) {
			return reject(sh, "bare_required", 0);
		}
	}
	float tcp[6], deg[6];
	int id = scan(true, true);
	if (id) {
		return reject(sh, "preflight", id);
	}
	if (!raised(tcp)) {
		return reject(sh, "low_tcp", 0);
	}
	for (int n = 0; n < 8; n++) {
		k_msleep(10);
		id = scan(false, false);
		if (id) {
			return reject(sh, "unstable", id);
		}
	}
	if (!recheck(move) || !raised(tcp)) {
		return reject(sh, "changed", 0);
	}
	/* Anchor the host's workcell check to the positions it receives. */
	for (int i = 0; i < 6; i++) {
		home[i] = axes[i].q;
		base_pm[i] = axes[i].pm;
		deg[i] = home[i] / WRIST_RAD;
	}
	motion_fk(&model, home, tcp);
	uint32_t token = sys_rand32_get();
	if (!token) {
		return reject(sh, "entropy", 0);
	}
	jog = move;
	live.us = 0;
	published = 0;
	abort_requested = false;
	confirmed = false;
	reason = "none";
	peak = peak_nm = last = 0;
	lease = (struct wrist_lease){.token = token, .due_us = wrist_now() + 8000000};
	stage = READY;
	shell_print(sh,
		    "{\"ok\":true," SOURCE ",\"phase\":\"ready\",\"trial\":\"%s\","
		    "\"token\":%u,\"q_deg\":" VECTOR ",\"tcp\":" VECTOR "}",
		    move ? "jog" : "hold", token, VALUES(deg), VALUES(tcp));
	return 0;
}

static void run_trial(void)
{
	unsigned captured = 0;
	const char *why = "preflight";
	bool touched = false;
	float max_deg = 0, max_nm = 0, delta = 0, tcp[6];
	struct reading *a = &axes[WRIST_J6];
	/* Allow time for the host button release and require continued fresh input. */
	for (;;) {
		k_spinlock_key_t key = k_spin_lock(&guard);
		bool ok = permitted();
		bool elapsed = wrist_now() >= first + 80000;
		bool held = lease.seq >= 3;
		k_spin_unlock(&guard, key);
		if (!ok || (elapsed && !held)) {
			goto stop;
		}
		if (elapsed) {
			break;
		}
		k_msleep(2);
	}
	if (!recheck(jog) || !raised(tcp)) {
		goto stop;
	}
	home[WRIST_J6] = a->q;
	base_pm[WRIST_J6] = a->pm;
	k_spinlock_key_t key = k_spin_lock(&guard);
	if (!permitted() || wrist_now() >= first + 160000) {
		k_spin_unlock(&guard, key);
		goto stop;
	}
	stage = ACTIVE;
	k_spin_unlock(&guard, key);
	why = "prime";
	touched = true;
	if (wrist_output(WRIST_PRIME, a->pm, jog, 0, wrist_now() + 1800) || !valid_axis(5, false)) {
		goto stop;
	}
	why = "enable";
	uint64_t start = wrist_now();
	if (wrist_output(WRIST_ON, a->pm, jog, 0, start + 1800) || !valid_axis(5, true)) {
		goto stop;
	}
	unsigned duration = jog ? WRIST_JOG_MS : WRIST_HOLD_MS;
	for (unsigned ms = 0; ms < duration; ms += 5) {
		uint64_t due = start + 1000U * ms, end = due + 5000;
		why = "deadline";
		if (wrist_now() >= due + 1500 || !wrist_allowed()) {
			goto stop;
		}
		wrist_cycle_end = end;
		uint32_t ticks;
		why = "timeout";
		if (request(a, M6_DM_TIMEOUT, &ticks) || ticks != 2000 ||
		    wrist_now() >= due + 2000) {
			goto stop;
		}
		why = "target";
		if (wrist_output(WRIST_TARGET, base_pm[5], jog, ms, end)) {
			goto stop;
		}
		max_nm = fmaxf(max_nm, fabsf(a->sample.motor.torque));
		/* The old XOUT sample is at most one cycle behind the MIT reply. */
		if (!valid_axis(5, true)) {
			goto stop;
		}
		/* The subsequent STATUS read replaces the immediate MIT reply. */
		struct wrist_point point = {
			.us = (uint32_t)(wrist_now() - start),
			.code = wrist_target_code,
			.mit = a->sample.motor.position,
			.torque = a->sample.motor.torque,
		};
		why = "feedback";
		for (int n = 0; n < 6; n++) {
			int i = (5 + n) % 6, reg;
			if (!wrist_allowed() || wrist_now() >= end ||
			    read_axis(&axes[i], false, &reg) || !valid_axis(i, true)) {
				goto stop;
			}
#ifdef M6_WRIST_RESPONSE
			if (i == WRIST_J6) {
				/* One additional register read under the same deadline. */
				uint32_t raw;
				if (request(a, M6_DM_PM, &raw)) {
					goto stop;
				}
				point.pm = dm_bits_float(raw);
				float dp = (point.pm - base_pm[5]) / WRIST_RAD;
				float dq = (a->q - home[5]) / WRIST_RAD;
				if (!(dp >= -0.10f && dp <= (jog ? 0.30f : 0.10f) &&
				      fabsf(dp - dq) <= 0.12f &&
				      fabsf(point.pm - a->sample.motor.position) <= 0.05f * WRIST_RAD)) {
					goto stop;
				}
			}
#endif
		}
		delta = (a->q - home[5]) / WRIST_RAD;
		point.xout = a->q;
		samples[captured++] = point;
		/* No extra CAN traffic or printing in the 5 ms worker. These are
		 * different encoders. Use the actual transmitted code relative to PM0. */
		float target = ((float)point.code * (25.0f / 65535.0f) - 12.5f - base_pm[5])
			       / WRIST_RAD;
		key = k_spin_lock(&guard);
		live.us = point.us;
		live.xout_udeg = (int32_t)(delta * 1e6f);
		live.target_udeg = (int32_t)(target * 1e6f);
		live.torque_unm = (int32_t)(point.torque * 1e6f);
		k_spin_unlock(&guard, key);
		max_deg = fmaxf(max_deg, delta);
		max_nm = fmaxf(max_nm, fabsf(a->sample.motor.torque));
		why = "drift";
		if (!jog && fabsf(delta) > 0.10f) {
			goto stop;
		}
		why = "deadline";
		if (wrist_now() >= end) {
			goto stop;
		}
		/* Absolute cycle grid. USB shell preempts this worker. */
		while (wrist_now() < end) {
			if (!wrist_allowed()) {
				goto stop;
			}
			k_busy_wait(10);
		}
		if (wrist_now() > end + 1000) {
			goto stop;
		}
	}
	why = fabsf(delta) > 0.10f     ? "not_returned"
	      : jog && max_deg < 0.06f ? "response_unresolved"
				       : "complete";
stop:
	wrist_cycle_end = 0;
	key = k_spin_lock(&guard);
	if (!permitted()) {
		why = "cancelled";
	}
	stage = STOPPING;
	closing_lease = lease;
	lease.token = 0;
	k_spin_unlock(&guard, key);
	bool off;
	if (touched) {
		off = !wrist_output(WRIST_OFF, 0, false, 0, wrist_now() + 3000) &&
		      valid_axis(WRIST_J6, false) && observe_off();
	} else {
		off = !scan(true, false);
	}
	if (off) {
		delta = (a->q - home[5]) / WRIST_RAD;
		if (fabsf(delta) > 0.10f && !strcmp(why, "complete")) {
			why = "postcheck";
		}
#ifdef M6_WRIST_RESPONSE
		if (jog && !strcmp(why, "complete") && !round_trip(captured)) {
			why = "response_unresolved";
		}
#endif
	}
	bool success = off && !strcmp(why, "complete");
	if (success && !jog) {
		for (int i = 0; i < 6; i++) {
			held_q[i] = axes[i].q;
			held_pm[i] = axes[i].pm;
		}
	}
	key = k_spin_lock(&guard);
	if (abort_requested && success) {
		success = false;
		why = "cancelled";
	}
	confirmed = off;
	origin_pm = base_pm[WRIST_J6];
	origin_q = home[WRIST_J6];
	published = off ? captured : 0;
	peak = max_deg;
	peak_nm = max_nm;
	last = delta;
	reason = off ? why : "disable_unconfirmed";
	stage = success ? (jog ? DONE : HELD) : FAULT;
	k_spin_unlock(&guard, key);
}

static void worker(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);
	for (;;) {
		k_sem_take(&begin_wrist, K_FOREVER);
		run_trial();
	}
}
/* Let the USB shell preempt the trial to cancel it. Absolute deadlines still
 * apply if shell work or transport jitter consumes the available budget. */
K_THREAD_DEFINE(wrist_thread, 8192, worker, NULL, NULL, NULL, K_PRIO_PREEMPT(2), 0, 0);

/* This diagnostic has no CAN calls. Refuse empty, signed and padded indices. */
static int trace_read(const struct shell *sh, const char *p)
{
	if (!*p || (*p == '0' && p[1])) {
		return reject(sh, "trace_index", 0);
	}
	unsigned i = 0;
	for (; *p; p++) {
		if (*p < '0' || *p > '9') {
			return reject(sh, "trace_index", 0);
		}
		i = 10U * i + (unsigned)(*p - '0');
		if (i >= ARRAY_SIZE(samples)) {
			return reject(sh, "trace_index", 0);
		}
	}
	k_spinlock_key_t key = k_spin_lock(&guard);
	if (!confirmed || (stage != HELD && stage != DONE && stage != FAULT) || i >= published) {
		k_spin_unlock(&guard, key);
		return reject(sh, "trace_unavailable", 0);
	}
	struct wrist_point point = samples[i];
	unsigned count = published;
	bool moving = jog;
	float pm = origin_pm, q = origin_q;
	k_spin_unlock(&guard, key);
	char buf[384];
	int n = snprintf(buf, sizeof(buf),
			 "{\"ok\":true,\"source\":\"wrist_trace\",\"actuation\":false,"
			 "\"trial\":\"%s\",\"count\":%u,\"index\":%u,\"t_us\":%u,"
			 "\"target_code\":%u,\"pm0_rad\":%.8f,\"xout0_rad\":%.8f,"
#ifdef M6_WRIST_RESPONSE
			 "\"pm_rad\":%.8f,"
#endif
			 "\"mit_rad\":%.8f,\"xout_rad\":%.8f,\"torque_nm\":%.6f}",
			 moving ? "jog" : "hold", count, i, (unsigned)point.us, (unsigned)point.code,
			 (double)pm, (double)q,
#ifdef M6_WRIST_RESPONSE
			 (double)point.pm,
#endif
			 (double)point.mit, (double)point.xout,
			 (double)point.torque);
	if (n <= 0 || (size_t)n >= sizeof(buf)) {
		return reject(sh, "trace_buffer", 0);
	}
	shell_print(sh, "%s", buf);
	return 0;
}

int wrist_command(const struct shell *sh, const char *s, bool locked, const m6_tool *tool)
{
	bool stop = !strcmp(s, "estop"), query = !strcmp(s, "wrist-result");
	bool renew = !strncmp(s, "wrist-hold ", 11);
	bool hold = !strcmp(s, "wrist-prepare hold"), move = !strcmp(s, "wrist-prepare jog");
	bool check = !strcmp(s, "wrist-check-off");
	bool start = false;
	uint32_t seq = 0;
	k_spinlock_key_t key = k_spin_lock(&guard);
	uint64_t now = wrist_now();
	if (stage == READY && now >= lease.due_us) {
		lease.token = 0;
		stage = jog ? HELD : LOCKED;
	}
	if ((stage == LOCKED || stage == HELD) && (check || hold || move)) {
		bool ok =
			locked && !bus_error && (check ? stage == LOCKED : move == (stage == HELD));
		k_spin_unlock(&guard, key);
		if (!ok) {
			return reject(sh, "stage_or_lock", 0);
		}
		return check ? off_test(sh) : prepare(sh, move, tool);
	}
	bool busy = stage == READY || stage == STARTING || stage == ACTIVE || stage == STOPPING;
	bool unknown = stage == FAULT && !confirmed;
	if (!busy && !strncmp(s, "wrist-trace ", 12)) {
		k_spin_unlock(&guard, key);
		return locked && !bus_error ? trace_read(sh, s + 12) : reject(sh, "trace_unavailable", 0);
	}
	if (!busy && !query && !renew && !check && !hold && !move &&
	    (!unknown || !strcmp(s, "info"))) {
		k_spin_unlock(&guard, key);
		return -ENOSYS;
	}
	bool valid = query || stop;
	if (renew && (stage == READY || stage == STARTING || stage == ACTIVE)) {
		valid = wrist_renew(&lease, s + 11, now);
		if (valid) {
			seq = lease.seq;
			if (stage == READY) {
				first = now;
				stage = STARTING;
				start = true;
			}
		}
	} else if (renew &&
		   (stage == STOPPING || stage == HELD || stage == DONE || stage == FAULT)) {
		/* Last in-flight hold can observe completion but cannot restart a trial. */
		valid = wrist_renew(&closing_lease, s + 11, now);
		if (valid) {
			seq = closing_lease.seq;
		}
		closing_lease.token = 0;
	}
	if (stop || !valid) {
		abort_requested = true;
		lease.token = 0;
		if (stage == READY) {
			stage = jog ? HELD : LOCKED;
		} else if (stage == STARTING || stage == ACTIVE) {
			stage = STOPPING;
		}
	}
	const char *phase = names[stage], *why = reason;
	float hi = peak, nm = peak_nm, d = last;
	bool off = confirmed, moving = jog;
	bool sampled = renew && valid && stage == ACTIVE && live.us;
	uint32_t us = live.us;
	int32_t xout = live.xout_udeg, target = live.target_udeg, torque = live.torque_unm;
	k_spin_unlock(&guard, key);
	if (start) {
		k_sem_give(&begin_wrist);
	}
	if (!valid) {
		return reject(sh, unknown ? "disable_unconfirmed" : "rejected", 0);
	}
	char buf[384];
	int n = snprintf(buf, sizeof(buf),
		 "{\"ok\":true," SOURCE ",\"phase\":\"%s\",\"trial\":\"%s\","
		 "\"seq\":%u,\"disabled\":%s,\"reason\":\"%s\",\"peak_deg\":%.5f,"
		 "\"peak_nm\":%.5f,\"last_deg\":%.5f",
		 phase, moving ? "jog" : "hold", seq, off ? "true" : "false", why, (double)hi,
		 (double)nm, (double)d);
	if (n <= 0 || (size_t)n >= sizeof(buf)) {
		return reject(sh, "reply_buffer", 0);
	}
	int m = sampled ? snprintf(buf + n, sizeof(buf) - n,
				   ",\"live\":{\"us\":%u,\"xout_udeg\":%d,\"target_udeg\":%d,"
				   "\"torque_unm\":%d}}",
				   (unsigned)us, (int)xout, (int)target, (int)torque)
			: snprintf(buf + n, sizeof(buf) - n, "}");
	if (m <= 0 || (size_t)m >= sizeof(buf) - n) {
		return reject(sh, "reply_buffer", 0);
	}
	shell_print(sh, "%s", buf);
	return 0;
}
