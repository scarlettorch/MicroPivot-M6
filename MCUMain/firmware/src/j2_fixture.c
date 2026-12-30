/* SPDX-License-Identifier: Apache-2.0 */
/* Dedicated H723 build. One unloaded J2 response test per boot. No path from
 * the ordinary shell, web client, tool profile or IK to these outputs. */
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

BUILD_ASSERT(!IS_ENABLED(CONFIG_MCU_OTA) && !IS_ENABLED(CONFIG_CAN_SHELL));
#define J2     1
#define SOURCE "\"source\":\"j2_fixture\""
#define VEC    "[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f]"
#define SIX(v) (double)v[0], (double)v[1], (double)v[2], (double)v[3], (double)v[4], (double)v[5]
enum phase {
	LOCKED,
	READY,
	STARTING,
	ACTIVE,
	STOPPING,
	DONE,
	FAULT
};
static const char *const names[] = {"locked",   "ready", "starting", "active",
				    "stopping", "done",  "fault"};
static enum phase phase;
static struct fixture_permit permit;
static struct k_spinlock guard;
static bool disabled;
static const char *reason = "none";
static const char *stage = "none";
static float q0[6], pm0[6], peak, peak_nm, last_delta;
static int64_t first;
K_SEM_DEFINE(begin_test, 0, 1);

/* Only the shell performs preparation. After READY transfers to STARTING
 * CAN has exactly one owner, the worker, for the rest of this boot. */
static bool scan(bool config, bool initial, bool on)
{
	for (int n = 0; n < 6; ++n) {
		int i = (n + J2) % 6;
		struct reading *a = &axes[i];
		int reg;
		if (read_axis(a, config, &reg) || !fixture_mapping(&a->axis, i) ||
		    a->ratio != (i < 3 ? 40 : 10) ||
		    !(fabsf(a->q) < model.joints[i].maximum - 2 * FIXTURE_RAD)) {
			return false;
		}
		if (initial) {
			q0[i] = a->q;
			pm0[i] = a->pm;
		}
		if ((config && !(fabsf(pm0[i] - a->pm) < 0.12f * FIXTURE_RAD)) ||
		    !fixture_sample(&a->sample, i, on, a->q, q0[i], pm0[i])) {
			return false;
		}
	}
	return true;
}

bool j2_permitted(void)
{
	k_spinlock_key_t key = k_spin_lock(&guard);
	bool ok = (phase == ACTIVE || phase == STARTING) && permit.token &&
		  k_uptime_get() < permit.deadline;
	k_spin_unlock(&guard, key);
	return ok;
}

static bool disable_and_verify(void)
{
	/* Never poll a possibly enabled drive indefinitely. Stop sending on
	 * failure so that the drive's independent CAN timeout can expire. */
	if (j2_output(J2_DISABLE, 0, 0) || axes[J2].sample.motor.state) {
		return false;
	}
	for (int n = 0; n < 3; ++n) {
		k_msleep(3);
		int reg;
		if (read_axis(&axes[J2], false, &reg) || axes[J2].sample.motor.state) {
			return false;
		}
	}
	return true;
}

static void run_once(void)
{
	const char *why = "preflight";
	bool touched = false;
	float max_deg = 0, max_nm = 0, delta = 0;
	while (j2_permitted() && k_uptime_get() - first < 80) {
		k_msleep(2);
	}
	k_spinlock_key_t key = k_spin_lock(&guard);
	bool held = permit.seq >= 3;
	k_spin_unlock(&guard, key);
	if (!held || !j2_permitted() || !scan(true, false, false) || !j2_permitted()) {
		goto stop;
	}
	/* Anchor to fresh drive position, not the mechanical encoder. */
	float pose[6];
	for (int i = 0; i < 6; ++i) {
		pm0[i] = axes[i].pm;
		q0[i] = axes[i].q;
	}
	motion_fk(&model, q0, pose);
	if (!(pose[2] >= 50) || !j2_permitted()) {
		goto stop;
	}
	key = k_spin_lock(&guard);
	if (phase != STARTING || !permit.token || k_uptime_get() >= permit.deadline) {
		k_spin_unlock(&guard, key);
		goto stop;
	}
	phase = ACTIVE;
	k_spin_unlock(&guard, key);
	why = "enable";
	touched = true;
	int64_t start = k_uptime_get();
	cycle_end = start + 5;
	if (j2_output(J2_ENABLE, 0, 0) || !j2_permitted()) {
		goto stop;
	}
	if (!fixture_sample(&axes[J2].sample, J2, true, q0[J2], q0[J2], pm0[J2])) {
		goto stop;
	}
	for (unsigned n = 0; n < FIXTURE_DURATION_MS / 5; ++n) {
		int64_t now = k_uptime_get();
		if (!j2_permitted()) {
			why = "lease";
			goto stop;
		}
		if (now >= start + FIXTURE_DURATION_MS || now > start + n * 5 + 1) {
			why = "deadline";
			goto stop;
		}
		cycle_end = start + (n + 1) * 5;
		if (j2_output(J2_TRACK, pm0[J2], fixture_delta(now - start))) {
			why = "send";
			goto stop;
		}
		max_nm = fmaxf(max_nm, fabsf(axes[J2].sample.motor.torque));
		if (!fixture_sample(&axes[J2].sample, J2, true, axes[J2].q, q0[J2], pm0[J2]) ||
		    !scan(false, false, true)) {
			why = "feedback";
			goto stop;
		}
		delta = (axes[J2].q - q0[J2]) / FIXTURE_RAD;
		max_deg = fmaxf(max_deg, delta);
		max_nm = fmaxf(max_nm, fabsf(axes[J2].sample.motor.torque));
		int64_t next = start + (n + 1) * 5;
		if (k_uptime_get() >= next) {
			why = "overrun";
			goto stop;
		}
		k_sleep(K_TIMEOUT_ABS_MS(next));
	}
	why = fabsf(delta) > 0.10f ? "not_returned"
	      : max_deg < 0.06f    ? "response_unresolved"
				   : "complete";
stop:
	key = k_spin_lock(&guard);
	if (phase == STOPPING || !permit.token || k_uptime_get() >= permit.deadline) {
		why = "cancelled";
	}
	phase = STOPPING;
	permit.token = 0;
	k_spin_unlock(&guard, key);
	cycle_end = 0;
	bool confirmed = touched ? disable_and_verify() : scan(false, false, false);
	if (confirmed && touched) {
		delta = (axes[J2].q - q0[J2]) / FIXTURE_RAD;
		if (!strcmp(why, "complete") &&
		    (fabsf(delta) > 0.10f ||
		     !fixture_sample(&axes[J2].sample, J2, false, axes[J2].q, q0[J2], pm0[J2]))) {
			why = "postcheck";
		}
	}
	key = k_spin_lock(&guard);
	disabled = confirmed;
	stage = why;
	reason = confirmed ? why : "disable_unconfirmed";
	peak = max_deg;
	peak_nm = max_nm;
	last_delta = delta;
	phase = !strcmp(reason, "complete") ? DONE : FAULT;
	k_spin_unlock(&guard, key);
}

static void worker(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);
	k_sem_take(&begin_test, K_FOREVER);
	run_once();
}

K_THREAD_DEFINE(j2_thread, 8192, worker, NULL, NULL, NULL, K_PRIO_PREEMPT(1), 0, 0);

static int prepare(const struct shell *sh)
{
	float deg[6], tcp[6];
	if (!scan(true, true, false)) {
		goto reject;
	}
	for (int n = 0; n < 8; ++n) {
		k_msleep(10);
		if (!scan(false, false, false)) {
			goto reject;
		}
	}
	motion_fk(&model, q0, tcp);
	/* Exclude the known low, supported pose. This cannot sense obstacles. */
	if (!(tcp[2] >= 50)) {
		shell_print(sh, "{\"ok\":false," SOURCE ",\"error\":\"low_tcp\"}");
		return -EPERM;
	}
	for (int i = 0; i < 6; ++i) {
		deg[i] = q0[i] / FIXTURE_RAD;
	}
	uint32_t token = sys_rand32_get() | 1U;
	permit = (struct fixture_permit){.token = token,
					 .deadline = k_uptime_get() + FIXTURE_READY_MS};
	phase = READY;
	shell_print(sh,
		    "{\"ok\":true," SOURCE ",\"phase\":\"ready\",\"token\":%u,"
		    "\"q_deg\":" VEC ",\"tcp\":" VEC "}",
		    token, SIX(deg), SIX(tcp));
	return 0;
reject:
	shell_print(sh, "{\"ok\":false," SOURCE ",\"error\":\"preflight\"}");
	return -EPERM;
}

static bool decimal(const char **p, uint32_t *val)
{
	uint32_t v = 0;
	const char *start = *p;
	while (**p >= '0' && **p <= '9') {
		uint32_t d = *(*p)++ - '0';
		if (v > (UINT32_MAX - d) / 10) {
			return false;
		}
		v = 10 * v + d;
	}
	*val = v;
	return *p != start && v;
}

static int cmd_fixture(const struct shell *sh, size_t argc, char **argv)
{
	if (!mcu_base_app_comm_ready()) {
		return -EAGAIN;
	}
	const char *s =
		argc == 2 && sh->ctx->cmd_buff_len < CONFIG_SHELL_CMD_BUFF_SIZE - 1 ? argv[1] : "";
	bool info = !strcmp(s, "info");
	bool stop = !strcmp(s, "estop");
	bool result = !strcmp(s, "result");
	bool start = false;
	uint32_t token = 0, seq = 0;
	const char *p = s;
	bool hold = !strncmp(p, "hold ", 5);
	if (hold) {
		p += 5;
		hold = decimal(&p, &token) && *p++ == ' ' && decimal(&p, &seq) && !*p;
	}
	k_spinlock_key_t key = k_spin_lock(&guard);
	int64_t now = k_uptime_get();
	if (phase == READY && now >= permit.deadline) {
		permit.token = 0;
		phase = LOCKED;
	}
	if (phase == LOCKED && !strcmp(s, "prepare")) {
		k_spin_unlock(&guard, key);
		return prepare(sh);
	}
	bool valid = stop || info || result;
	if (hold && (phase == READY || phase == STARTING || phase == ACTIVE)) {
		valid = fixture_hold(&permit, token, seq, now);
		if (valid && phase == READY) {
			first = now;
			start = true;
			phase = STARTING;
		}
	} else if (hold && phase >= STOPPING) {
		valid = true; /* Return terminal status without reopening the session. */
	}
	if (stop || !valid) {
		permit.token = 0;
		if (phase == READY) {
			phase = LOCKED;
		} else if (phase == ACTIVE || phase == STARTING) {
			phase = STOPPING;
		}
	}
	const char *name = names[phase], *why = reason, *where = stage;
	float max_deg = peak, max_nm = peak_nm, last = last_delta;
	bool off = disabled;
	k_spin_unlock(&guard, key);
	if (start) {
		k_sem_give(&begin_test);
	}
	if (!valid) {
		shell_print(sh, "{\"ok\":false," SOURCE ",\"error\":\"rejected\"}");
		return -EPERM;
	}
	if (info) {
		shell_print(sh,
			    "{\"ok\":true," SOURCE ",\"api\":1,\"actuation\":true,"
			    "\"phase\":\"%s\",\"bus_error\":%d}",
			    name, bus_error);
	} else {
		char msg[320];
		snprintf(msg, sizeof(msg),
			 "{\"ok\":true," SOURCE ",\"phase\":\"%s\",\"seq\":%u,"
			 "\"disabled\":%s,\"reason\":\"%s\",\"peak_deg\":%.5f,"
			 "\"stage\":\"%s\",\"bus_error\":%d,\"peak_nm\":%.5f,\"last_deg\":%.5f}",
			 name, seq, off ? "true" : "false", why, (double)max_deg, where, bus_error,
			 (double)max_nm, (double)last);
		shell_print(sh, "%s", msg);
	}
	return 0;
}

SHELL_CMD_ARG_REGISTER(m6, NULL, "Unloaded J2 fixture: info prepare hold estop result", cmd_fixture,
		       1, SHELL_OPT_ARG_RAW);
