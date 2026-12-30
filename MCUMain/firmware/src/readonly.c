/* SPDX-License-Identifier: Apache-2.0 */
/* Classic CAN diagnostic image. Dedicated maintenance and commissioning builds for RID 0x09.
 * Wrist builds route through the exclusive trial handler first. All
 * diagnostic operations run synchronously on the USB shell thread. */
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include "app.h"
#include "dm.h"
#include "motion.h"
#include "tool.h"
#include "plan.h"

#include "arm_can.h"

static m6_tool tool = M6_TOOL_DEFAULT;
// Default locked. Tool-setting lease is independent of wrist control.
#if defined(M6_TIMEOUT_SETUP) || defined(M6_COMMISSION)
#include "gravity.h"
#include "lift_audit.h"
#ifdef M6_WRIST
#include "wrist.h"
#define inhibited wrist_inhibited()
#else
static const bool inhibited = true;
#endif
#endif

/* Only the USB shell thread accesses this lease. It expires by MCU uptime,
 * irrespective of host timestamps, query traffic or serial disconnection.
 * This lease has no effect on J6 output in the dedicated Wrist build. */
#define HOST_TIMEOUT_MS 750
static int64_t lease_until;

static bool locked(void)
{
	return k_uptime_get() >= lease_until;
}

#if defined(M6_TIMEOUT_SETUP) || defined(M6_COMMISSION) || defined(M6_TRIP_CHECK)
#include "timeout_check.h"
#endif

#if defined(M6_TIMEOUT_SETUP) || defined(M6_COMMISSION)
#include "timeout_setup.h"
BUILD_ASSERT(M6_TEST_TIMEOUT_TICKS == 2000);

#endif

static int report_error(const struct shell *sh, int id, int reg, int rc)
{
	shell_print(sh, "{\"ok\":false,\"error\":\"can_read\",\"id\":%d,\"reg\":%d,\"rc\":%d}", id,
		    reg, rc);
	return rc;
}

static int detail(const struct shell *sh, int i)
{
	struct reading *a = &axes[i];
	int reg;
	int rc = read_axis(a, true, &reg);
	if (rc) {
		return report_error(sh, i + 1, reg, rc);
	}
	struct dm_feedback *fb = &a->sample.motor;
	char buf[640];
	int n = snprintf(
		buf, sizeof(buf),
		"{\"ok\":true,\"source\":\"can_readonly\",\"id\":%d,\"sign\":%d,\"master\":%d,"
		"\"mode_id\":%u,"
		"\"timeout_ticks\":%u,\"ratio\":%.4g,\"pvt_max\":[%.5g,%.5g,%.5g],"
		"\"pm_rad\":%.8g,\"xout_rad\":%.8g,\"q_deg\":%.5f,\"velocity_rad_s\":%.5g,"
		"\"effort_nm\":%.5g,\"current_a\":null,\"drive_state\":%d,\"mos_c\":%d,\"motor_c\":"
		"%d}",
		a->axis.id, a->axis.sign, a->axis.master, a->axis.mode, a->axis.timeout_ticks,
		(double)a->ratio, (double)a->axis.mapping.position,
		(double)a->axis.mapping.velocity, (double)a->axis.mapping.torque, (double)a->pm,
		(double)a->xout, (double)(a->q / RAD_PER_DEG), (double)a->sample.velocity_rad_s,
		(double)a->sample.effort_nm, fb->state, fb->mos_temperature, fb->motor_temperature);
	if (n < 0 || (size_t)n >= sizeof(buf)) {
		return report_error(sh, i + 1, 0, -ENOSPC);
	}
	shell_print(sh, "%s", buf);
	return 0;
}

#define SIX(v)    (double)v[0], (double)v[1], (double)v[2], (double)v[3], (double)v[4], (double)v[5]
#define ARRAY_FMT "[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f]"
#ifdef M6_TRIP_CHECK
#include "trip_check.h"
#endif
#if defined(M6_TIMEOUT_SETUP) || defined(M6_COMMISSION)
/* No writes and no pause for real time. Re-scan all six PM/XOUT pairs and
 * settings after the calculation, including drives with TIMEOUT still zero. */
static int lift_audit(const struct shell *sh)
{
	float q[6], q_rad[6], pm[6], pmax[6], gravity[6];
	int sign[6];
	uint32_t ticks[6];
	m6_lift_report r;
	for (int i = 0; i < 6; ++i) {
		int rc = read_inhibited_timeout(i, &ticks[i]);
		if (rc) {
			shell_print(sh, "{\"ok\":false,\"error\":\"audit_read\",\"id\":%d,"
				    "\"rc\":%d}", i + 1, rc);
			return rc;
		}
		q_rad[i] = axes[i].q;
		q[i] = q_rad[i] / RAD_PER_DEG;
		pm[i] = axes[i].pm;
		sign[i] = axes[i].axis.sign;
		pmax[i] = axes[i].axis.mapping.position;
	}
	if (!m6_gravity_bare(q_rad, gravity)) {
		shell_print(sh, "{\"ok\":false,\"error\":\"gravity_model\"}");
		return -ERANGE;
	}
	const char *error = m6_lift_audit(q, pm, sign, pmax, &r);
	if (error) {
		shell_print(sh, "{\"ok\":false,\"error\":\"%s\"}", error);
		return -ERANGE;
	}
	for (int i = 0; i < 6; ++i) {
		uint32_t now;
		int rc = read_inhibited_timeout(i, &now);
		if (rc || now != ticks[i] || fabsf(axes[i].q / RAD_PER_DEG - q[i]) > 0.15f ||
		    fabsf(axes[i].pm - pm[i]) > 0.15f * RAD_PER_DEG) {
			shell_print(sh, "{\"ok\":false,\"error\":\"audit_recheck\",\"id\":%d,"
				    "\"rc\":%d}", i + 1, rc ? rc : -EAGAIN);
			return rc ? rc : -EAGAIN;
		}
	}
	char buf[960];
	int n = snprintf(buf, sizeof(buf),
			 "{\"ok\":true,\"source\":\"timeout_setup\",\"actuation\":false,"
			 "\"samples\":%u,\"period_ms\":%d,\"timeout_ticks\":[%u,%u,%u,%u,%u,%u],"
			 "\"start_deg\":" ARRAY_FMT ",\"delta_deg\":" ARRAY_FMT
			 ",\"pm_delta_deg\":" ARRAY_FMT ",\"peak_deg_s\":" ARRAY_FMT
			 ",\"min_dz_mm\":%.5f,\"max_xy_mm\":%.5f,\"end_dz_mm\":%.5f,"
			 "\"max_backstep_mm\":%.5f,\"estimated_free_arm_nm\":" ARRAY_FMT "}",
			 r.samples, M6_LIFT_PERIOD_MS, ticks[0], ticks[1], ticks[2], ticks[3],
			 ticks[4], ticks[5], SIX(q), SIX(r.delta_deg), SIX(r.pm_delta_deg),
			 SIX(r.peak_deg_s), (double)r.min_dz_mm, (double)r.max_xy_mm,
			 (double)r.end_dz_mm, (double)r.max_backstep_mm, SIX(gravity));
	if (n < 0 || (size_t)n >= sizeof(buf)) {
		shell_print(sh, "{\"ok\":false,\"error\":\"buffer\"}");
		return -ENOSPC;
	}
	shell_print(sh, "%s", buf);
	return 0;
}
#endif
#ifndef M6_TIMEOUT_SETUP
/* No setpoints. Compare six status reads with six encoder + status pairs.
 * The 120 interpolation samples evaluate a virtual path, not a real move. */
static int benchmark(const struct shell *sh, bool full)
{
	enum {
		COUNT = 120,
		PERIOD_US = 5000
	};
	float start[6], measured[6], pose[6], virtual_q[6], preview[6];
	uint32_t min_us = UINT32_MAX, max_us = 0, total_us = 0, over = 0;
	float drift = 0;
	int reg;

	if (!locked()) {
		shell_print(sh, "{\"ok\":false,\"error\":\"lock_required\"}");
		return -EPERM;
	}
	for (int i = 0; i < 6; ++i) {
		int rc = read_axis(&axes[i], true, &reg);
		if (rc) {
			return report_error(sh, i + 1, reg, rc);
		}
		const struct reading *a = &axes[i];
		if (a->sample.motor.state || a->axis.mode != DM_MIT ||
		    a->axis.timeout_ticks != 2000 || fabsf(a->sample.velocity_rad_s) > 0.05f) {
			shell_print(sh, "{\"ok\":false,\"error\":\"preflight\",\"id\":%d}", i + 1);
			return -EPERM;
		}
		start[i] = a->q;
	}
	m6_path path = {0};
	memcpy(path.q[0], start, sizeof(start));
	motion_fk(&model, start, pose);
	pose[2] += 5.0f;
	if (!motion_line(&model, &path, pose) || motion_min_time(&path) > 3.0f) {
		shell_print(sh, "{\"ok\":false,\"error\":\"preview_ik\"}");
		return -ERANGE;
	}
	path.duration = 3.0f;
	for (int n = 0; n < COUNT; ++n) {
		uint32_t begin = k_cycle_get_32();
		for (int i = 0; i < 6; ++i) {
			struct reading *a = &axes[i];
			int rc;
			if (full) {
				rc = read_axis(a, false, &reg);
			} else {
				reg = M6_DM_STATUS;
				rc = request(a, M6_DM_STATUS, NULL);
			}
			if (rc) {
				return report_error(sh, i + 1, reg, rc);
			}
			float diff = a->axis.sign * (a->sample.motor.position - a->pm);
			measured[i] = full ? a->q : start[i] + diff;
			float delta = fabsf(measured[i] - start[i]) / RAD_PER_DEG;
			if (a->sample.motor.state || !isfinite(delta) || delta > 0.20f ||
			    fabsf(a->sample.velocity_rad_s) > 0.05f) {
				shell_print(sh,
					    "{\"ok\":false,\"error\":\"feedback\",\"id\":%d,"
					    "\"cycle\":%d}",
					    i + 1, n);
				return -EIO;
			}
			drift = fmaxf(drift, delta);
		}
		motion_fk(&model, measured, pose);
		motion_sample(&path, path.duration * (n + 1) / COUNT, virtual_q);
		motion_fk(&model, virtual_q, preview);
		uint32_t us = k_cyc_to_us_ceil32(k_cycle_get_32() - begin);
		total_us += us;
		max_us = MAX(max_us, us);
		min_us = MIN(min_us, us);
		if (us >= PERIOD_US) {
			++over;
		} else {
			k_busy_wait(PERIOD_US - us);
		}
	}
	shell_print(sh,
		    "{\"ok\":true,\"source\":\"can_readonly\",\"reads_per_cycle\":%d,"
		    "\"cycles\":%d,\"budget_us\":%d,\"min_us\":%u,\"mean_us\":%u,"
		    "\"max_us\":%u,\"overruns\":%u,\"max_delta_deg\":%.5f,"
		    "\"measured_tcp\":" ARRAY_FMT ",\"virtual_tcp\":" ARRAY_FMT "}",
		    full ? 12 : 6, COUNT, PERIOD_US, min_us, total_us / COUNT, max_us, over,
		    (double)drift, SIX(pose), SIX(preview));
	return 0;
}
#endif

#ifdef M6_COMMISSION
#include "bus_audit.h"
#include "commissioning.h"
#ifdef M6_WRIST
#include "timing19.h"
#endif
#endif

static int snapshot(const struct shell *sh)
{
	float q[6], deg[6], tcp[6], speed[6], effort[6];
	int reg;
	for (int i = 0; i < 6; i++) {
		int rc = read_axis(&axes[i], false, &reg);
		if (rc) {
			return report_error(sh, i + 1, reg, rc);
		}
		q[i] = axes[i].q;
		deg[i] = q[i] / RAD_PER_DEG;
		speed[i] = axes[i].sample.velocity_rad_s;
		effort[i] = axes[i].sample.effort_nm;
	}
	motion_fk(&model, q, tcp);
	char profile[M6_TOOL_JSON_CAP];
	if (m6_tool_json(&tool, profile, sizeof(profile)) < 0) {
		return report_error(sh, 0, 0, -ENOSPC);
	}
	char buf[960];
	int n = snprintf(buf, sizeof(buf),
			 "{\"ok\":true,\"source\":\"can_readonly\",\"mode\":\"readonly\","
			 "\"q_deg\":" ARRAY_FMT ",\"tcp\":" ARRAY_FMT ",\"tool_mm\":%.4f,"
			 "\"tool\":%s,\"velocity_rad_s\":" ARRAY_FMT ",\"effort_nm\":" ARRAY_FMT ","
			 "\"current_a\":null,\"current_source\":\"none\",\"drive_state\":[%u,%u,%u,"
			 "%u,%u,%u],\"estop\":%s}",
			 SIX(deg), SIX(tcp), (double)m6_tool_length(&tool), profile, SIX(speed),
			 SIX(effort), axes[0].sample.motor.state, axes[1].sample.motor.state,
			 axes[2].sample.motor.state, axes[3].sample.motor.state,
			 axes[4].sample.motor.state, axes[5].sample.motor.state,
			 locked() ? "true" : "false");
	if (n < 0 || (size_t)n >= sizeof(buf)) {
		return report_error(sh, 0, 0, -ENOSPC);
	}
	shell_print(sh, "%s", buf);
	return 0;
}

#ifndef M6_TIMEOUT_SETUP
static int plan_or_tool(const struct shell *sh, char *line)
{
	const char *args[9];
	size_t count = 0;
	char *save;
	for (char *s = strtok_r(line, " ", &save); s; s = strtok_r(NULL, " ", &save)) {
		if (count == ARRAY_SIZE(args)) {
			shell_print(sh, "{\"ok\":false,\"error\":\"arguments\"}");
			return -EINVAL;
		}
		args[count++] = s;
	}
	bool write = count && !strcmp(args[0], "tool");
	bool info = count == 1 && !strcmp(args[0], "tool-info");
	m6_tool next = tool;
	if (write && locked()) {
		shell_print(sh, "{\"ok\":false,\"error\":\"estop\"}");
		return -EPERM;
	}
	if (write && !m6_tool_parse(&next, count, args)) {
		shell_print(sh, "{\"ok\":false,\"error\":\"tool_invalid\"}");
		return -EINVAL;
	}
	float q[6];
	for (int i = 0; !info && i < 6; ++i) {
		int reg;
		int rc = read_axis(&axes[i], false, &reg);
		if (rc) {
			return report_error(sh, i + 1, reg, rc);
		}
		if (axes[i].sample.motor.state || fabsf(axes[i].sample.velocity_rad_s) > 0.05f) {
			shell_print(sh, "{\"ok\":false,\"error\":\"not_stationary_disabled\"}");
			return -EPERM;
		}
		q[i] = axes[i].q;
	}
	if (info || write) {
		char profile[M6_TOOL_JSON_CAP];
		if (m6_tool_json(&next, profile, sizeof(profile)) < 0 || (write && locked())) {
			shell_print(sh, "{\"ok\":false,\"error\":\"unconfirmed\"}");
			return -EPERM;
		}
		if (write) {
			tool = next;
			m6_tool_model(&model, &tool);
		}
		shell_print(sh,
			    "{\"ok\":true,\"source\":\"can_readonly\",\"tool\":%s,\"tool_um\":%d}",
			    profile, (int)lroundf(1000.0f * m6_tool_length(&tool)));
		return 0;
	}
	char buf[960];
	int rc = m6_plan(&model, q, "can_readonly", count, args, buf, sizeof(buf));
	shell_print(sh, "%s", buf);
	return rc;
}
#endif

static int cmd_m6(const struct shell *sh, size_t argc, char **argv)
{
	if (!mcu_base_app_comm_ready()) {
		shell_print(sh, "{\"ok\":false,\"error\":\"starting\"}");
		return -EAGAIN;
	}
#ifdef M6_WRIST
	/* During a wrist trial the worker is the sole bus owner. Unknown commands
	 * cancel the lease. In particular a diagnostic cannot renew a drive. */
	const char *input = argc == 2 && sh->ctx->cmd_buff_len < CONFIG_SHELL_CMD_BUFF_SIZE - 1
	                    ? argv[1] : "";
	int handled = wrist_command(sh, input, locked(), &tool);
	if (handled != -ENOSYS) return handled;
	if (!strcmp(input, "bench-cycle19")) return bench_cycle19(sh);
#endif
	if (argc == 2 && sh->ctx->cmd_buff_len < CONFIG_SHELL_CMD_BUFF_SIZE - 1) {
		const char *s = argv[1];
#ifdef M6_TRIP_CHECK
		if (!strcmp(s, "trip-check")) {
			return trip_check(sh);
		}
#endif
#ifdef M6_COMMISSION
		if (!strcmp(s, "timeout-status") || !strcmp(s, "set-timeout-100ms") ||
		    !strcmp(s, "bench-six") || !strcmp(s, "lift-audit")) {
			if (!locked() || bus_error) {
				shell_print(sh, "{\"ok\":false,\"error\":\"lock_or_bus\"}");
				return -EPERM;
			}
			if (!strcmp(s, "bench-six")) {
				return bench_six(sh);
			}
			if (!strcmp(s, "lift-audit")) {
				return lift_audit(sh);
			}
			return commission_timeout(sh, !strcmp(s, "set-timeout-100ms"));
		}
#endif
#ifdef M6_TIMEOUT_SETUP
		if (!strcmp(s, "info")) {
			shell_print(sh,
				    "{\"ok\":true,\"source\":\"timeout_setup\",\"estop\":true,"
				    "\"actuation\":false,\"lift_audit\":true,"
				    "\"bus_error\":%d,\"ticks\":2000}",
				    bus_error);
			return 0;
		}
		if (!strcmp(s, "lift-audit")) {
			return lift_audit(sh);
		}
		if (!strcmp(s, "set-timeout-100ms")) {
			int failed;
			int rc = setup_timeouts(&failed);
			if (rc) {
				return report_error(sh, failed, M6_DM_TIMEOUT, rc);
			}
			shell_print(sh,
				    "{\"ok\":true,\"source\":\"timeout_setup\",\"ticks\":2000}");
			return 0;
		}
		if (strcmp(s, "state") && strncmp(s, "axis ", 5)) {
			shell_print(sh, "{\"ok\":false,\"error\":\"maintenance\"}");
			return -EPERM;
		}
#else
		if (!strncmp(s, "tool ", 5) || !strcmp(s, "tool-info") ||
		    !strncmp(s, "solutions ", 10) || !strncmp(s, "plan-line ", 10) ||
		    !strcmp(s, "lift-plan")) {
			return plan_or_tool(sh, argv[1]);
		}
		if (!strcmp(s, "bench-fast") || !strcmp(s, "bench-full")) {
			return benchmark(sh, !strcmp(s, "bench-full"));
		}
#endif
		if (!strcmp(s, "estop")) {
			lease_until = 0;
			shell_print(sh, "{\"ok\":true,\"source\":\"can_readonly\",\"estop\":true}");
			return 0;
		}
		if (!strcmp(s, "heartbeat")) {
			int64_t now = k_uptime_get();
			if (now >= lease_until) {
				shell_print(sh, "{\"ok\":false,\"error\":\"estop\"}");
				return -EPERM;
			}
			lease_until = now + HOST_TIMEOUT_MS;
			shell_print(sh,
				    "{\"ok\":true,\"source\":\"can_readonly\","
				    "\"heartbeat_ms\":%d}",
				    HOST_TIMEOUT_MS);
			return 0;
		}
		if (!strcmp(s, "reset-estop")) {
			if (!locked()) {
				shell_print(sh, "{\"ok\":false,\"error\":\"not_latched\"}");
				return -EPERM;
			}
			// Require fresh disabled status on every drive. No enable or motion.
			for (int i = 0; i < 6; i++) {
				int reg;
				int rc = read_axis(&axes[i], false, &reg);
				if (rc) {
					return report_error(sh, i + 1, reg, rc);
				}
				if (axes[i].sample.motor.state != 0) {
					shell_print(sh,
						    "{\"ok\":false,\"error\":\"not_disabled\"}");
					return -EPERM;
				}
			}
			lease_until = k_uptime_get() + HOST_TIMEOUT_MS;
			shell_print(sh,
				    "{\"ok\":true,\"source\":\"can_readonly\",\"estop\":false}");
			return 0;
		}
		if (!strcmp(s, "state")) {
			return snapshot(sh);
		}
		if (!strcmp(s, "info")) {
			shell_print(sh,
				    "{\"ok\":true,\"source\":\"can_readonly\",\"bitrate\":1000000,"
#ifdef M6_WRIST
				    "\"api\":9,\"actuation\":true,\"firmware\":\"wrist-v13\","
				    "\"wrist_axis\":6,\"wrist_phase\":\"%s\",\"timeout_setup\":true,"
				    "\"bench_six\":true,\"lift_audit\":true,\"bench_cycle19\":true,"
				    "\"bench_feedback_detail\":true,\"wrist_trace\":true,"
				    "\"wrist_live\":true,\"wrist_encoding\":\"" WRIST_ENCODING "\","
#else
				    "\"api\":9,\"actuation\":false,"
#ifdef M6_TRIP_CHECK
				    "\"firmware\":\"trip-check-ro\",\"trip_check\":true,"
				    "\"zone_revision\":\"" TRIP_REVISION "\","
#endif
#ifdef M6_COMMISSION
				    "\"firmware\":\"commission-v12\",\"timeout_setup\":true,"
				    "\"bench_six\":true,\"lift_audit\":true,"
#endif
#endif
				    "\"bus_error\":%d,\"estop\":%s,\"heartbeat_ms\":%d}",
#ifdef M6_WRIST
				    wrist_phase(),
#endif
				    bus_error, locked() ? "true" : "false", HOST_TIMEOUT_MS);
			return 0;
		}
		if (!strncmp(s, "axis ", 5) && s[5] >= '1' && s[5] <= '6' && !s[6]) {
			return detail(sh, s[5] - '1');
		}
	}
	shell_print(sh, "{\"ok\":false,\"error\":\"readonly\"}");
	return -EPERM;
}
#ifdef M6_TIMEOUT_SETUP
SHELL_CMD_ARG_REGISTER(m6, NULL, "Maintenance: info, axis 1..6, state, lift-audit, set-timeout-100ms", cmd_m6,
		       1, SHELL_OPT_ARG_RAW);
#elif defined(M6_WRIST)
SHELL_CMD_ARG_REGISTER(m6, NULL, "J6 unloaded fixture and diagnostics. Local control only.",
		       cmd_m6, 1, SHELL_OPT_ARG_RAW);
#elif defined(M6_COMMISSION)
SHELL_CMD_ARG_REGISTER(m6, NULL, "Commissioning: v9 queries, timeout-status, set-timeout-100ms, "
		       "bench-six, lift-audit (no actuation)", cmd_m6, 1, SHELL_OPT_ARG_RAW);
#else
SHELL_CMD_ARG_REGISTER(m6, NULL,
		       "Read only: info axis state estop reset-estop heartbeat tool tool-info "
		       "solutions plan-line lift-plan bench-fast bench-full",
		       cmd_m6, 1, SHELL_OPT_ARG_RAW);
#endif
