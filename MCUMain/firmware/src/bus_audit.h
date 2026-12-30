/* SPDX-License-Identifier: Apache-2.0 */
/* Included only in the commissioning USB handler. A STATUS exchange has
 * the payload lengths of an MIT transaction but measures query latency
 * only. No setpoint, enable, parameter write or simulated acknowledgement. */
#ifndef M6_BUS_AUDIT_H
#define M6_BUS_AUDIT_H

#include "arm_can.h"
#include "lift_audit.h"
#include <errno.h>
#include <math.h>

static int bus_audit_error(const struct shell *sh, const char *error, int rc, int id, int cycle)
{
	shell_print(sh,
		    "{\"ok\":false,\"source\":\"can_readonly\",\"actuation\":false,"
		    "\"error\":\"%s\",\"id\":%d,\"cycle\":%d,\"rc\":%d}",
		    error, id, cycle, rc);
	return rc;
}

struct audit_failure {
	const char *reason;
	float value, limit;
};

static bool audit_reject(struct audit_failure *failure, const char *reason, float value,
			 float limit)
{
	if (failure) {
		*failure = (struct audit_failure){reason, value, limit};
	}
	return false;
}

/* Return the first failed predicate from this exact exchange. Do not re-read
 * the bus or sample a second time to infer the cause of a transient failure. */
static bool bus_audit_check(const struct reading *a, float q0, float pm0, float *drift,
			    struct audit_failure *failure)
{
	const struct dm_feedback *m = &a->sample.motor;
	float delta = fabsf(a->q - q0) / RAD_PER_DEG;
	if (!locked()) {
		return audit_reject(failure, "lock", 0, 1);
	}
	if (bus_error) {
		return audit_reject(failure, "bus", bus_error, 0);
	}
	if (!a->ready) {
		return audit_reject(failure, "not_ready", 0, 1);
	}
	if (a->axis.timeout_ticks != 2000) {
		return audit_reject(failure, "timeout", a->axis.timeout_ticks, 2000);
	}
	if (a->axis.mode != DM_MIT) {
		return audit_reject(failure, "mode", a->axis.mode, DM_MIT);
	}
	if (m->state != 0) {
		return audit_reject(failure, "drive_state", m->state, 0);
	}
	if (m->mos_temperature >= 55) {
		return audit_reject(failure, "mos_c", m->mos_temperature, 55);
	}
	if (m->motor_temperature >= 55) {
		return audit_reject(failure, "motor_c", m->motor_temperature, 55);
	}
	if (!(fabsf(a->sample.velocity_rad_s) <= 0.05f)) {
		return audit_reject(failure, "velocity_rad_s", a->sample.velocity_rad_s, 0.05f);
	}
	if (!(fabsf(m->position) < a->axis.mapping.position)) {
		return audit_reject(failure, "position_rad", m->position, a->axis.mapping.position);
	}
	if (!(fabsf(a->sample.effort_nm) < a->axis.mapping.torque)) {
		return audit_reject(failure, "effort_nm", a->sample.effort_nm, a->axis.mapping.torque);
	}
	if (!(fabsf(m->position - pm0) <= 0.15f * RAD_PER_DEG)) {
		return audit_reject(failure, "pm_delta_deg", (m->position - pm0) / RAD_PER_DEG, 0.15f);
	}
	if (!(delta <= 0.15f)) {
		return audit_reject(failure, "q_delta_deg", (a->q - q0) / RAD_PER_DEG, 0.15f);
	}
	*drift = fmaxf(*drift, delta);
	return true;
}

static bool bus_audit_sample(const struct reading *a, float q0, float pm0, float *drift)
{
	return bus_audit_check(a, q0, pm0, drift, NULL);
}

static int bench_six(const struct shell *sh)
{
	enum { COUNT = 120, PERIOD_US = M6_LIFT_PERIOD_MS * 1000 };
	float start[6], pm[6], drift = 0;
	uint32_t min_us = UINT32_MAX, max_us = 0, total_us = 0, over = 0;

	/* Both complete scans are outside the timed intervals. Configuration
	 * is cached during the 120 cycles, so a reset is not detected instantly. */
	for (int n = 0; n <= COUNT; ++n) {
		if (n == 0 || n == COUNT) {
			for (int i = 0; i < 6; ++i) {
				if (!locked() || bus_error) {
					return bus_audit_error(sh, "lock_or_bus", -EPERM, i + 1, n);
				}
				uint32_t ticks;
				int rc = read_inhibited_timeout(i, &ticks);
				if (rc || ticks != 2000) {
					return bus_audit_error(sh, n ? "recheck" : "preflight",
							       rc ? rc : -EPERM, i + 1, n);
				}
				if (!n) {
					start[i] = axes[i].q;
					pm[i] = axes[i].pm;
				}
				if (!bus_audit_sample(&axes[i], start[i], pm[i], &drift) ||
				    !(fabsf(axes[i].pm - pm[i]) <= 0.15f * RAD_PER_DEG)) {
					return bus_audit_error(sh, "feedback", -EIO, i + 1, n);
				}
			}
			if (n == COUNT) {
				break;
			}
		}
		uint32_t begin = k_cycle_get_32();
		/* Same order as the group scan, then one more 8-byte STATUS
		 * query per axis in place of each actual command. */
		for (int j = 0; j < 12; ++j) {
			int i = j % 6, reg;
			struct reading *a = &axes[i];
			if (!locked() || bus_error || !a->ready) {
				return bus_audit_error(sh, "lock_or_bus", -EPERM, i + 1, n);
			}
			int rc = j < 6 ? read_axis(a, false, &reg) : request(a, M6_DM_STATUS, NULL);
			if (rc || !bus_audit_sample(a, start[i], pm[i], &drift)) {
				return bus_audit_error(sh, rc ? "can_read" : "feedback",
						       rc ? rc : -EIO, i + 1, n);
			}
			/* Bound slow runs even if all exchanges returned success.
			 * A blocking read may take longer than a control cycle. */
			if (k_cyc_to_us_ceil32(k_cycle_get_32() - begin) >= 2 * PERIOD_US) {
				return bus_audit_error(sh, "deadline", -ETIMEDOUT, i + 1, n);
			}
		}
		uint32_t us = k_cyc_to_us_ceil32(k_cycle_get_32() - begin);
		if (!us || us >= 2 * PERIOD_US) {
			return bus_audit_error(sh, "deadline", -ETIMEDOUT, 6, n);
		}
		min_us = MIN(min_us, us);
		max_us = MAX(max_us, us);
		total_us += us;
		if (us >= PERIOD_US) {
			++over;
		} else {
			k_busy_wait(PERIOD_US - us);
		}
	}
	shell_print(sh,
		    "{\"ok\":%s,\"source\":\"can_readonly\",\"actuation\":false,"
		    "\"reads_per_cycle\":18,\"cycles\":%d,\"budget_us\":%d,"
		    "\"min_us\":%u,\"mean_us\":%u,\"max_us\":%u,\"overruns\":%u,"
		    "\"max_delta_deg\":%.5f,\"status_only_proxy\":true%s}",
		    over ? "false" : "true", COUNT, PERIOD_US, min_us, total_us / COUNT,
		    max_us, over, (double)drift, over ? ",\"error\":\"budget\"" : "");
	return over ? -ETIMEDOUT : 0;
}

#endif
