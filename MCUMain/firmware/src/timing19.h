/* SPDX-License-Identifier: Apache-2.0 */
/* Commissioning only. Measure the diagnostic transport, with a STATUS
 * request in each MIT slot. No command, configuration write or retry. */
#ifndef M6_TIMING19_H
#define M6_TIMING19_H

#include "bus_audit.h"
#include <stdio.h>
#include <string.h>

/* Only called after the timed loop has stopped. Never emit NaN/Inf into JSON. */
static void timing19_number(char out[56], float value)
{
	if (isfinite(value)) {
		int n = snprintf(out, 56, "%.8f", (double)value);
		if (n > 0 && n < 56) {
			return;
		}
	}
	memcpy(out, "null", 5);
}

static int timing19_feedback(const struct shell *sh, const struct audit_failure *f,
			     int id, int cycle, int step, const char *reg, uint32_t elapsed,
			     float q0, float pm0)
{
	char value[56], limit[56], start[56], pm[56];
	timing19_number(value, f->value);
	timing19_number(limit, f->limit);
	timing19_number(start, q0);
	timing19_number(pm, pm0);
	shell_print(sh,
		    "{\"ok\":false,\"source\":\"can_readonly\",\"actuation\":false,"
		    "\"error\":\"feedback\",\"id\":%d,\"cycle\":%d,\"rc\":%d,"
		    "\"step\":%d,\"reg\":\"%s\",\"reason\":\"%s\",\"value\":%s,"
		    "\"limit\":%s,\"elapsed_us\":%u,\"q0_rad\":%s,\"pm0_rad\":%s}",
		    id, cycle, -EIO, step, reg, f->reason, value, limit, elapsed, start, pm);
	return -EIO;
}

static int timing19_verify(const struct shell *sh, int cycle, float q0[6], float pm0[6],
			   float *drift)
{
	for (int i = 0; i < 6; ++i) {
		if (!locked() || bus_error) {
			return bus_audit_error(sh, "lock_or_bus", -EPERM, i + 1, cycle);
		}
		uint32_t ticks;
		int rc = read_inhibited_timeout(i, &ticks);
		if (rc || ticks != M6_TEST_TIMEOUT_TICKS) {
			return bus_audit_error(sh, cycle ? "recheck" : "preflight",
					       rc ? rc : -EPERM, i + 1, cycle);
		}
		if (!cycle) {
			q0[i] = axes[i].q;
			pm0[i] = axes[i].pm;
		}
		struct audit_failure fault;
		if (!bus_audit_check(&axes[i], q0[i], pm0[i], drift, &fault)) {
			return timing19_feedback(sh, &fault, i + 1, cycle, -1, "FULL", 0,
						 q0[i], pm0[i]);
		}
		if (!(fabsf(axes[i].pm - pm0[i]) <= 0.15f * RAD_PER_DEG)) {
			fault = (struct audit_failure){"pm_register_delta_deg",
					(axes[i].pm - pm0[i]) / RAD_PER_DEG, 0.15f};
			return timing19_feedback(sh, &fault, i + 1, cycle, -1, "FULL", 0,
						 q0[i], pm0[i]);
		}
	}
	return 0;
}

static int bench_cycle19(const struct shell *sh)
{
	enum { COUNT = 120, PERIOD_US = 1000 * M6_LIFT_PERIOD_MS };
	const uint64_t period = k_us_to_cyc_ceil64(PERIOD_US);
	uint32_t min_us = UINT32_MAX, max_us = 0, total_us = 0;
	uint32_t max_late = 0, max_jitter = 0, max_elapsed = 0;
	float q0[6], pm0[6], drift = 0;
	int rc = timing19_verify(sh, 0, q0, pm0, &drift);
	if (rc) {
		return rc;
	}

	uint64_t due = k_cycle_get_64(), previous = due;
	for (int n = 0; n < COUNT; ++n, due += period) {
		uint64_t begin = k_cycle_get_64();
		while (begin < due) {
			k_busy_wait(k_cyc_to_us_ceil32(due - begin));
			begin = k_cycle_get_64();
		}
		uint32_t late = k_cyc_to_us_ceil32(begin - due);
		max_late = MAX(max_late, late);
		if (n) {
			uint64_t gap = begin - previous;
			uint32_t jitter = k_cyc_to_us_ceil32(gap > period ? gap - period
									   : period - gap);
			max_jitter = MAX(max_jitter, jitter);
		}
		previous = begin;

		/* Check both sides of each blocking read. arm_can.c can return
		 * late, so report the first missed deadline and issue no more reads. */
		uint64_t end = begin;
		int reads = 0, id = 0;
		for (int j = 0; j < 19; ++j) {
			int i = !j ? n % 6 : (j <= 12 ? (j - 1) / 2 : j - 13);
			enum m6_dm_reg reg = !j ? M6_DM_TIMEOUT :
				(j <= 12 && (j & 1) ? M6_DM_XOUT : M6_DM_STATUS);
			struct reading *a = &axes[i];
			id = i + 1;
			if (!locked() || bus_error || !a->ready) {
				return bus_audit_error(sh, "lock_or_bus", -EPERM, id, n);
			}
			uint32_t raw;
			end = k_cycle_get_64();
			if (end >= due + period) {
				break;
			}
			rc = request(a, reg, reg == M6_DM_STATUS ? NULL : &raw);
			++reads;
			if (rc) {
				return bus_audit_error(sh, "can_read", rc, id, n);
			}
			if (reg == M6_DM_TIMEOUT && raw != M6_TEST_TIMEOUT_TICKS) {
				a->ready = false;
				return bus_audit_error(sh, "timeout_changed", -EIO, id, n);
			}
			if (reg == M6_DM_XOUT) {
				a->xout = dm_bits_float(raw);
				a->q = a->axis.sign * remainderf(a->xout, 6.28318530718f);
			}
			struct audit_failure fault;
			if (!bus_audit_check(a, q0[i], pm0[i], &drift, &fault)) {
				uint32_t elapsed = k_cyc_to_us_ceil32(k_cycle_get_64() - due);
				const char *name = reg == M6_DM_XOUT ? "XOUT" :
						   reg == M6_DM_STATUS ? "STATUS" : "TIMEOUT";
				return timing19_feedback(sh, &fault, id, n, j, name, elapsed,
							 q0[i], pm0[i]);
			}
			end = k_cycle_get_64();
			if (end >= due + period) {
				break;
			}
		}
		uint32_t us = k_cyc_to_us_ceil32(end - begin);
		uint32_t elapsed = k_cyc_to_us_ceil32(end - due);
		if (!us || elapsed >= PERIOD_US || reads != 19) {
			shell_print(sh,
				    "{\"ok\":false,\"source\":\"can_readonly\",\"actuation\":false,"
				    "\"error\":\"deadline\",\"rc\":%d,\"cycle\":%d,\"id\":%d,\"reads\":%d,"
				    "\"scan_us\":%u,\"elapsed_us\":%u,\"start_late_us\":%u,"
				    "\"max_period_jitter_us\":%u,\"overruns\":1}",
				    -ETIMEDOUT, n, id, reads, us, elapsed, late, max_jitter);
			return -ETIMEDOUT;
		}
		min_us = MIN(min_us, us);
		max_us = MAX(max_us, us);
		total_us += us;
		max_elapsed = MAX(max_elapsed, elapsed);
	}
	rc = timing19_verify(sh, COUNT, q0, pm0, &drift);
	if (rc) {
		return rc;
	}
	shell_print(sh,
		    "{\"ok\":true,\"source\":\"can_readonly\",\"actuation\":false,"
		    "\"reads_per_cycle\":19,\"cycles\":%d,\"budget_us\":%d,"
		    "\"min_us\":%u,\"mean_us\":%u,\"max_us\":%u,\"overruns\":0,"
		    "\"max_delta_deg\":%.5f,\"status_only_proxy\":true,"
		    "\"max_start_late_us\":%u,\"max_period_jitter_us\":%u,\"max_elapsed_us\":%u}",
		    COUNT, PERIOD_US, min_us, total_us / COUNT, max_us, (double)drift,
		    max_late, max_jitter, max_elapsed);
	return 0;
}

#endif
