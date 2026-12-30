/* SPDX-License-Identifier: Apache-2.0 */
/* Only included by the read-only parser. No transport except read_axis. */
#if !defined(M6_TRIP_CHECK) || defined(M6_COMMISSION) || defined(M6_TIMEOUT_SETUP) || \
    defined(M6_J2_FIXTURE) || defined(M6_WRIST)
#error "Trip diagnostic is a separate read-only build"
#endif

#include "gravity.h"
#include "roundtrip.h"

#include "station.h"

static int trip_check(const struct shell *sh)
{
	float q[6], radians[6], pm[6], gravity[6], envelope[6];
	uint32_t ticks;
	m6_trip_report report;
	if (!locked() || bus_error || tool.id != 0 || tool.mass_g != -1) {
		shell_print(sh, "{\"ok\":false,\"error\":\"lock_bus_or_tool\"}");
		return -EPERM;
	}
	for (int i = 0; i < 6; ++i) {
		if (tool.tcp[i] != 0) {
			shell_print(sh, "{\"ok\":false,\"error\":\"tool\"}");
			return -EPERM;
		}
	}
	for (int i = 0; i < 6; ++i) {
		if (timeout_check(i, &ticks) || ticks != 2000) {
			shell_print(sh, "{\"ok\":false,\"error\":\"trip_read\",\"id\":%d}", i + 1);
			return -EPERM;
		}
		radians[i] = axes[i].q;
		q[i] = radians[i] / RAD_PER_DEG;
		pm[i] = axes[i].pm;
		envelope[i] = 0.12f * RAD_PER_DEG; /* Geometry assumption only. */
	}
	const char *error = m6_trip_audit(M6_WIDE, q, pm, &trip_cell, envelope, &report, NULL, 0);
	for (int i = 0; i < 6; ++i) {
		if (timeout_check(i, &ticks) || ticks != 2000 ||
		    !(fabsf(axes[i].q - radians[i]) <= 0.15f * RAD_PER_DEG) ||
		    !(fabsf(axes[i].pm - pm[i]) <= 0.15f * RAD_PER_DEG)) {
			shell_print(sh, "{\"ok\":false,\"error\":\"trip_recheck\",\"id\":%d}", i + 1);
			return -EAGAIN;
		}
	}
	if (error || !m6_gravity_bare(radians, gravity)) {
		shell_print(sh, "{\"ok\":false,\"error\":\"%s\"}", error ? error : "gravity");
		return -ERANGE;
	}
	char buf[960];
	int n = snprintf(buf, sizeof(buf),
			 "{\"ok\":true,\"source\":\"can_readonly\",\"actuation\":false,"
			 "\"motion_permitted\":false,\"zone_revision\":\"" TRIP_REVISION "\","
			 "\"samples\":%u,\"period_ms\":5,\"envelope_assumption_deg\":0.12,"
			 "\"start_deg\":" ARRAY_FMT ",\"turned_deg\":" ARRAY_FMT
			 ",\"peak_deg_s\":" ARRAY_FMT ",\"estimated_free_arm_nm\":" ARRAY_FMT
			 ",\"lift_height_ok\":%s,\"min_mixed_dz_mm\":%.6f,\"end_dz_mm\":%.6f}",
			 report.samples, SIX(q), SIX(report.end_deg[1]), SIX(report.peak_deg_s),
			 SIX(gravity), report.lift_height_ok ? "true" : "false",
			 (double)report.lift.min_mixed_dz_mm, (double)report.lift.end_dz_mm);
	if (n < 0 || (size_t)n >= sizeof(buf)) {
		shell_print(sh, "{\"ok\":false,\"error\":\"buffer\"}");
		return -ENOSPC;
	}
	shell_print(sh, "%s", buf);
	return 0;
}
