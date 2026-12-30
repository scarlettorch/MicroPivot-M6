/* SPDX-License-Identifier: Apache-2.0 */
#ifndef M6_LIFT_AUDIT_H
#define M6_LIFT_AUDIT_H

#ifndef M6_LIFT_PERIOD_MS
#define M6_LIFT_PERIOD_MS 5
#endif
/* Accepted jitter between stop-observation scan end times. The 5 ms builds
 * keep 0.5 ms; the 8 ms desk build allows slower six-axis scans. */
#ifndef M6_STOP_OBSERVE_JITTER_US
#define M6_STOP_OBSERVE_JITTER_US 500U
#endif
#define M6_LIFT_DURATION_MS 3000

typedef struct {
  unsigned samples;
  float delta_deg[6], pm_delta_deg[6], peak_deg_s[6];
  float min_dz_mm, max_xy_mm, end_dz_mm, max_backstep_mm;
} m6_lift_report;

/* Bare coupler, MIT position field only. No setpoints or bus access. */
const char *m6_lift_audit(const float start_deg[6], const float pm_rad[6],
                          const int sign[6], const float pmax[6],
                          m6_lift_report *out);

#endif
