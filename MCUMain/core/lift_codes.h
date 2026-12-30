/* SPDX-License-Identifier: Apache-2.0 */
#ifndef M6_LIFT_CODES_H
#define M6_LIFT_CODES_H

#include "lift_audit.h"
#include "motion.h"
#include <stdint.h>

#define M6_LIFT_SAMPLES (1 + M6_LIFT_DURATION_MS / M6_LIFT_PERIOD_MS)
/* Half a position count plus a small float rounding allowance, radians. */
#define M6_LIFT_ROUNDING_RAD 0.0002f

typedef struct {
  uint16_t position[M6_LIFT_SAMPLES][6];
} m6_lift_table;

typedef struct {
  unsigned samples, combinations;
  float min_mixed_dz_mm, min_dz_mm, end_dz_mm, max_xy_mm, max_backstep_mm;
} m6_code_report;

/* M6 configuration requires a measured PMAX of 12.5 rad. Reject rail codes. */
bool m6_position_nearest(float pm, uint16_t *code);

/* Fixed M6 MIT mapping. Precompute while disabled. Positions are valid only
 * after success AND min_mixed_dz_mm >= 0. This is an endpoint test, not a
 * bound on physical tracking or contact. Either output array may be NULL. */
const char *m6_lift_codes(const kin_model_t *model, const m6_path *path,
                          const float pm0[6], m6_code_report *report,
                          m6_lift_table *table, float (*decoded_rad)[6]);

/* Diagnostic only. No variable-length writes to the fixed lift table. */
const char *m6_preview_ascent(const kin_model_t *model, const m6_path *path,
                              const float pm0[6], unsigned ticks,
                              m6_code_report *out);

/* Host readback audit, bare quick coupler, no actuator or bus access. */
const char *m6_lift_code_audit(const float start_deg[6], const float pm0[6],
                               m6_code_report *report, float (*decoded_rad)[6],
                               unsigned capacity);
#endif
