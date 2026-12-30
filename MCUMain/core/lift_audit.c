/* SPDX-License-Identifier: Apache-2.0 */
#include "lift_audit.h"
#include "motion.h"
#include <math.h>
#include <string.h>

/* Mirror VectorSpin's MIT 16-bit position truncation and decoding without
 * linking its control-frame encoder into the maintenance image. */
static float position_field(float pm, float range) {
  unsigned code = (unsigned)((pm + range) / (2 * range) * 65535.0f);
  return code / 65535.0f * (2 * range) - range;
}

const char *m6_lift_audit(const float start_deg[6], const float pm_rad[6],
                          const int sign[6], const float pmax[6],
                          m6_lift_report *out) {
  if (!start_deg || !pm_rad || !sign || !pmax || !out)
    return "arguments";
  kin_model_t m;
  motion_model(&m, 0);
  m6_path path = {.duration = M6_LIFT_DURATION_MS / 1000.0f};
  if (!motion_joints(&m, start_deg, path.q[0]))
    return "joint_limit";
  for (int i = 0; i < 6; i++)
    if (sign[i] != (i == 4 ? -1 : 1) || pmax[i] != 12.5f ||
        !(fabsf(pm_rad[i]) < pmax[i]))
      return "motor_mapping";

  float start[6], goal[3], prev[6];
  memcpy(prev, path.q[0], sizeof(prev));
  motion_fk(&m, prev, start);
  memcpy(goal, start, sizeof(goal));
  goal[2] += 5;
  if (!motion_line(&m, &path, goal))
    return "line_failed";
  if (!(motion_min_time(&path) <= path.duration))
    return "duration";

  m6_lift_report r = {0};
  float last_z = start[2];
  for (int ms = 0; ms <= M6_LIFT_DURATION_MS; ms += M6_LIFT_PERIOD_MS) {
    float q[6], quantized[6], tcp[6];
    motion_sample(&path, ms / 1000.0f, q);
    for (int i = 0; i < 6; i++) {
      float delta = q[i] - path.q[0][i];
      float pm = pm_rad[i] + sign[i] * delta;
      if (!(fabsf(pm) < pmax[i]))
        return "pm_range";
      quantized[i] =
          path.q[0][i] + sign[i] * (position_field(pm, pmax[i]) - pm_rad[i]);
      const kin_joint_t *j = &m.joints[i];
      if (!(q[i] >= j->minimum && q[i] <= j->maximum &&
            quantized[i] >= j->minimum && quantized[i] <= j->maximum))
        return "joint_limit";
      float rate = fabsf(q[i] - prev[i]) * (1000.0f / M6_LIFT_PERIOD_MS);
      r.peak_deg_s[i] = fmaxf(r.peak_deg_s[i], rate / RAD_PER_DEG);
      r.delta_deg[i] = delta / RAD_PER_DEG;
      r.pm_delta_deg[i] = sign[i] * r.delta_deg[i];
      prev[i] = q[i];
    }
    // Static FK of the encoded positions including t=0. This cannot
    // predict tracking, compliance, gravity or actual contact.
    motion_fk(&m, quantized, tcp);
    r.end_dz_mm = tcp[2] - start[2];
    r.min_dz_mm = fminf(r.min_dz_mm, r.end_dz_mm);
    r.max_backstep_mm = fmaxf(r.max_backstep_mm, last_z - tcp[2]);
    r.max_xy_mm =
        fmaxf(r.max_xy_mm, hypotf(tcp[0] - start[0], tcp[1] - start[1]));
    last_z = tcp[2];
    ++r.samples;
  }
  *out = r;
  return NULL;
}
