/* SPDX-License-Identifier: Apache-2.0 */
#include "joint_program.h"
#include "../model/m6_geometry.h"
#include "lift_audit.h"
#include <math.h>

bool m6_joint_step(m6_move *out, unsigned joint, int direction) {
  if (!out)
    return false;
  *out = (m6_move){0};
  if (joint < 1 || joint > 6 || (direction != -1 && direction != 1))
    return false;
  out->kind = M6_AXIS_STEP;
  out->duration_ms = M6_AXIS_STEP_MS;
  out->goal[joint - 1] = direction * M6_AXIS_STEP_DEG;
  return true;
}

bool m6_joint_target(m6_move *out, const float degrees[6],
                     uint32_t duration_ms) {
  static const float limit[] = M6_LIMIT_DEG;
  if (!out)
    return false;
  m6_move next = {.kind = M6_MOVEJ, .duration_ms = duration_ms};
  bool valid = degrees && duration_ms >= 100 && duration_ms <= 120000 &&
               !(duration_ms % M6_LIFT_PERIOD_MS);
  for (unsigned i = 0; valid && i < 6; ++i) {
    next.goal[i] = degrees[i];
    valid = fabsf(next.goal[i]) <= limit[i];
  }
  *out = valid ? next : (m6_move){0};
  return valid;
}

bool m6_wrist_first_target(m6_move *out, const float degrees[6],
                           uint32_t total_ms) {
  if (!m6_joint_target(out, degrees, total_ms))
    return false;
  if (total_ms <= M6_WRIST_LEAD_MS + M6_WRIST_SETTLE_MS) {
    *out = (m6_move){0};
    return false;
  }
  out->kind = M6_WRIST_FIRST;
  return true;
}
