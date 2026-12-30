/* SPDX-License-Identifier: Apache-2.0 */
#ifndef M6_JOINT_PROGRAM_H
#define M6_JOINT_PROGRAM_H

#include "lift_control.h"

/* Diagnostic replay only. The wrist uses a +/-30 rad/s range with 12-bit
 * feedback. Include static codes up to 0.03663 rad/s, exclude 0.05128.
 * Do not populate a live motor or retention profile from this estimate. */
static inline float m6_preview_still_rad_s(unsigned index) {
  return index < 3 ? .01f : .04f;
}

/* One-based model joints. All constructors invalidate out on failure.
 * A request never specifies gains, permits, drive IDs or a starting pose.
 * Only alignment can supply the initial six encoder readings. */
bool m6_joint_step(m6_move *out, unsigned joint, int direction);
bool m6_joint_target(m6_move *out, const float degrees[6],
                     uint32_t duration_ms);
bool m6_wrist_first_target(m6_move *out, const float degrees[6],
                           uint32_t total_ms);

#endif
