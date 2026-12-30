/* SPDX-License-Identifier: Apache-2.0 */
#include "roundtrip.h"
#include <math.h>
#include <string.h>

const char *m6_trip_audit(enum m6_trip_kind kind, const float start_deg[6],
                          const float pm_rad[6], const m6_workcell *cell,
                          const float tracking_rad[6], m6_trip_report *out,
                          float (*samples_rad)[6], unsigned capacity) {
  const bool wide = kind == M6_WIDE;
  const unsigned total = wide ? M6_WIDE_TICKS : M6_TRIP_TICKS;
  if ((!wide && kind != M6_SMALL) || !out || !start_deg || !pm_rad || !cell ||
      !tracking_rad || (samples_rad && capacity < total + 1))
    return "arguments";
  kin_model_t model;
  motion_model(&model, 0);
  float home[6], envelope[6], prev[6];
  if (!motion_joints(&model, start_deg, home))
    return "joint_limit";
  for (unsigned i = 0; i < 6; ++i) {
    if (!(isfinite(tracking_rad[i]) && tracking_rad[i] >= 0))
      return "allowance";
    envelope[i] = tracking_rad[i] + M6_LIFT_ROUNDING_RAD;
  }
  float origin[6], elevated[6];
  motion_fk(&model, home, origin);
  memcpy(elevated, origin, sizeof(origin));
  if (wide) {
    float radius = hypotf(origin[0], origin[1]);
    if (!(radius > 16))
      return "radius";
    for (int j = 0; j < 2; ++j)
      elevated[j] *= 1 - 16 / radius;
    elevated[2] += 40;
  }
  m6_trip_report r = {0};
  memcpy(prev, home, sizeof(prev));
  if (samples_rad)
    memcpy(samples_rad[0], home, sizeof(home));
  r.samples = 1;
  for (unsigned leg = 0; leg < (wide ? 4 : 3); ++leg) {
    unsigned ticks = wide ? 1200 : (leg == 1 ? 400 : 600);
    m6_path path = {.duration = ticks / 200.f, .n = 1};
    memcpy(path.q[0], prev, sizeof(prev));
    float goal[6];
    motion_fk(&model, prev, goal);
    if (wide) {
      memcpy(goal, leg == 3 ? origin : elevated, sizeof(goal));
      if (leg == 1) {
        goal[5] += 40;
        if (goal[5] > 180)
          goal[5] -= 360;
      }
      if (!motion_line_pose(&model, &path, goal))
        return "line_failed";
      // Reject a different IK branch. Land on the exact original joint vector.
      if (leg == 3) {
        for (unsigned j = 0; j < 6; ++j)
          if (!(fabsf(path.q[path.n][j] - home[j]) < 0.02f * RAD_PER_DEG))
            return "return_branch";
        memcpy(path.q[path.n], home, sizeof(home));
      }
    } else if (leg == 0) {
      goal[2] += 5;
      if (!motion_line(&model, &path, goal))
        return "line_failed";
    } else if (leg == 1) {
      goal[5] += 1;
      if (goal[5] > 180)
        goal[5] -= 360;
      if (!motion_ik(&model, goal, prev, path.q[1]))
        return "ik_failed";
    } else {
      memcpy(path.q[1], home, sizeof(home));
    }
    if (!(motion_min_time(&path) <= path.duration))
      return "duration";
    if (!m6_path_in_cell(cell, &model, &path, envelope))
      return "workcell";
    if (leg == 0) {
      const char *err =
          m6_preview_ascent(&model, &path, pm_rad, ticks, &r.lift);
      if (err)
        return err;
      // Still report the geometry of subsequent legs on a rejected lift.
      // This diagnostic never arms an axis or supplies a CAN target table.
      r.lift_height_ok = r.lift.min_mixed_dz_mm >= 0 && r.lift.end_dz_mm > 0;
    }
    for (unsigned k = 1; k <= ticks; ++k) {
      float q[6];
      motion_sample(&path, k / 200.f, q);
      for (unsigned i = 0; i < 6; ++i) {
        const int sign = i == 4 ? -1 : 1;
        float pm = pm_rad[i] + sign * (q[i] - home[i]);
        uint16_t code;
        if (!m6_position_nearest(pm, &code))
          return "pm_range";
        float decoded = code / 65535.f * 25 - 12.5f;
        if (!(fabsf(pm - decoded) <= M6_LIFT_ROUNDING_RAD))
          return "rounding";
        float speed = fabsf(q[i] - prev[i]) * 200;
        if (!(speed <= (i < 3 ? 0.35f : 0.5f)))
          return "speed";
        r.peak_deg_s[i] = fmaxf(r.peak_deg_s[i], speed / RAD_PER_DEG);
      }
      memcpy(prev, q, sizeof(prev));
      if (samples_rad)
        memcpy(samples_rad[r.samples], q, sizeof(q));
      ++r.samples;
    }
    for (unsigned i = 0; i < 6; ++i)
      r.end_deg[leg][i] = prev[i] / RAD_PER_DEG;
  }
  if (r.samples != total + 1 || memcmp(home, prev, sizeof(home)))
    return "return";
  *out = r;
  return NULL;
}
