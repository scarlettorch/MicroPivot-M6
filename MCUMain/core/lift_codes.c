/* SPDX-License-Identifier: Apache-2.0 */
#include "lift_codes.h"
#include <math.h>
#include <string.h>

bool m6_position_nearest(float pm, uint16_t *code) {
  if (!code || !(fabsf(pm) < 12.5f))
    return false;
  unsigned n = (unsigned)((pm + 12.5f) / 25.0f * 65535.0f + 0.5f);
  if (!n || n >= 65535)
    return false;
  *code = (uint16_t)n;
  return true;
}

/* The previous complete group was checked on the preceding iteration.
 * Enumerate all nonempty subsets of changed axes. No assumption on which
 * drive processes its command first, including the first hold after alignment.
 */
static bool combinations(const kin_model_t *m, const float old[6],
                         const float next[6], float start_z, m6_code_report *r,
                         float *last_z) {
  unsigned changed = 0;
  for (int i = 0; i < 6; ++i)
    if (next[i] != old[i])
      changed |= 1U << i;
  for (unsigned mask = changed; mask; mask = (mask - 1) & changed) {
    float q[6];
    for (int i = 0; i < 6; ++i)
      q[i] = (mask & (1U << i)) ? next[i] : old[i];
    kin_transform_t t;
    if (kin_forward(m, q, &t) != KIN_STATUS_OK)
      return false;
    float z = t.position[2] * 1000;
    if (!isfinite(z))
      return false;
    r->min_mixed_dz_mm = fminf(r->min_mixed_dz_mm, z - start_z);
    ++r->combinations;
    if (mask == changed) {
      r->max_backstep_mm = fmaxf(r->max_backstep_mm, *last_z - z);
      *last_z = z;
    }
  }
  return true;
}

static const char *audit_codes(const kin_model_t *m, const m6_path *path,
                               const float pm0[6], m6_code_report *out,
                               m6_lift_table *table, float (*radians)[6],
                               unsigned ticks) {
  if (!m || !pm0 || !path || !out || !path->n || path->n > M6_SEGMENTS ||
      !ticks || ticks > 24000 ||
      ((table || radians) && ticks >= M6_LIFT_SAMPLES) ||
      path->duration != ticks / 200.f || kin_model_validate(m) != KIN_STATUS_OK)
    return "arguments";
  const float *q0 = path->q[0];
  float old[6], start[6];
  for (unsigned k = 0; k <= path->n; ++k)
    for (int i = 0; i < 6; ++i)
      if (!(fabsf(pm0[i]) < 12.5f && path->q[k][i] >= m->joints[i].minimum &&
            path->q[k][i] <= m->joints[i].maximum))
        return "alignment";
  memcpy(old, q0, sizeof(old));
  motion_fk(m, q0, start);
  float last_z = start[2];
  m6_code_report r = {.min_dz_mm = INFINITY};
  for (unsigned k = 0; k <= ticks; ++k) {
    float ref[6], next[6];
    motion_sample(path, k * M6_LIFT_PERIOD_MS / 1000.0f, ref);
    for (int i = 0; i < 6; ++i) {
      int sign = i == 4 ? -1 : 1;
      float pm = pm0[i] + sign * (ref[i] - q0[i]);
      if (!(fabsf(pm) < 12.5f))
        return "pm_range";
      uint16_t code;
      if (!m6_position_nearest(pm, &code))
        return "pm_endpoint";
      float pos = code / 65535.0f * 25.0f - 12.5f;
      next[i] = q0[i] + sign * (pos - pm0[i]);
      if (!(next[i] >= m->joints[i].minimum &&
            next[i] <= m->joints[i].maximum &&
            fabsf(next[i] - ref[i]) <= M6_LIFT_ROUNDING_RAD))
        return "joint_limit";
      if (table)
        table->position[k][i] = code;
      if (radians)
        radians[k][i] = next[i];
    }
    unsigned before = r.combinations;
    if (!combinations(m, old, next, start[2], &r, &last_z))
      return "fk";
    if (r.combinations != before) {
      float tcp[6];
      motion_fk(m, next, tcp);
      float xy = hypotf(tcp[0] - start[0], tcp[1] - start[1]);
      if (!isfinite(xy))
        return "fk";
      r.max_xy_mm = fmaxf(r.max_xy_mm, xy);
    }
    r.end_dz_mm = last_z - start[2];
    r.min_dz_mm = fminf(r.min_dz_mm, r.end_dz_mm);
    ++r.samples;
    memcpy(old, next, sizeof(old));
  }
  *out = r;
  return NULL;
}

const char *m6_lift_codes(const kin_model_t *m, const m6_path *path,
                          const float pm0[6], m6_code_report *out,
                          m6_lift_table *table, float (*radians)[6]) {
  return audit_codes(m, path, pm0, out, table, radians, M6_LIFT_SAMPLES - 1);
}

const char *m6_preview_ascent(const kin_model_t *model, const m6_path *path,
                              const float pm0[6], unsigned ticks,
                              m6_code_report *out) {
  return audit_codes(model, path, pm0, out, NULL, NULL, ticks);
}

const char *m6_lift_code_audit(const float start_deg[6], const float pm0[6],
                               m6_code_report *out, float (*radians)[6],
                               unsigned capacity) {
  if (!start_deg || !pm0 || !out || (radians && capacity < M6_LIFT_SAMPLES))
    return "arguments";
  kin_model_t model;
  motion_model(&model, 0);
  m6_path path = {.duration = M6_LIFT_DURATION_MS / 1000.0f};
  if (!motion_joints(&model, start_deg, path.q[0]))
    return "joint_limit";
  float goal[6];
  motion_fk(&model, path.q[0], goal);
  goal[2] += 5;
  if (!motion_line(&model, &path, goal) ||
      !(motion_min_time(&path) <= path.duration))
    return "line_failed";
  return m6_lift_codes(&model, &path, pm0, out, NULL, radians);
}
