/* SPDX-License-Identifier: Apache-2.0 */
#include "workcell.h"
#include "../model/m6_geometry.h"
#include <math.h>
#include <string.h>

struct m6_envelope {
  unsigned link;
  float center[3], half[3];
};
#include "../model/m6_envelopes.h"

static const float flange[3] = M6_FLANGE_MM;
static const float offsets[6][3] = M6_OFFSETS_MM;
static const float axes[6][3] = M6_AXES;
static const float limits[6] = M6_LIMIT_DEG;

static bool box_valid(const m6_box *b) {
  for (int j = 0; j < 3; ++j)
    if (!(b->min[j] >= -2000 && b->max[j] <= 2000 && b->min[j] < b->max[j]))
      return false;
  return true;
}

static float norm(const float v[3]) {
  return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static bool prepare(const m6_workcell *w, const kin_model_t *m,
                    struct m6_envelope *tool) {
  if (!w || !m || !box_valid(&w->bounds) || w->count > M6_MAX_OBSTACLES ||
      !(w->margin_mm >= 0 && w->margin_mm <= 2000) ||
      !(w->tool_radius_mm >= 0 && w->tool_radius_mm <= 2000) ||
      kin_model_validate(m) != KIN_STATUS_OK)
    return false;
  for (unsigned i = 0; i < w->count; ++i)
    if (!box_valid(&w->keepouts[i]))
      return false;
  kin_model_t bare;
  motion_model(&bare, 0);
  // Envelopes are tied to this exact assembly. Only the TCP may change.
  for (int j = 0; j < 6; j++) {
    const kin_joint_t *a = &m->joints[j], *b = &bare.joints[j];
    if (a->minimum != b->minimum || a->maximum != b->maximum ||
        memcmp(a->axis, b->axis, sizeof(a->axis)) ||
        memcmp(a->parent_to_joint_zero.position,
               b->parent_to_joint_zero.position,
               sizeof(a->parent_to_joint_zero.position)) ||
        memcmp(a->parent_to_joint_zero.rotation,
               b->parent_to_joint_zero.rotation,
               sizeof(a->parent_to_joint_zero.rotation)))
      return false;
  }
  float d[3];
  tool->link = 5;
  for (int j = 0; j < 3; j++) {
    d[j] =
        (m->last_link_to_tcp.position[j] - bare.last_link_to_tcp.position[j]) *
        1000;
    tool->center[j] = flange[j] + d[j] * 0.5f;
    tool->half[j] = fabsf(d[j]) * 0.5f;
  }
  float length = norm(d);
  return d[2] >= 0 && length <= 80.00002f &&
         (length == 0 || w->tool_radius_mm > 0);
}

// Upper bound on the height of every point of an envelope at ANY joint
// angles. The offset of joint i is translated before rotation i. J1 yaw
// preserves Z, and J2/J3 pitch about parallel Y axes, so the Y components
// of offsets 2 and 3 never contribute to height. For later translations
// and the entire local box use the rotation-invariant Euclidean norm.
// Fall back to the usual swept bound if the model axes ever change.
static float maximum_height(unsigned link, float local_radius, float margin) {
  if (link >= 6 || axes[0][0] != 0 || axes[0][1] != 0 ||
      axes[1][0] != 0 || axes[1][2] != 0 ||
      axes[2][0] != 0 || axes[2][2] != 0)
    return INFINITY;
  float height = local_radius + margin;
  for (unsigned i = 0; i <= link; ++i) {
    const float *v = offsets[i];
    if (i <= 1)
      height += v[2];
    else if (i <= 3)
      height += sqrtf(v[0] * v[0] + v[2] * v[2]);
    else
      height += norm(v);
  }
  return height;
}

// World AABB of the transformed local box. A separating world axis is
// sufficient. Absence of such an axis conservatively rejects the interval.
static bool allowed(const m6_workcell *w, const struct m6_envelope *e,
                    const kin_transform_t *t, const float err[6], float pad) {
  float radial[3];
  for (int j = 0; j < 3; j++)
    radial[j] = fabsf(e->center[j]) + e->half[j];
  const float local_radius = norm(radial);
  const float margin = pad + w->margin_mm + 0.01f;
  float radius = local_radius;
  for (int i = (int)e->link; i >= 0; --i) {
    pad += radius * err[i];
    radius += norm(offsets[i]);
  }
  pad += w->margin_mm + 0.01f; // Numeric guard in mm.
  m6_box swept;
  for (int j = 0; j < 3; j++) {
    float center = t->position[j], half = pad;
    for (int k = 0; k < 3; k++) {
      float r = t->rotation[3 * j + k];
      center += r * e->center[k];
      half += fabsf(r) * e->half[k];
    }
    swept.min[j] = center - half;
    swept.max[j] = center + half;
    if (!(swept.min[j] > w->bounds.min[j]) || !isfinite(swept.max[j]))
      return false;
    // Two independent upper bounds. Only the ceiling uses the second one.
    // Keep the original swept volume for the floor, walls and keepouts.
    if (!(swept.max[j] < w->bounds.max[j]) &&
        !(j == 2 && maximum_height(e->link, local_radius, margin) < w->bounds.max[j]))
      return false;
  }
  for (unsigned i = 0; i < w->count; i++) {
    const m6_box *b = &w->keepouts[i];
    bool separate = false;
    for (int j = 0; j < 3; j++)
      separate |= swept.min[j] > b->max[j] || swept.max[j] < b->min[j];
    if (!separate)
      return false;
  }
  return true;
}

static bool inside_geometry(const m6_workcell *w,
                            const struct m6_envelope *tool, const float q[6],
                            const float err[6]) {
  kin_transform_t t;
  kin_transform_identity(&t);
  for (int i = 0; i < 6; ++i) {
    float rpy[3];
    for (int j = 0; j < 3; j++)
      rpy[j] = axes[i][j] * q[i];
    kin_transform_t a, next;
    kin_transform_from_xyz_rpy(&a, offsets[i], rpy);
    for (int j = 0; j < 3; ++j) {
      next.position[j] = t.position[j];
      for (int k = 0; k < 3; k++) {
        next.position[j] += t.rotation[3 * j + k] * a.position[k];
        next.rotation[3 * j + k] = 0;
        for (int h = 0; h < 3; ++h)
          next.rotation[3 * j + k] +=
              t.rotation[3 * j + h] * a.rotation[3 * h + k];
      }
    }
    t = next;
    for (unsigned n = 0; n < sizeof(m6_mesh_boxes) / sizeof(m6_mesh_boxes[0]);
         n++)
      if (m6_mesh_boxes[n].link == (unsigned)i &&
          !allowed(w, &m6_mesh_boxes[n], &t, err, 0))
        return false;
  }
  return allowed(w, tool, &t, err, w->tool_radius_mm);
}

static bool inside(const m6_workcell *w, const struct m6_envelope *tool,
                   const float q[6], const float err[6]) {
  for (int i = 0; i < 6; ++i)
    if (!(fabsf(q[i]) + err[i] <= limits[i] * RAD_PER_DEG))
      return false;
  return inside_geometry(w, tool, q, err);
}

bool m6_pose_in_cell(const m6_workcell *w, const kin_model_t *m,
                     const float q[6]) {
  struct m6_envelope tool;
  return q && prepare(w, m, &tool) && inside(w, &tool, q, (float[6]){0});
}

bool m6_pose_geometry_in_cell(const m6_workcell *w, const kin_model_t *m,
                              const float q[6]) {
  struct m6_envelope tool;
  return q && prepare(w, m, &tool) &&
         inside_geometry(w, &tool, q, (float[6]){0});
}

static bool path_in_cell(const m6_workcell *w, const kin_model_t *m,
                         const m6_path *p, const float error[6],
                         bool check_joint_limits) {
  struct m6_envelope tool;
  if (!p || !p->n || p->n > M6_SEGMENTS || !error || !prepare(w, m, &tool))
    return false;
  for (int i = 0; i < 6; ++i)
    if (!(isfinite(error[i]) && error[i] >= 0))
      return false;
  for (unsigned k = 0; k < p->n; ++k) {
    float prev[6], length = 0;
    for (int i = 0; i < 6; ++i) {
      if (check_joint_limits &&
          (!(fabsf(p->q[k][i]) <= limits[i] * RAD_PER_DEG) ||
           !(fabsf(p->q[k + 1][i]) <= limits[i] * RAD_PER_DEG)))
        return false;
      prev[i] = p->q[k][i];
      length += fabsf(p->q[k + 1][i] - prev[i]);
    }
    unsigned parts = 1 + (unsigned)(length / (0.2f * RAD_PER_DEG));
    for (unsigned n = 1; n <= parts; n++) {
      float end[6], mid[6], bound[6];
      if (n == parts)
        memcpy(end, p->q[k + 1], sizeof(end));
      else
        motion_sample_segment(p, k, (float)n / parts, end);
      // Each joint is monotone within this knot. The Cartesian enclosure
      // covers every combination in the interval, including reversals at knots.
      for (int i = 0; i < 6; i++) {
        mid[i] = (prev[i] + end[i]) * 0.5f;
        bound[i] = error[i] + fabsf(prev[i] - end[i]) * 0.5f;
        prev[i] = end[i];
      }
      if (check_joint_limits ? !inside(w, &tool, mid, bound)
                             : !inside_geometry(w, &tool, mid, bound))
        return false;
    }
  }
  return true;
}

bool m6_path_in_cell(const m6_workcell *w, const kin_model_t *m,
                     const m6_path *p, const float error[6]) {
  return path_in_cell(w, m, p, error, true);
}

bool m6_path_geometry_in_cell(const m6_workcell *w, const kin_model_t *m,
                              const m6_path *p, const float error[6]) {
  return path_in_cell(w, m, p, error, false);
}

bool m6_bare_segment(const m6_workcell *cell, const float start_deg[6],
                     const float goal_deg[6], const float error_rad[6],
                     bool recovery) {
  if (!cell || !start_deg || !goal_deg || !error_rad)
    return false;
  kin_model_t model;
  motion_model(&model, 0);
  m6_path path = {.n = 1};
  if (!motion_joints(&model, goal_deg, path.q[1]))
    return false;
  for (int i = 0; i < 6; ++i) {
    if (!(fabsf(start_deg[i]) <= 180.f))
      return false;
    path.q[0][i] = start_deg[i] * RAD_PER_DEG;
  }
  return path_in_cell(cell, &model, &path, error_rad, !recovery);
}

bool m6_path_recovery_in_cell(const m6_workcell *w, const kin_model_t *m,
                              const m6_path *p, const float error[6],
                              float floor_margin_mm) {
  if (!w || !m || !p || !error || !(floor_margin_mm >= 0 &&
                                    floor_margin_mm <= 50)) {
    return false;
  }
  m6_workcell relaxed = *w;
  relaxed.bounds.min[2] -= floor_margin_mm;
  return path_in_cell(&relaxed, m, p, error, false);
}

bool m6_pose_recovery_in_cell(const m6_workcell *w, const kin_model_t *m,
                              const float q[6], float floor_margin_mm) {
  struct m6_envelope tool;
  if (!w || !m || !q || !(floor_margin_mm >= 0 && floor_margin_mm <= 50) ||
      !prepare(w, m, &tool)) {
    return false;
  }
  m6_workcell relaxed = *w;
  relaxed.bounds.min[2] -= floor_margin_mm;
  return inside_geometry(&relaxed, &tool, q, (float[6]){0});
}
