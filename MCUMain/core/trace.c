/* SPDX-License-Identifier: Apache-2.0 */
#include "trace.h"
#include "../model/m6_geometry.h"
#include "motion.h"
#include "tool.h"
#include <math.h>
#include <string.h>

static double travel(const float a[6], const float b[6]) {
  double total = 0;
  for (int j = 0; j < 6; ++j)
    total += fabs((double)a[j] - b[j]);
  return total;
}

/* Within a knot interval all axes are monotone, so total absolute travel is
 * monotone too. Bisect for the furthest point within the requested step.
 * Sample in spline coordinates since the time law only changes speed. */
static float advance(const m6_path *path, unsigned k, float lo,
                     const float prev[6], const float end[6], double step,
                     float next[6]) {
  float hi = 1;
  for (;;) {
    float mid = (lo + hi) / 2;
    if (mid == lo || mid == hi)
      return lo;
    float q[6];
    motion_sample_segment(path, k, mid, q);
    for (int j = 0; j < 6; ++j) {
      // Guard against roundoff at a flat tangent or a joint limit.
      float a = fminf(prev[j], end[j]), b = fmaxf(prev[j], end[j]);
      q[j] = fminf(b, fmaxf(a, q[j] / RAD_PER_DEG));
    }
    if (travel(prev, q) <= step) {
      lo = mid;
      memcpy(next, q, sizeof(q));
    } else {
      hi = mid;
    }
  }
}

static const char *prepare(const float start_deg[6], const float tcp[6],
                           enum m6_trace_mode mode, const float target[6],
                           kin_model_t *model, m6_path *path) {
  m6_tool tool = M6_TOOL_DEFAULT;
  memcpy(tool.tcp, tcp, sizeof(tool.tcp));
  char profile[M6_TOOL_JSON_CAP];
  if (m6_tool_json(&tool, profile, sizeof(profile)) < 0)
    return "tool_invalid";
  m6_tool_model(model, &tool);
  path->n = 1;
  if (!motion_joints(model, start_deg, path->q[0]))
    return "joint_limit";
  if (mode == M6_TRACE_JOINT) {
    if (!motion_joints(model, target, path->q[1]))
      return "joint_limit";
  } else if (mode == M6_TRACE_XYZ || mode == M6_TRACE_POSE) {
    for (int i = 0; i < (mode == M6_TRACE_XYZ ? 3 : 6); ++i)
      if (!isfinite(target[i]) || fabsf(target[i]) > (i < 3 ? 10000 : 360))
        return "invalid_vector";
    if (!(mode == M6_TRACE_XYZ ? motion_line(model, path, target)
                               : motion_line_pose(model, path, target)))
      return "line_failed";
  } else {
    return "arguments";
  }
  float duration = motion_min_time(path);
  path->duration = duration;
  if (!isfinite(duration) || duration > 120)
    return "duration";
  return NULL;
}

const char *m6_trace_timed(const float start_deg[6], const float tcp[6],
                           enum m6_trace_mode mode, const float target[6],
                           unsigned ticks, float (*q_rad)[6], size_t capacity) {
  if (!start_deg || !tcp || !target || !q_rad || !ticks || ticks > 24000 ||
      capacity < ticks)
    return "arguments";
  kin_model_t model;
  m6_path path = {0};
  const char *error = prepare(start_deg, tcp, mode, target, &model, &path);
  if (error)
    return error;
  const float duration = (float)ticks / 200.0f;
  if (duration < path.duration)
    return "duration";
  path.duration = duration;
  for (unsigned i = 0; i < ticks; ++i)
    motion_sample(&path, (float)(i + 1) / 200.0f, q_rad[i]);
  return NULL;
}

const char *m6_trace_path(const float start_deg[6], const float tcp[6],
                          enum m6_trace_mode mode, const float target[6],
                          double max_step_deg, float (*q_deg)[6],
                          size_t capacity, m6_trace_info *info) {
  if (!start_deg || !tcp || !target || !q_deg || !info || capacity < 2 ||
      !isfinite(max_step_deg) || max_step_deg <= 0)
    return "arguments";
  if (capacity > M6_TRACE_MAX_SAMPLES)
    capacity = M6_TRACE_MAX_SAMPLES;

  kin_model_t model;
  m6_path path = {0};
  const char *error = prepare(start_deg, tcp, mode, target, &model, &path);
  if (error) {
    if (!strcmp(error, "duration"))
      info->duration_s = path.duration;
    return error;
  }
  unsigned n = 1;
  memcpy(q_deg[0], start_deg, sizeof(q_deg[0]));
  for (unsigned k = 0; k < path.n; ++k) {
    static const float limit[] = M6_LIMIT_DEG;
    float end[6];
    for (int j = 0; j < 6; ++j) {
      float d = path.q[k + 1][j] / RAD_PER_DEG;
      end[j] = mode == M6_TRACE_JOINT ? target[j]
                                      : fmaxf(-limit[j], fminf(limit[j], d));
    }
    float f = 0;
    while (travel(q_deg[n - 1], end) > max_step_deg) {
      if (n + 1 >= capacity)
        return "sample_limit";
      float next =
          advance(&path, k, f, q_deg[n - 1], end, max_step_deg, q_deg[n]);
      if (next == f || !travel(q_deg[n - 1], q_deg[n]))
        return "sample_limit";
      f = next;
      ++n;
    }
    if (n >= capacity)
      return "sample_limit";
    memcpy(q_deg[n++], end, sizeof(end));
  }
  info->samples = n;
  info->segments = path.n;
  info->duration_s = path.duration;
  motion_fk(&model, path.q[path.n], info->end_tcp);
  return NULL;
}

const char *m6_trace_bare_fk(const float (*q_rad)[6], size_t count,
                             float (*tcp)[6], size_t capacity) {
  if (!q_rad || !tcp || !count || capacity < count)
    return "arguments";
  kin_model_t model;
  motion_model(&model, 0);
  for (size_t i = 0; i < count; ++i) {
    for (int j = 0; j < 6; ++j)
      if (!(q_rad[i][j] >= model.joints[j].minimum &&
            q_rad[i][j] <= model.joints[j].maximum))
        return "joint_limit";
    motion_fk(&model, q_rad[i], tcp[i]);
  }
  return NULL;
}
