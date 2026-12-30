#include "motion.h"
#include "../model/m6_geometry.h"
#include <math.h>
#include <string.h>

void motion_model(kin_model_t *m, float tool_mm) {
  static const float offsets[][3] = M6_OFFSETS_MM, axes[][3] = M6_AXES;
  static const float flange[] = M6_FLANGE_MM, limits[] = M6_LIMIT_DEG;
  for (int j = 0; j < 6; ++j) {
    kin_joint_t *joint = &m->joints[j];
    kin_transform_identity(&joint->parent_to_joint_zero);
    for (int i = 0; i < 3; ++i) {
      joint->parent_to_joint_zero.position[i] = offsets[j][i] * 0.001f;
      joint->axis[i] = axes[j][i];
    }
    joint->maximum = limits[j] * RAD_PER_DEG;
    joint->minimum = -joint->maximum;
  }
  kin_transform_identity(&m->last_link_to_tcp);
  for (int i = 0; i < 3; ++i)
    m->last_link_to_tcp.position[i] = flange[i] * 0.001f;
  m->last_link_to_tcp.position[2] += tool_mm * 0.001f;
}

bool motion_joints(const kin_model_t *m, const float deg[6], float q[6]) {
  for (int j = 0; j < 6; ++j) {
    q[j] = deg[j] * RAD_PER_DEG;
    if (!isfinite(q[j]) || q[j] < m->joints[j].minimum ||
        q[j] > m->joints[j].maximum)
      return false;
  }
  return true;
}

void motion_fk(const kin_model_t *m, const float q[6], float pose[6]) {
  kin_transform_t t;
  kin_forward(m, q, &t);
  const float *r = t.rotation;
  for (int i = 0; i < 3; ++i)
    pose[i] = 1000 * t.position[i];
  float c = hypotf(r[0], r[3]);
  pose[3] = c > 1e-6f ? atan2f(r[7], r[8]) / RAD_PER_DEG : 0;
  pose[4] = atan2f(-r[6], c) / RAD_PER_DEG;
  pose[5] =
      (c > 1e-6f ? atan2f(r[3], r[0]) : atan2f(-r[1], r[4])) / RAD_PER_DEG;
}

static bool pose_transform(const float pose[6], kin_transform_t *t) {
  float xyz[3], rpy[3];
  for (int i = 0; i < 3; ++i) {
    if (!isfinite(pose[i]) || !isfinite(pose[i + 3]))
      return false;
    xyz[i] = pose[i] * 0.001f;
    rpy[i] = pose[i + 3] * RAD_PER_DEG;
  }
  kin_transform_from_xyz_rpy(t, xyz, rpy);
  return true;
}

static bool in_limits(const kin_model_t *m, const float q[6]) {
  for (int i = 0; i < 6; ++i)
    if (!(q[i] >= m->joints[i].minimum && q[i] <= m->joints[i].maximum))
      return false;
  return true;
}

static bool solve(const kin_model_t *m, const kin_transform_t *t,
                  const float seed[6], float q[6]) {
  kin_ik_workspace_t work;
  kin_ik_options_t options = kin_ik_default_options();
  options.position_tolerance_m = 0.00001f;
  options.orientation_tolerance_rad = 0.00005f;
  options.minimum_cost_improvement = 1e-15f;
  return kin_inverse(m, t, seed, &options, &work, q).status == KIN_STATUS_OK &&
         in_limits(m, q);
}

// R = A B^T for row-major rotation matrices.
static void relative_rotation(const float a[9], const float b[9], float r[9]) {
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      r[3 * i + j] = a[3 * i] * b[3 * j] + a[3 * i + 1] * b[3 * j + 1] +
                     a[3 * i + 2] * b[3 * j + 2];
}

// Remove the entire TCP transform before estimating the wrist center. Only
// this estimate ignores the 0.02 mm transverse offset of the M6 wrist.
static void wrist(const kin_model_t *m, const kin_transform_t *tcp,
                  kin_transform_t *w) {
  const kin_transform_t *tool = &m->last_link_to_tcp;
  relative_rotation(tcp->rotation, tool->rotation, w->rotation);
  float z6 = m->joints[5].parent_to_joint_zero.position[2];
  for (int i = 0; i < 3; ++i) {
    const float *r = w->rotation + 3 * i;
    w->position[i] = tcp->position[i] - r[0] * tool->position[0] -
                     r[1] * tool->position[1] - r[2] * (z6 + tool->position[2]);
  }
  w->position[2] -= m->joints[0].parent_to_joint_zero.position[2] +
                    m->joints[1].parent_to_joint_zero.position[2];
}

static float joint_distance2(const float a[6], const float b[6]) {
  float d2 = 0;
  for (int i = 0; i < 6; ++i) {
    float d = a[i] - b[i];
    d2 += d * d;
  }
  return d2;
}

// A seed and a geometric branch can converge to the same root. Keep the
// nearer representative of solutions within 0.2 degrees of one another.
static unsigned insert_solution(float qs[8][6], unsigned n, const float seed[6],
                                const float q[6]) {
  const float tolerance = 0.2f * RAD_PER_DEG;
  float d2 = joint_distance2(q, seed);
  unsigned slot = 0;
  while (slot < n && joint_distance2(qs[slot], q) > tolerance * tolerance)
    ++slot;
  if (slot == 8)
    slot = 7;
  if (slot < n && d2 >= joint_distance2(qs[slot], seed))
    return n;
  if (slot == n)
    ++n;
  while (slot && d2 < joint_distance2(qs[slot - 1], seed)) {
    memcpy(qs[slot], qs[slot - 1], sizeof(qs[0]));
    --slot;
  }
  memcpy(qs[slot], q, sizeof(qs[0]));
  return n;
}

// Enumerate shoulder, elbow and wrist signs. Refine every guess with the
// measured link offsets and full tool geometry under the joint limits.
static unsigned branches(const kin_model_t *m, const kin_transform_t *t,
                         const float seed[6], float qs[8][6], unsigned n) {
  kin_transform_t center;
  wrist(m, t, &center);
  const float *r = center.rotation;
  const kin_joint_t *j = m->joints;
  float x = center.position[0], y = center.position[1], h = center.position[2];
  float l1 = j[2].parent_to_joint_zero.position[2];
  float l2 = j[3].parent_to_joint_zero.position[2] +
             j[4].parent_to_joint_zero.position[2];
  float radius = hypotf(x, y);
  float cosine = (radius * radius + h * h - l1 * l1 - l2 * l2) / (2 * l1 * l2);
  float elbow = acosf(fminf(1, fmaxf(-1, cosine)));
  for (int side = -1; side <= 1; side += 2) {
    float base = radius < 0.000001f ? seed[0] : atan2f(side * y, side * x);
    // On the base axis with a straight elbow, the residual lateral
    // displacement can come entirely from the two opposing wrist offsets.
    if (radius > 0.000001f && radius < 0.00005f && elbow < 0.002f)
      base = atan2f(side * x, -side * y);
    float c = cosf(base), s = sinf(base);
    for (int bend = -1; bend <= 1; bend += 2) {
      float e = elbow * bend;
      float shoulder =
          atan2f(l2 * sinf(e), l1 + l2 * cosf(e)) - atan2f(side * radius, h);
      float u = cosf(e - shoulder), v = sinf(e - shoulder);
      // W = Ry(shoulder-e) Rz(-base) R = Rz(J4) Ry(J5) Rz(J6)
      float w[9];
      for (int k = 0; k < 3; k++) {
        float a = c * r[k] + s * r[3 + k];
        w[k] = u * a - v * r[6 + k];
        w[3 + k] = -s * r[k] + c * r[3 + k];
        w[6 + k] = v * a + u * r[6 + k];
      }
      float tilt = hypotf(w[2], w[5]);
      for (int flip = -1; flip <= 1; flip += 2) {
        // At J5 = 0 the orientation only fixes J4 + J6. Try the seed
        // and a folded wrist, letting the measured offset disambiguate.
        float roll, spin;
        if (tilt < 1e-3f) {
          roll = flip < 0 ? seed[3] : 180 * RAD_PER_DEG;
          spin = remainderf(atan2f(w[3], w[0]) - roll, 360 * RAD_PER_DEG);
        } else {
          roll = atan2f(flip * w[5], flip * w[2]);
          spin = atan2f(flip * w[7], -flip * w[6]);
        }
        float guess[] = {base, shoulder, e, roll, flip * atan2f(tilt, w[8]),
                         spin};
        float result[6];
        if (solve(m, t, guess, result))
          n = insert_solution(qs, n, seed, result);
      }
    }
  }
  return n;
}

unsigned motion_solutions(const kin_model_t *m, const float pose[6],
                          const float seed[6], float qs[8][6]) {
  kin_transform_t t;
  if (!pose_transform(pose, &t) || !in_limits(m, seed))
    return 0;
  unsigned n = solve(m, &t, seed, qs[0]) ? 1 : 0;
  return branches(m, &t, seed, qs, n);
}

bool motion_ik(const kin_model_t *m, const float pose[6], const float seed[6],
               float q[6]) {
  float qs[8][6];
  if (!motion_solutions(m, pose, seed, qs))
    return false;
  memcpy(q, qs[0], sizeof(qs[0]));
  return true;
}

// Principal axis-angle of R_end * R_start^T. At a half-turn the skew
// part vanishes, so recover the axis from the largest diagonal of uu^T.
static float shortest_rotation(const float start[9], const float end[9],
                               float axis[3]) {
  float r[9];
  relative_rotation(end, start, r);
  float v[] = {r[7] - r[5], r[2] - r[6], r[3] - r[1]};
  float sine = 0.5f * sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
  float cosine = 0.5f * (r[0] + r[4] + r[8] - 1);
  if (cosine < -0.5f) {
    int i = r[0] > r[4] ? 0 : 1;
    if (r[8] > r[4 * i])
      i = 2;
    float scale = 1 - cosine;
    axis[i] = sqrtf((r[4 * i] - cosine) / scale);
    if (v[i] < 0)
      axis[i] = -axis[i];
    for (int j = 0; j < 3; ++j)
      if (j != i)
        axis[j] = (r[3 * i + j] + r[3 * j + i]) / (2 * scale * axis[i]);
  } else if (sine > 1e-7f) {
    for (int i = 0; i < 3; ++i)
      axis[i] = v[i] / (2 * sine);
  } else {
    return 0;
  }
  return atan2f(sine, cosine);
}

// Apply Rodrigues' formula to each column of the initial TCP orientation.
static void rotate(const float r[9], const float axis[3], float angle,
                   float out[9]) {
  float c = cosf(angle), s = sinf(angle);
  for (int i = 0; i < 3; ++i) {
    float x = r[i], y = r[i + 3], z = r[i + 6];
    float d = (1 - c) * (axis[0] * x + axis[1] * y + axis[2] * z);
    out[i] = c * x + s * (axis[1] * z - axis[2] * y) + axis[0] * d;
    out[i + 3] = c * y + s * (axis[2] * x - axis[0] * z) + axis[1] * d;
    out[i + 6] = c * z + s * (axis[0] * y - axis[1] * x) + axis[2] * d;
  }
}

static bool continuous(const float a[6], const float b[6]) {
  for (int i = 0; i < 6; ++i)
    if (fabsf(a[i] - b[i]) > 0.12f)
      return false;
  return true;
}

static bool line_step(const kin_model_t *m, const kin_transform_t *t,
                      const float prev[6], float q[6], bool *coarse) {
  bool direct = solve(m, t, prev, q);
  if (direct && continuous(prev, q))
    return true;
  float qs[8][6];
  unsigned n = branches(m, t, prev, qs, 0);
  for (unsigned i = 0; i < n; ++i) {
    if (continuous(prev, qs[i])) {
      memcpy(q, qs[i], sizeof(qs[i]));
      return true;
    }
  }
  // Only retry a reachable knot rejected by the joint continuity bound.
  // No solution at this point is not a reason to skip it.
  *coarse = direct || n > 0;
  return false;
}

static bool plan_line(const kin_model_t *m, m6_path *p, const float pose[],
                      bool change_rotation) {
  kin_transform_t start, end;
  if (!in_limits(m, p->q[0]) ||
      kin_forward(m, p->q[0], &start) != KIN_STATUS_OK)
    return false;
  float axis[3], angle = 0;
  if (change_rotation) {
    if (!pose_transform(pose, &end))
      return false;
    angle = shortest_rotation(start.rotation, end.rotation, axis);
  } else {
    end = start;
    for (int i = 0; i < 3; ++i)
      end.position[i] = pose[i] * 0.001f;
  }
  float delta[3], d2 = 0;
  for (int i = 0; i < 3; ++i) {
    delta[i] = end.position[i] - start.position[i];
    d2 += delta[i] * delta[i];
  }
  if (!isfinite(d2) || !isfinite(angle))
    return false;

  // At full extension elbow angle grows with sqrt(retraction). Quadratic
  // spacing bounds the first/last step. Allow for its increased peak slope
  // when sizing the mesh for <= 2 mm and <= 3 degrees at every step.
  kin_transform_t center;
  wrist(m, &end, &center);
  float wrist2 = 0;
  for (int i = 0; i < 3; ++i)
    wrist2 += center.position[i] * center.position[i];
  const kin_joint_t *j = m->joints;
  float reach = j[2].parent_to_joint_zero.position[2] +
                j[3].parent_to_joint_zero.position[2] +
                j[4].parent_to_joint_zero.position[2];
  bool straight = fabsf(p->q[0][2]) < 0.12f;
  bool extends = sqrtf(wrist2) >= reach - 0.001f;
  float length = sqrtf(d2);
  float steps = fmaxf(length / 0.002f, angle / (2 * RAD_PER_DEG));
  if (straight || extends)
    steps = fmaxf(fmaxf(length / 0.001f, sqrtf(length / 0.0002f)),
                  angle / (1.5f * RAD_PER_DEG));
  if (steps > M6_SEGMENTS)
    return false;
  unsigned n = (unsigned)fmaxf(1, ceilf(steps));
  // A half-turn has two equally short arcs. If a joint limit blocks the
  // first one, preflight the opposite direction from the same initial state.
  bool half_turn = fabsf(angle - 180 * RAD_PER_DEG) < 1e-6f;
  // Close to extension a small TCP step can demand a large elbow step.
  // Keep the original knots when doubling, and re-solve from the original
  // seed. Limit the MCU to one midpoint pass per direction that failed
  // continuity, even near a singular pose.
  const unsigned initial_n = n;
  unsigned candidates = half_turn ? 3U : 1U;
  for (;;) {
    unsigned refine = 0;
    for (unsigned bit = 1; bit <= 2; bit <<= 1) {
      if (!(candidates & bit))
        continue;
      float direction = bit == 1 ? 1.0f : -1.0f;
      bool coarse = false;
      unsigned k;
      for (k = 1; k <= n; ++k) {
        kin_transform_t t = end;
        if (k < n) {
          float f = (float)k / n;
          if (straight && extends)
            f = f * f * (3 - 2 * f);
          else if (straight)
            f *= f;
          else if (extends)
            f *= 2 - f;
          for (int i = 0; i < 3; ++i)
            t.position[i] = start.position[i] + delta[i] * f;
          if (angle > 0)
            rotate(start.rotation, axis, direction * angle * f, t.rotation);
        }
        if (!line_step(m, &t, p->q[k - 1], p->q[k], &coarse))
          break;
      }
      if (k > n) {
        p->n = n;
        return true;
      }
      if (coarse)
        refine |= bit;
    }
    if (!refine || n != initial_n || n > M6_SEGMENTS / 2)
      return false;
    candidates = refine;
    n *= 2;
  }
}

bool motion_line(const kin_model_t *m, m6_path *p, const float xyz_mm[3]) {
  return plan_line(m, p, xyz_mm, false);
}

bool motion_line_pose(const kin_model_t *m, m6_path *p, const float pose[6]) {
  return plan_line(m, p, pose, true);
}

// Monotone cubic Hermite splines through IK knots. Slopes are in rad/knot.
static float slope(const m6_path *p, unsigned k, int j) {
  if (k == 0)
    return p->q[1][j] - p->q[0][j];
  float a = p->q[k][j] - p->q[k - 1][j];
  if (k == p->n)
    return a;
  float b = p->q[k + 1][j] - p->q[k][j];
  return a * b > 0 ? 2 * a * b / (a + b) : 0;
}

float motion_min_time(const m6_path *p) {
  float seconds = 0.1f;
  for (int j = 0; j < 6; ++j) {
    float v = 0, a = 0;
    for (unsigned k = 0; k < p->n; ++k) {
      // Derivative control points in quadratic Bezier form.
      float d0 = slope(p, k, j), d2 = slope(p, k + 1, j);
      float d1 = 3 * (p->q[k + 1][j] - p->q[k][j]) - d0 - d2;
      v = fmaxf(v, fmaxf(fabsf(d1), fmaxf(fabsf(d0), fabsf(d2))));
      a = fmaxf(a, 2 * fmaxf(fabsf(d1 - d0), fabsf(d2 - d1)));
    }
    // Bound the composed derivatives using max |smoothstep'| and
    // |smoothstep''|.
    v *= p->n;
    a *= p->n * p->n;
    float vmax = j < 3 ? 0.35f : 0.5f, amax = j < 3 ? 0.5f : 1.0f;
    seconds = fmaxf(seconds, 1.875f * v / vmax);
    seconds = fmaxf(seconds, sqrtf((a * 1.875f * 1.875f + 5.774f * v) / amax));
  }
  return seconds;
}

void motion_sample(const m6_path *p, float time, float target[6]) {
  float u = fminf(1, time / p->duration);
  float x = u * u * u * (10 + u * (-15 + 6 * u)) * p->n;
  if (x >= p->n || u >= 1) {
    memcpy(target, p->q[p->n], sizeof(p->q[0]));
    return;
  }
  unsigned k = (unsigned)x;
  motion_sample_segment(p, k, x - k, target);
}

void motion_sample_segment(const m6_path *p, unsigned k, float f,
                           float target[6]) {
  for (int j = 0; j < 6; ++j) {
    float a = p->q[k][j], d = p->q[k + 1][j] - a;
    target[j] =
        a + f * f * (3 - 2 * f) * d +
        f * (1 - f) * ((1 - f) * slope(p, k, j) - f * slope(p, k + 1, j));
  }
}
