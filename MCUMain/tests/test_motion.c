/* SPDX-License-Identifier: Apache-2.0 */
#include "../core/motion.h"
#include <assert.h>
#include <math.h>
#include <string.h>

static const float sample_deg[] = {20, -25, 35, 10, -30, 15};

static void offset_tool(kin_model_t *m) {
  motion_model(m, 40);
  float xyz[] = {0.048f, -0.020f, m->last_link_to_tcp.position[2]};
  float rpy[] = {0.3f, 0.4f, 1.8f};
  kin_transform_from_xyz_rpy(&m->last_link_to_tcp, xyz, rpy);
}

static float distance(const float *a, const float *b, unsigned n) {
  float d2 = 0;
  for (unsigned i = 0; i < n; ++i) {
    float d = a[i] - b[i];
    d2 += d * d;
  }
  return sqrtf(d2);
}

static kin_transform_t forward(const kin_model_t *m, const float q[6]) {
  kin_transform_t t;
  for (int i = 0; i < 6; ++i) {
    assert(q[i] >= m->joints[i].minimum);
    assert(q[i] <= m->joints[i].maximum);
  }
  assert(kin_forward(m, q, &t) == KIN_STATUS_OK);
  return t;
}

static void test_solutions(void) {
  kin_model_t m;
  offset_tool(&m);
  float q[6], pose[6], qs[8][6], seed[6] = {0};
  assert(motion_joints(&m, sample_deg, q));
  motion_fk(&m, q, pose);
  kin_transform_t desired = forward(&m, q);
  unsigned n = motion_solutions(&m, pose, seed, qs);
  assert(n == 8);
  for (unsigned i = 0; i < n; ++i) {
    kin_transform_t t = forward(&m, qs[i]);
    assert(distance(t.position, desired.position, 3) < 0.000011f);
    assert(distance(t.rotation, desired.rotation, 9) < 0.00008f);
    if (i)
      assert(distance(seed, qs[i - 1], 6) <= distance(seed, qs[i], 6));
    for (unsigned j = 0; j < i; ++j)
      assert(distance(qs[i], qs[j], 6) > 0.2f * RAD_PER_DEG);
  }
  assert(motion_ik(&m, pose, seed, q));
  assert(distance(q, qs[0], 6) < 1e-6f);
  memcpy(seed, qs[n - 1], sizeof(seed));
  assert(motion_solutions(&m, pose, seed, qs) == 8);
  assert(distance(seed, qs[0], 6) < 1e-6f);

  pose[2] = 1000;
  assert(motion_solutions(&m, pose, seed, qs) == 0);
  pose[2] = NAN;
  assert(!motion_ik(&m, pose, seed, q));
}

static void test_combined_motion(void) {
  kin_model_t m;
  offset_tool(&m);
  m6_path path = {0};
  float goal_deg[] = {20, -25, 35, 10, -30, 145};
  float goal[6], pose[6];
  assert(motion_joints(&m, sample_deg, path.q[0]));
  assert(motion_joints(&m, goal_deg, goal));
  motion_fk(&m, goal, pose);
  assert(motion_line_pose(&m, &path, pose));
  assert(path.n >= 65 && path.n <= M6_SEGMENTS);
  kin_transform_t start = forward(&m, path.q[0]), end = forward(&m, goal);
  for (unsigned k = 1; k <= path.n; ++k) {
    for (int j = 0; j < 6; ++j)
      assert(fabsf(path.q[k][j] - path.q[k - 1][j]) <= 0.12f);
    float f = (float)k / path.n;
    float q[6];
    memcpy(q, path.q[0], sizeof(q));
    q[5] += f * (goal[5] - q[5]);
    // J6 alone follows the same rotational arc, but its offset TCP traces
    // a circle. A Cartesian line must follow the chord instead.
    kin_transform_t expected = forward(&m, q), t = forward(&m, path.q[k]);
    for (int j = 0; j < 3; ++j)
      expected.position[j] = (1 - f) * start.position[j] + f * end.position[j];
    assert(distance(t.position, expected.position, 3) < 0.000011f);
    assert(distance(t.rotation, expected.rotation, 9) < 0.00008f);
  }
  path.duration = motion_min_time(&path);
  assert(path.duration > 0 && path.duration < 120);
  float q[6];
  motion_sample(&path, path.duration, q);
  assert(distance(q, path.q[path.n], 6) == 0);
}

static void test_shortest_turn(void) {
  kin_model_t m;
  motion_model(&m, 0);
  m6_path path = {0};
  assert(motion_joints(&m, sample_deg, path.q[0]));
  float q[6], pose[6], start[6];
  memcpy(q, path.q[0], sizeof(q));
  q[5] = path.q[0][5] = 140 * RAD_PER_DEG;
  motion_fk(&m, q, start);
  q[5] = 170 * RAD_PER_DEG;
  motion_fk(&m, q, pose);
  assert(start[5] > 160 && pose[5] < -160);
  assert(motion_line_pose(&m, &path, pose));
  path.duration = motion_min_time(&path);
  motion_sample(&path, path.duration / 2, q);
  assert(fabsf(q[5] / RAD_PER_DEG - 155) < 0.01f);

  // A half-turn must take the arc that stays inside the physical J6 range.
  for (int sign = -1; sign <= 1; sign += 2) {
    path.q[0][5] = sign * 80 * RAD_PER_DEG;
    memcpy(q, path.q[0], sizeof(q));
    q[5] = -sign * 100 * RAD_PER_DEG;
    motion_fk(&m, q, pose);
    assert(motion_line_pose(&m, &path, pose));
    assert(distance(q, path.q[path.n], 6) < 0.001f);
  }

  // The same wrap in a physical joint would exceed the continuity bound.
  q[5] = 179 * RAD_PER_DEG;
  memcpy(path.q[0], q, sizeof(q));
  q[5] = -179 * RAD_PER_DEG;
  motion_fk(&m, q, pose);
  assert(!motion_line_pose(&m, &path, pose));
  path.q[0][5] = 181 * RAD_PER_DEG;
  assert(!motion_line_pose(&m, &path, pose));
}

static void test_extension(void) {
  kin_model_t m;
  motion_model(&m, 80);
  m6_path path = {0};
  float pose[6];
  motion_fk(&m, path.q[0], pose);
  pose[5] = 180;
  assert(motion_line_pose(&m, &path, pose));
  float reached[6];
  motion_fk(&m, path.q[path.n], reached);
  assert(fabsf(fabsf(reached[5]) - 180) < 0.01f);
  assert(distance(reached, pose, 3) < 0.011f);
  pose[2] += 2;
  assert(!motion_line_pose(&m, &path, pose));
  pose[2] -= 12;
  assert(motion_line(&m, &path, pose));
  motion_fk(&m, path.q[path.n], reached);
  assert(distance(reached, pose, 3) < 0.011f);
  assert(fabsf(reached[5]) < 0.01f);
  pose[0] = NAN;
  assert(!motion_line(&m, &path, pose));
}

static void test_near_extension_pose(void) {
  // Bare quick changer, captured seed and 9 degree radial tilt from
  // docs/arm-review-20261223.json. The original three intervals required
  // an elbow step greater than 0.12 rad at the last knot.
  kin_model_t m;
  motion_model(&m, 0);
  m6_path path = {0};
  const float seed[] = {-17.26453f, -58.51136f, 34.42086f,
                        -4.40486f, 73.71613f, -54.38007f};
  const float goal[] = {220.03004f, -75.84318f, 64.61056f,
                        -172.424101f, 4.872819f, -141.584224f};
  assert(motion_joints(&m, seed, path.q[0]));
  const kin_transform_t start = forward(&m, path.q[0]);
  assert(motion_line_pose(&m, &path, goal));
  assert(path.n == 6);
  float xyz[3], rpy[3];
  for (int j = 0; j < 3; ++j) {
    xyz[j] = goal[j] * 0.001f;
    rpy[j] = goal[j + 3] * RAD_PER_DEG;
  }
  kin_transform_t end;
  kin_transform_from_xyz_rpy(&end, xyz, rpy);
  for (unsigned k = 1; k <= path.n; ++k) {
    for (int j = 0; j < 6; ++j)
      assert(fabsf(path.q[k][j] - path.q[k - 1][j]) <= 0.12f);
    float f = (float)k / path.n, expected[3];
    for (int j = 0; j < 3; ++j)
      expected[j] = (1 - f) * start.position[j] + f * end.position[j];
    kin_transform_t t = forward(&m, path.q[k]);
    assert(distance(t.position, expected, 3) < 0.000011f);
    if (k == path.n)
      assert(distance(t.rotation, end.rotation, 9) < 0.00008f);
  }
}

int main(void) {
  test_solutions();
  test_combined_motion();
  test_shortest_turn();
  test_extension();
  test_near_extension_pose();
  return 0;
}
