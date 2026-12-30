/* SPDX-License-Identifier: Apache-2.0 */
#include "damiao_protocol.h"
#include "lift_audit.h"
#include "motion.h"
#include <assert.h>
#include <math.h>
#include <string.h>

/* Independent reference including the real MIT wire codec in host tests only.
 */
int main(void) {
  float q[] = {0.83757f, -46.87246f, 75.85044f,
               2.64781f, 58.86656f,  -55.61851f};
  float pm[] = {0.01383f, -0.81451f, 1.31560f, 0.04904f, -1.03947f, -0.972f};
  int sign[] = {1, 1, 1, 1, -1, 1};
  float range[] = {12.5f, 12.5f, 12.5f, 12.5f, 12.5f, 12.5f};
  m6_lift_report r;
  assert(!m6_lift_audit(q, pm, sign, range, &r));
  assert(r.samples == 601);
  assert(r.delta_deg[1] > 1.55f && r.delta_deg[1] < 1.57f);
  assert(r.delta_deg[4] > 1.62f && r.delta_deg[4] < 1.64f);
  assert(r.pm_delta_deg[4] == -r.delta_deg[4]);
  assert(r.peak_deg_s[4] > 0.9f && r.peak_deg_s[4] < 1.2f);
  kin_model_t model;
  motion_model(&model, 0);
  m6_path path = {.duration = 3};
  float start[6], goal[6], prev_z, min_z = 0, backstep = 0, max_xy = 0;
  assert(motion_joints(&model, q, path.q[0]));
  motion_fk(&model, path.q[0], start);
  prev_z = start[2];
  memcpy(goal, start, sizeof(goal));
  goal[2] += 5;
  assert(motion_line(&model, &path, goal));
  for (int ms = 0; ms <= 3000; ms += 5) {
    float sample[6], tcp[6];
    motion_sample(&path, ms / 1000.0f, sample);
    for (int i = 0; i < 6; ++i) {
      struct dm_limits limits = {range[i], i < 3 ? 10 : 30, i < 3 ? 28 : 10};
      struct dm_setpoint sp = {
          .position = pm[i] + sign[i] * (sample[i] - path.q[0][i])};
      uint8_t data[8], reply[8] = {i + 1};
      assert(dm_pack_setpoint(DM_MIT, &limits, &sp, data) == 8);
      memcpy(&reply[1], data, 2);
      struct dm_feedback fb;
      assert(!dm_unpack_feedback(reply, 8, i + 1, &limits, &fb));
      sample[i] = path.q[0][i] + sign[i] * (fb.position - pm[i]);
    }
    motion_fk(&model, sample, tcp);
    max_xy = fmaxf(max_xy, hypotf(tcp[0] - start[0], tcp[1] - start[1]));
    backstep = fmaxf(backstep, prev_z - tcp[2]);
    min_z = fminf(min_z, tcp[2] - start[2]);
    prev_z = tcp[2];
  }
  assert(r.max_xy_mm == max_xy && r.min_dz_mm == min_z);
  assert(r.max_backstep_mm == backstep && r.end_dz_mm == prev_z - start[2]);

  m6_lift_report saved = r;
  sign[4] = 1;
  assert(m6_lift_audit(q, pm, sign, range, &r));
  sign[4] = -1;
  pm[1] = 12.49f;
  assert(!strcmp(m6_lift_audit(q, pm, sign, range, &r), "pm_range"));
  pm[1] = NAN;
  assert(m6_lift_audit(q, pm, sign, range, &r));
  pm[1] = 0;
  range[1] = 20;
  assert(m6_lift_audit(q, pm, sign, range, &r));
  range[1] = 12.5f;
  q[4] = 92;
  assert(m6_lift_audit(q, pm, sign, range, &r));
  assert(!memcmp(&r, &saved, sizeof(r)));
  return 0;
}
