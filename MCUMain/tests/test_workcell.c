/* SPDX-License-Identifier: Apache-2.0 */
#include "tool.h"
#include "workcell.h"
#include "../firmware/src/station.h"
#include <assert.h>
#include <math.h>

static void desk_ceiling(void) {
  // Disabled measured start and configured home. Include full passive drift,
  // tracking error and quantization, exactly as in the alignment check.
  const float start[6] = {-91.5975f, 4.97437f, 10.19451f, 12.2038f, 65.2375f, -83.34524f};
  const float home[6] = {-91.89492f, 58.74285f, 74.65324f, -2.27389f, 69.46178f, -83.08146f};
  const float err[6] = {.0702f, .0702f, .0702f, .1602f, .2202f, .1202f};
  kin_model_t m;
  motion_model(&m, 0);
  m6_path p = {.n = 1};
  assert(motion_joints(&m, start, p.q[0]));
  assert(motion_joints(&m, home, p.q[1]));
  m6_workcell w = trip_cell;
  assert(m6_path_in_cell(&w, &m, &p, err));
  // An actual obstruction must still reject this route, and so must a
  // ceiling below the current arm, a tighter side wall and a raised floor.
  w.bounds.max[2] = 350;
  assert(!m6_path_in_cell(&w, &m, &p, err));
  w = trip_cell;
  w.keepouts[0] = (m6_box){{5, -107, 352}, {25, -80, 374}};
  assert(!m6_path_in_cell(&w, &m, &p, err));
  w = trip_cell;
  w.bounds.min[1] = -120;
  assert(!m6_path_in_cell(&w, &m, &p, err));
  w = trip_cell;
  w.bounds.min[2] = 70;
  assert(!m6_path_in_cell(&w, &m, &p, err));
  // A tall tool and a nonzero tool radius enter the ceiling at zero pose.
  w = trip_cell;
  motion_model(&m, 80);
  w.tool_radius_mm = 3;
  p = (m6_path){.n = 1};
  assert(!m6_path_in_cell(&w, &m, &p, err));
}

int main(void) {
  desk_ceiling();
  kin_model_t model;
  motion_model(&model, 0);
  m6_workcell w = {.bounds = {{-500, -500, -100}, {500, 500, 500}}};
  m6_path p = {.n = 1};
  float err[6] = {0};
  assert(!m6_pose_in_cell(&(m6_workcell){0}, &model, p.q[0]));
  assert(m6_pose_in_cell(&w, &model, p.q[0]));
  assert(m6_path_in_cell(&w, &model, &p, err));
  // A latch mounted on the opposite side can enter the ring even if the
  // rendered mesh at q6=0 does not reach this box. No wrist motion required.
  w.count = 1;
  w.keepouts[0] = (m6_box){{-37, -1, 421}, {-36, 1, 422}};
  assert(!m6_pose_in_cell(&w, &model, p.q[0]));
  w.keepouts[0] = (m6_box){{-40, -1, 421}, {-39, 1, 422}};
  assert(m6_pose_in_cell(&w, &model, p.q[0]));
  w.count = 0;
  // Flange at z=427.68 mm at zero. Both endpoints clear this obstacle.
  p.q[0][1] = -45 * RAD_PER_DEG;
  p.q[1][1] = 45 * RAD_PER_DEG;
  assert(m6_path_in_cell(&w, &model, &p, err));
  w.count = 1;
  w.keepouts[0] = (m6_box){{-2, -2, 425}, {2, 2, 428}};
  assert(m6_pose_in_cell(&w, &model, p.q[0]));
  assert(m6_pose_in_cell(&w, &model, p.q[1]));
  assert(!m6_path_in_cell(&w, &model, &p, err));
  // An offset tool sweeps a different volume, including the radius.
  p = (m6_path){.n = 1};
  w.keepouts[0] = (m6_box){{33, -2, 485}, {34, 2, 487}};
  assert(m6_path_in_cell(&w, &model, &p, err));
  m6_tool t = {.tcp = {30, 0, 60, 0, 30, -20}};
  m6_tool_model(&model, &t);
  assert(!m6_path_in_cell(&w, &model, &p, err));
  w.tool_radius_mm = 2;
  assert(m6_path_in_cell(&w, &model, &p, err));
  w.tool_radius_mm = 4;
  assert(!m6_path_in_cell(&w, &model, &p, err));
  w.tool_radius_mm = 2;
  err[1] = 0.01f;
  assert(!m6_path_in_cell(&w, &model, &p, err));
  err[1] = 0;
  w.margin_mm = 2;
  assert(!m6_path_in_cell(&w, &model, &p, err));
  w.margin_mm = 0;
  w.count = 0;
  motion_model(&model, 80);
  assert(!m6_path_in_cell(&w, &model, &p, err)); // Above test ceiling.
  w.bounds.max[2] = 520;
  assert(m6_path_in_cell(&w, &model, &p, err));
  motion_model(&model, 80.001f);
  assert(!m6_path_in_cell(&w, &model, &p, err));
  motion_model(&model, 0);
  p.q[0][1] = NAN;
  assert(!m6_path_in_cell(&w, &model, &p, err));
  p.q[0][1] = 0;
  w.count = M6_MAX_OBSTACLES + 1;
  assert(!m6_pose_in_cell(&w, &model, p.q[0]));
  w.count = 0;
  w.bounds.max[2] = 380;
  assert(!m6_pose_in_cell(&w, &model, p.q[0]));
  w.bounds.max[2] = 500;
  model.joints[2].axis[1] = -1;
  assert(!m6_pose_in_cell(&w, &model, p.q[0]));
  return 0;
}
