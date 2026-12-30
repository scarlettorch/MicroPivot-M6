#ifndef M6_MOTION_H
#define M6_MOTION_H
#include "arm_kinematics.h"
#include <stdbool.h>

#define RAD_PER_DEG 0.017453292519943295f
#define M6_SEGMENTS 128
typedef struct {
  unsigned n;
  float q[M6_SEGMENTS + 1][6];
  float duration;
} m6_path;

void motion_model(kin_model_t *model, float tool_mm);
bool motion_joints(const kin_model_t *model, const float deg[6], float q[6]);
void motion_fk(const kin_model_t *model, const float q[6], float pose[6]);
// Poses are mm and fixed XYZ angles in degrees. Joint vectors are radians.
// Up to eight distinct in-limit solutions, nearest to the seed first.
unsigned motion_solutions(const kin_model_t *model, const float pose[6],
                          const float seed[6], float qs[8][6]);
bool motion_ik(const kin_model_t *model, const float pose[6],
               const float seed[6], float q[6]);
// Both start at path->q[0]. motion_line holds orientation, motion_line_pose
// interpolates the shortest rotation with the same progress as translation.
bool motion_line(const kin_model_t *model, m6_path *path,
                 const float xyz_mm[3]);
bool motion_line_pose(const kin_model_t *model, m6_path *path,
                      const float pose[6]);
float motion_min_time(const m6_path *path);
// Evaluate the Hermite segment k < path->n at a local fraction 0 <= f < 1.
void motion_sample_segment(const m6_path *path, unsigned k, float f,
                           float target[6]);
void motion_sample(const m6_path *path, float time, float target[6]);
#endif
