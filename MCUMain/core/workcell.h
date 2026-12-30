/* SPDX-License-Identifier: Apache-2.0 */
#ifndef M6_WORKCELL_H
#define M6_WORKCELL_H
#include "motion.h"

#define M6_MAX_OBSTACLES 16
typedef struct {
  float min[3], max[3];
} m6_box;

/* Millimetres in the base frame. Unset bounds are invalid. */
typedef struct {
  m6_box bounds, keepouts[M6_MAX_OBSTACLES];
  unsigned count;
  float margin_mm, tool_radius_mm;
} m6_workcell;

/* Conservative geometric rejection, including bounded per-joint deviations.
 * No model of self-contact, cable motion or contact/load transfer. */
bool m6_path_in_cell(const m6_workcell *cell, const kin_model_t *model,
                     const m6_path *path, const float error_rad[6]);
bool m6_pose_in_cell(const m6_workcell *cell, const kin_model_t *model,
                     const float q[6]);
/* Geometry-only variants for POS_VEL recovery from an already sagged pose
 * outside the configured joint range. The caller owns the joint-envelope
 * check and must only allow monotonic return toward an in-range target. */
bool m6_path_geometry_in_cell(const m6_workcell *cell, const kin_model_t *model,
                              const m6_path *path, const float error_rad[6]);
bool m6_pose_geometry_in_cell(const m6_workcell *cell, const kin_model_t *model,
                              const float q[6]);
/* Host preflight of one bare-arm MOVEJ, using the same geometry as H723.
 * Input readings are degrees. A measured start can be outside the model
 * only when the caller has selected and checked inward recovery. */
bool m6_bare_segment(const m6_workcell *cell, const float start_deg[6],
                     const float goal_deg[6], const float error_rad[6],
                     bool recovery);
/* Recovery-only: same swept geometry with the floor bound lowered by the
 * requested amount. Keepouts, side walls and the ceiling stay unchanged. */
bool m6_path_recovery_in_cell(const m6_workcell *cell, const kin_model_t *model,
                              const m6_path *path, const float error_rad[6],
                              float floor_margin_mm);
bool m6_pose_recovery_in_cell(const m6_workcell *cell, const kin_model_t *model,
                              const float q[6], float floor_margin_mm);
#endif
