/* SPDX-License-Identifier: Apache-2.0 */
#ifndef M6_LIFT_CONTROL_H
#define M6_LIFT_CONTROL_H

#include "motion.h"
#include <stdint.h>

/* Bus-independent trajectory supervisor. The caller owns the clock, drive
 * power transitions, and a separately validated braking/retention system. */
enum lift_phase {
  LIFT_LOCKED,
  LIFT_HOLD,
  LIFT_TRACK,
  LIFT_SETTLE,
  LIFT_AT_TARGET,
  LIFT_STOP_REQUIRED
};
enum lift_fault {
  LIFT_OK,
  LIFT_CONFIG,
  LIFT_PLAN,
  LIFT_PERMIT,
  LIFT_DEADLINE,
  LIFT_FEEDBACK,
  LIFT_TRACKING,
  LIFT_OVERLOAD,
  LIFT_SETTLE_TIMEOUT,
  LIFT_WORKCELL,
  LIFT_MOVE_TIMEOUT
};

typedef struct {
  float speed_rad_s[6], effort_nm[6], tracking_rad[6], settle_rad[6];
  float still_rad_s[6];
  uint32_t stable_cycles, settle_timeout_cycles;
} lift_limits;

typedef struct {
  uint64_t now_us, response_us[6], permit_until_us;
  uint32_t timeout_ticks[6];
  uint32_t epoch;
  float q_rad[6], velocity_rad_s[6], effort_nm[6];
  bool device_ok[6], consent, cell_ok, support_ok;
} lift_feedback;

typedef struct {
  enum lift_phase phase;
  enum lift_fault fault;
  unsigned axis, steps;
  unsigned wrist_end, wrist_ready;
  bool hold_only, wrist_first;
  uint32_t epoch, ticks, stable;
  uint64_t last_us, start_us, previous_response_us[6], permit_until_us;
  uint64_t motion_deadline_us; /* Absolute, set once at the start edge. */
  float target_rad[6];
  m6_path path;
  lift_limits limits;
} lift_control;

#define M6_HOLD_MS 300U
#define M6_WRIST_LEAD_MS 4000U
#define M6_WRIST_SETTLE_MS 300U
#define M6_AXIS_STEP_MS 800U
#define M6_AXIS_STEP_DEG 0.15f
enum m6_move_kind {
  M6_LIFT,
  M6_MOVEJ,
  M6_MOVEP,
  M6_MOVEL_XYZ,
  M6_MOVEL_POSE,
  M6_HOLD, /* Fixed-duration restrained alignment test. No spatial target. */
  M6_AXIS_STEP, /* Exactly one relative joint step from the fresh alignment. */
  M6_WRIST_FIRST /* Absolute joint target, J5 first under six-axis control. */
};
typedef struct {
  enum m6_move_kind kind;
  float goal[6]; /* Absolute degrees for MOVEJ, signed relative degrees for
                    AXIS_STEP, zero for HOLD, mm and XYZ degrees for Cartesian. */
  uint32_t duration_ms;
} m6_move;

/* Return the selected joint (1..6) for a canonical one-shot service request.
 * No other axis may be present and no absolute targets are accepted. */
unsigned m6_service_axis(const m6_move *move);
/* Time for the two-stage reference from the measured pose. Zero on error. */
uint32_t m6_wrist_duration_ms(const float start_rad[6], const float goal_deg[6]);
/* Includes settling margin. Invalid trajectory durations return zero. */
uint32_t m6_move_budget_ms(uint32_t duration_ms);

bool m6_begin_move(lift_control *c, const kin_model_t *model,
                   const float start_rad[6], const lift_limits *limits,
                   const m6_move *move, uint32_t epoch);
/* POS_VEL only: build a linear joint path without the conservative MIT
 * motion_min_time law. The drives run their own trapezoid with v_des and
 * ACC/DEC, so only the per-step speed envelope and endpoint validity apply. */
bool m6_begin_move_posvel(lift_control *c, const kin_model_t *model,
                          const float start_rad[6], const lift_limits *limits,
                          const m6_move *move, uint32_t epoch);
void m6_abort_move(lift_control *c);

/* Plan once with no power transitions. Missing calibration rejects the plan.
 * A zero-initialized object is locked. No implicit restart after a fault.
 * On false, outputs are invalid. The caller must handle STOP_REQUIRED with
 * the mechanical retention/stop policy; neither holding nor dropping torque
 * unconditionally is a general safe response. */
bool lift_begin(lift_control *c, const float start_rad[6],
                const lift_limits *limits, uint32_t epoch);
bool lift_cycle(lift_control *c, const lift_feedback *in, bool start_edge,
                float target_rad[6]);

#endif
