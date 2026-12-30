/* SPDX-License-Identifier: Apache-2.0 */
#ifndef M6_SIX_AXIS_H
#define M6_SIX_AXIS_H

#include "../core/lift_codes.h"
#include "../core/lift_control.h"
#include "../core/workcell.h"
#include "dm.h"

/* Local commissioning only. The zero-initialized policy requires the
 * original external restraint. A passive envelope must be qualified for
 * loss of torque anywhere in the region, including a moving stop, for
 * this installation and empty tool. Never infer it from a quiet scan. */
enum m6_retention_mode { M6_EXTERNAL_RESTRAINT, M6_PASSIVE_RETENTION };
typedef struct {
  uint32_t epoch, tool_revision, zone_revision;
  float min_rad[6], max_rad[6], max_drift_rad[6];
  float inset_rad; /* Default model allowance. */
  bool command_bounds[6]; /* Pre-margined, inclusive limits from Flash. */
  uint32_t observe_us;
} m6_passive_envelope;

/* Each component uses output-side radians, seconds and Nm. All values come
 * from the installation, never from a move request or the MIT wire ranges. */
typedef struct {
  lift_limits limits;
  m6_workcell cell;
  float kp[6], kd[6], encoder_disagreement_rad[6];
  float max_feedforward_nm[6], max_effort_step_nm[6];
  unsigned max_temperature_c[6];
  uint32_t epoch, tool_revision, zone_revision;
  enum m6_retention_mode retention;
  /* Zero keeps MIT for older profiles. POSITION uses p_des/v_des frames and
   * lets each drive run its own position/speed/current cascades. */
  enum dm_mode control_mode;
  float posvel_speed_rad_s[6];   /* command speed cap, output-side rad/s */
  float posvel_accel_rad_s2[6];  /* drive ACC, output-side rad/s^2 */
  float posvel_decel_rad_s2[6];  /* drive |DEC|, output-side rad/s^2 */
  float posvel_arrive_rad[6];    /* endpoint window */
  /* Optional XOUT window at a fixed destination, only with independent
   * motor-position confirmation. Zero keeps the normal window. */
  float posvel_fixed_arrive_rad[6];
  /* Optional PM residual for confirming completion of a fixed command.
   * Measured once per tick. It never changes the setpoint. */
  float posvel_done_pm_rad;
  float posvel_still_rad_s[6];   /* endpoint speed window */
  /* Optional drive-loop override written during POS_VEL alignment. */
  bool posvel_gain_override;
  bool posvel_fixed_target; /* disable XOUT trim, retain watchdog refresh */
  float posvel_deta[6];   /* speed-loop damping, 1..30 */
  float posvel_v_bw[6];   /* speed-loop filter bandwidth, (0,500] Hz */
  float posvel_kp_apr[6]; /* position-loop Kp */
  float posvel_ki_apr[6]; /* position-loop Ki */
  m6_passive_envelope passive;
} m6_commissioning;

static inline enum dm_mode m6_commissioning_mode(const m6_commissioning *p)
{
  return p && p->control_mode ? p->control_mode : DM_MIT;
}

/* support_ok is the actual fixture input. It stays false on a passive site. */
bool m6_retention_valid(const m6_commissioning *p, bool support_ok);

typedef struct {
  struct m6_dm_axis axis;
  struct m6_dm_sample sample;
  float output_rad; /* signed, unwrapped XOUT in the model frame */
  float pm_rad;     /* fresh control coordinate at initial alignment */
  float ratio;
  uint64_t received_us;
} m6_axis_input;

typedef struct {
  m6_axis_input joint[6];
  uint32_t epoch, tool_revision, zone_revision;
  uint64_t now_us, permit_until_us;
  /* Mandatory for powered exchanges only. Absolute stop time for this
   * worker tick, including site sampling, feedforward and all CAN waits.
   * Never renew a permit from this value or carry it into the next tick. */
  uint64_t cycle_deadline_us;
  bool consent, cell_ok, support_ok;
} m6_cycle_input;

typedef struct {
  lift_control motion;
  m6_commissioning calibration;
  kin_model_t model;
  float pm0[6], previous_ref[6], previous_ff[6], previous_encoded_ff[6];
  float posvel_speed[6]; /* p_des v_des v command for the active move */
  float posvel_goal_pm[6]; /* Drive targets, separate from the feedback anchor. */
  unsigned posvel_held_mask; /* Unchanged axes across a powered retarget. */
  struct m6_dm_frame posvel_frames[6]; /* Immutable after the start edge. */
  unsigned limit_axis; /* 1..6 only for an actual XOUT limit trip. */
  float limit_q_rad;
  float posvel_trim[6];  /* slow model-direction trim for output backlash */
  float posvel_qvel[6];  /* XOUT-derived output speed for hold judgement */
  unsigned posvel_stall[6];
  float last_output_rad[6]; /* Anchor the entire power-off transition. */
  uint64_t prepared_us, prepare_deadline_us;
  bool fixed_lift;
  bool recovering; /* POS_VEL return from an observed out-of-range pose. */
  m6_lift_table codes; /* Static-lifetime storage, never on the worker stack. */
} m6_group;

/* Calculate a single plan while all drives are confirmed disabled.
 * This function and m6_group_tick have no transport, enable or retry path.
 * A separate system must handle the power transition and mechanical retention.
 */
bool m6_group_plan(m6_group *g, const m6_commissioning *p,
                   const kin_model_t *tool_model, const m6_move *move,
                   const m6_cycle_input *alignment);

/* Inputs must come from the same cycle. Builds all six frames privately.
 * On false no frame is valid, discard past commands and handle the stop. */
bool m6_group_tick(m6_group *g, const m6_cycle_input *in, bool start_edge,
                   const float feedforward_nm[6], struct m6_dm_frame frames[6]);
/* POS_VEL only: while a powered group is holding at its target, validate a
 * new joint target from the last output pose and arm it for the next start
 * edge without dropping power. */
bool m6_group_replan_posvel(m6_group *g, const m6_move *move,
                            const m6_cycle_input *snapshot, uint64_t now_us);
unsigned m6_group_debug_code(void);
unsigned m6_fresh_debug_code(void);
unsigned m6_replan_debug_code(void);
#endif
