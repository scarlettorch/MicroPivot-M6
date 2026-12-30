/* SPDX-License-Identifier: Apache-2.0 */
#include "six_axis.h"
#include "../core/lift_audit.h"
#include "../model/m6_geometry.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define WINDOW_US (1000U * M6_LIFT_PERIOD_MS)
static volatile unsigned group_debug_code;
static volatile unsigned fresh_debug_code;
static volatile unsigned replan_debug_code;

unsigned m6_group_debug_code(void)
{
	return group_debug_code;
}

unsigned m6_fresh_debug_code(void)
{
	return fresh_debug_code;
}

unsigned m6_replan_debug_code(void)
{
	return replan_debug_code;
}

static bool fault(m6_group *g, enum lift_fault why, int axis) {
  if (g && g->motion.phase != LIFT_STOP_REQUIRED) {
    m6_abort_move(&g->motion);
    g->motion.fault = why;
    g->motion.axis = axis;
  }
  return false;
}

bool m6_retention_valid(const m6_commissioning *p, bool support_ok) {
  static const float limit[] = M6_LIMIT_DEG;
  if (!p)
    return false;
  if (p->retention == M6_EXTERNAL_RESTRAINT)
    return support_ok;
  const m6_passive_envelope *e = &p->passive;
  if (p->retention != M6_PASSIVE_RETENTION || support_ok || !e->epoch ||
      e->epoch != p->epoch || !e->tool_revision ||
      e->tool_revision != p->tool_revision || !e->zone_revision ||
      e->zone_revision != p->zone_revision ||
      e->observe_us < 2ULL * WINDOW_US * p->limits.stable_cycles ||
      !p->limits.stable_cycles || !(e->inset_rad >= 0.f && isfinite(e->inset_rad)))
    return false;
  for (int i = 0; i < 6; ++i) {
    float bound = limit[i] * RAD_PER_DEG;
    bool in_model = e->command_bounds[i]
        ? e->min_rad[i] >= -bound && e->max_rad[i] <= bound
        : e->min_rad[i] > -bound && e->max_rad[i] < bound;
    if (!(in_model && e->min_rad[i] < e->max_rad[i] && e->max_drift_rad[i] > 0 &&
          e->max_drift_rad[i] <= p->limits.settle_rad[i]))
      return false;
  }
  return true;
}

static bool permission(const m6_commissioning *p, const m6_cycle_input *in) {
  return p && in && p->epoch && p->epoch == in->epoch && p->tool_revision &&
         p->tool_revision == in->tool_revision && p->zone_revision &&
         p->zone_revision == in->zone_revision && in->consent &&
         m6_retention_valid(p, in->support_ok) && in->cell_ok && in->now_us &&
         in->permit_until_us > in->now_us;
}

static bool configuration(const m6_commissioning *p, int i) {
  // Reject gains which would encode to zero before alignment is accepted.
  bool posvel = m6_commissioning_mode(p) == DM_POSITION;
  return p->kp[i] / 500.0f * 4095.0f >= 1 && p->kp[i] <= 500 &&
         p->kd[i] / 5.0f * 4095.0f >= 1 && p->kd[i] <= 5 &&
         p->encoder_disagreement_rad[i] > 0 &&
         p->encoder_disagreement_rad[i] <= p->limits.tracking_rad[i] &&
         isfinite(p->max_effort_step_nm[i]) && p->max_effort_step_nm[i] > 0 &&
         p->max_effort_step_nm[i] <= p->limits.effort_nm[i] &&
         p->max_feedforward_nm[i] >= (i < 3 ? 28 : 10) / 4095.0f &&
         p->max_feedforward_nm[i] < p->limits.effort_nm[i] &&
         p->max_temperature_c[i] > 0 && p->max_temperature_c[i] < 255 &&
         p->limits.effort_nm[i] < (i < 3 ? 28 : 10) &&
         // No exact zero in the symmetric 12-bit velocity feedback.
         p->limits.still_rad_s[i] >= (i < 3 ? 10 : 30) / 4095.0f &&
         p->limits.speed_rad_s[i] < (i < 3 ? 10 : 30) &&
         (!posvel ||
          (p->posvel_speed_rad_s[i] > 0 &&
           p->posvel_speed_rad_s[i] < (i < 3 ? 10 : 30) &&
           p->posvel_accel_rad_s2[i] > 0 &&
           p->posvel_decel_rad_s2[i] > 0 &&
           p->posvel_arrive_rad[i] > 0 &&
           p->posvel_arrive_rad[i] <= p->limits.tracking_rad[i] &&
           (p->posvel_fixed_arrive_rad[i] == 0 ||
            (p->posvel_fixed_target &&
             p->posvel_fixed_arrive_rad[i] >= p->posvel_arrive_rad[i] &&
             p->posvel_fixed_arrive_rad[i] <= p->limits.settle_rad[i] &&
             p->posvel_fixed_arrive_rad[i] <= p->limits.tracking_rad[i])) &&
           (p->posvel_done_pm_rad == 0 ||
            (p->posvel_fixed_target && p->posvel_done_pm_rad > 0 &&
             p->posvel_done_pm_rad <= p->limits.tracking_rad[i])) &&
           p->posvel_still_rad_s[i] > 0 &&
         p->posvel_still_rad_s[i] <= p->limits.speed_rad_s[i] &&
         (!p->posvel_gain_override ||
          (p->posvel_deta[i] >= 1 && p->posvel_deta[i] <= 30 &&
           p->posvel_v_bw[i] > 0 && p->posvel_v_bw[i] <= 500 &&
           p->posvel_kp_apr[i] >= 0 && p->posvel_ki_apr[i] >= 0))));
}

static bool fresh(const m6_commissioning *p, const m6_cycle_input *in, int i,
                  bool on) {
  const m6_axis_input *a = &in->joint[i];
  const struct m6_dm_axis *axis = &a->axis;
  const struct dm_feedback *m = &a->sample.motor;
  if (!a->received_us || a->received_us > in->now_us ||
      in->now_us - a->received_us >= WINDOW_US) {
    fresh_debug_code = 1;
    return false;
  }
  if (axis->id != i + 1 || axis->master ||
      axis->sign != m6_dm_reference[i].sign ||
      axis->mode != m6_commissioning_mode(p) || axis->timeout_ticks != 2000 ||
      a->ratio != (i < 3 ? 40 : 10) || axis->mapping.position != 12.5f ||
      axis->mapping.velocity != (i < 3 ? 10 : 30) ||
      axis->mapping.torque != (i < 3 ? 28 : 10)) {
    fresh_debug_code = 2;
    return false;
  }
  if (m->state != (on ? 1 : 0)) {
    fresh_debug_code = 3;
    return false;
  }
  if (m->mos_temperature >= p->max_temperature_c[i] ||
      m->motor_temperature >= p->max_temperature_c[i]) {
    fresh_debug_code = 4;
    return false;
  }
  if (!(fabsf(m->position) < axis->mapping.position) ||
      !isfinite(a->output_rad)) {
    fresh_debug_code = 5;
    return false;
  }
  if (!(fabsf(m->velocity) <= p->limits.speed_rad_s[i])) {
    fresh_debug_code = 6;
    return false;
  }
  if (!(fabsf(m->torque) < p->limits.effort_nm[i])) {
    fresh_debug_code = 7;
    return false;
  }
  fresh_debug_code = 0;
  return true;
}

// Use one position map for alignment, all motion kinds and settling.
// This covers the command itself, not motor tracking or mechanical clearance.
static bool encoded_position(float pm, uint16_t *code, float *position) {
  if (!m6_position_nearest(pm, code))
    return false;
  *position = *code / 65535.0f * 25.0f - 12.5f;
  return fabsf(*position) < 12.5f &&
         fabsf(*position - pm) <= M6_LIFT_ROUNDING_RAD;
}

// The geometry sweep always gets the full tracking uncertainty. Only the
// joint target interval distinguishes user commands from model defaults.
static float joint_pad(const m6_commissioning *p, int i) {
  return p->passive.command_bounds[i] ? 0.f :
      p->limits.tracking_rad[i] + M6_LIFT_ROUNDING_RAD + p->passive.max_drift_rad[i];
}

static bool target_inside(const m6_commissioning *p, int i, float q) {
  float pad = joint_pad(p, i);
  return q - pad >= p->passive.min_rad[i] && q + pad <= p->passive.max_rad[i];
}

static bool inward_target(const m6_commissioning *p, int i, float q, float goal) {
  float pad = joint_pad(p, i);
  return (q - pad >= p->passive.min_rad[i] || goal > q) &&
         (q + pad <= p->passive.max_rad[i] || goal < q);
}

bool m6_group_plan(m6_group *g, const m6_commissioning *p,
                   const kin_model_t *model, const m6_move *move,
                   const m6_cycle_input *in) {
  if (!g || g->motion.phase != LIFT_LOCKED)
    return false;
  g->limit_axis = 0;
  if (!model || !move || !permission(p, in))
    return fault(g, LIFT_PERMIT, 0);
  enum dm_mode mode = m6_commissioning_mode(p);
  if (mode != DM_MIT && mode != DM_POSITION)
    return fault(g, LIFT_CONFIG, 0);
  bool passive = p->retention == M6_PASSIVE_RETENTION;
  if (passive) {
    kin_model_t bare;
    motion_model(&bare, 0);
    if ((move->kind != M6_MOVEJ && move->kind != M6_HOLD &&
         move->kind != M6_AXIS_STEP) ||
        memcmp(&model->last_link_to_tcp, &bare.last_link_to_tcp,
               sizeof(bare.last_link_to_tcp)) != 0)
      return fault(g, LIFT_CONFIG, 0);
  }
  float q[6];
  for (int i = 0; i < 6; i++) {
    if (!configuration(p, i))
      return fault(g, LIFT_CONFIG, i + 1);
    const m6_axis_input *a = &in->joint[i];
    if (!fresh(p, in, i, false) ||
        !(fabsf(a->pm_rad) < a->axis.mapping.position) ||
        !(fabsf(a->sample.motor.position - a->pm_rad) <=
          p->encoder_disagreement_rad[i]) ||
        !(fabsf(a->sample.motor.velocity) <= p->limits.still_rad_s[i]))
      return fault(g, LIFT_FEEDBACK, i + 1);
    q[i] = a->output_rad;
    g->pm0[i] = a->pm_rad;
    g->motion.previous_response_us[i] = a->received_us;
  }
  bool recovering = false, relaxed[6] = {false};
  for (int i = 0; i < 6; ++i) {
    bool outside = q[i] < model->joints[i].minimum ||
                   q[i] > model->joints[i].maximum;
    bool near_edge =
        passive &&
        !target_inside(p, i, q[i]);
    relaxed[i] = outside || near_edge;
    recovering |= relaxed[i];
  }
  if (recovering && mode != DM_POSITION)
    return fault(g, LIFT_PLAN, 0);
  // The arm can sag beyond its configured range when torque is removed.
  // POS_VEL may return monotonically from that measured pose, but only
  // toward a target inside the unchanged normal envelope. Widen the copy
  // just enough to let m6_begin_move construct and speed-check the path;
  // target and runtime checks below remain tied to the real model.
  kin_model_t begin_model = *model;
  if (recovering) {
    for (int i = 0; i < 6; ++i) {
      if (q[i] > model->joints[i].maximum)
        begin_model.joints[i].maximum = q[i] + M6_LIFT_ROUNDING_RAD;
      else if (q[i] < model->joints[i].minimum)
        begin_model.joints[i].minimum = q[i] - M6_LIFT_ROUNDING_RAD;
    }
  }
  if ((mode == DM_POSITION
           ? !m6_begin_move_posvel(&g->motion, &begin_model, q, &p->limits,
                                   move, p->epoch)
           : !m6_begin_move(&g->motion, &begin_model, q, &p->limits, move,
                            p->epoch)))
    return false;
  float envelope[6], path_error[6] = {0};
  for (int i = 0; i < 6; ++i) {
    envelope[i] = p->limits.tracking_rad[i] + M6_LIFT_ROUNDING_RAD;
    if (passive)
      envelope[i] += p->passive.max_drift_rad[i];
  }
  /* A resting pose can sit close enough to the desk or a workcell edge that
   * the tracking envelope no longer fits, although the measured pose itself
   * is inside (for example after torque was removed). Allow the return move
   * when the exact path and the enveloped goal are both inside the cell.
   * Runtime checks still use the measured pose every cycle. */
  if (!recovering && mode == DM_POSITION && g->motion.path.n == 1) {
    m6_path hold = {.n = 1};
    memcpy(hold.q[0], g->motion.path.q[0], sizeof(hold.q[0]));
    memcpy(hold.q[1], g->motion.path.q[0], sizeof(hold.q[1]));
    if (!m6_path_geometry_in_cell(&p->cell, model, &hold, envelope)) {
      m6_path end = {.n = 1};
      memcpy(end.q[0], g->motion.path.q[1], sizeof(end.q[0]));
      memcpy(end.q[1], g->motion.path.q[1], sizeof(end.q[1]));
      if (m6_path_geometry_in_cell(&p->cell, model, &end, envelope))
        recovering = true;
    }
  }
  if (recovering) {
    for (int i = 0; i < 6; ++i) {
      float goal = g->motion.path.q[1][i];
      float lo = model->joints[i].minimum;
      float hi = model->joints[i].maximum;
      if (q[i] > hi) {
        if (!(goal >= lo && goal <= hi && goal < q[i]))
          return fault(g, LIFT_PLAN, i + 1);
      } else if (q[i] < lo) {
        if (!(goal >= lo && goal <= hi && goal > q[i]))
          return fault(g, LIFT_PLAN, i + 1);
      } else if (relaxed[i]) {
        if (!(goal >= lo && goal <= hi) || !inward_target(p, i, q[i], goal))
          return fault(g, LIFT_PLAN, i + 1);
      } else if (!(goal >= lo && goal <= hi)) {
        return fault(g, LIFT_PLAN, i + 1);
      }
    }
  }
  g->fixed_lift = move->kind == M6_LIFT;
  g->recovering = recovering;
  if (passive) {
    for (int i = 0; i < 6; ++i) {
      unsigned first = recovering && relaxed[i]
                           ? g->motion.path.n
                           : 0;
      for (unsigned n = first; n <= g->motion.path.n; ++n) {
        float at = g->motion.path.q[n][i];
        if (!target_inside(p, i, at))
          return fault(g, LIFT_WORKCELL, i + 1);
      }
    }
  }
  if (!(recovering
            ? m6_path_geometry_in_cell(&p->cell, model, &g->motion.path,
                                       path_error)
            : m6_path_in_cell(&p->cell, model, &g->motion.path, envelope)))
    return fault(g, LIFT_WORKCELL, 0);
  if (g->fixed_lift) {
    m6_code_report r;
    if (m6_lift_codes(model, &g->motion.path, g->pm0, &r, &g->codes, NULL) ||
        !(r.min_mixed_dz_mm >= 0 && r.end_dz_mm > 0))
      return fault(g, LIFT_PLAN, 0);
  }
  g->model = *model;
  if (mode == DM_POSITION) {
    if (move->kind != M6_MOVEJ || g->motion.path.n != 1 ||
        !(move->duration_ms >= 1000 && move->duration_ms <= 120000))
      return fault(g, LIFT_PLAN, 0);
    float duration = move->duration_ms / 1000.0f;
    g->posvel_held_mask = 0;
    for (int i = 0; i < 6; i++) {
      g->posvel_goal_pm[i] = g->pm0[i] + in->joint[i].axis.sign *
          (g->motion.path.q[1][i] - q[i]);
      float delta = fabsf(g->motion.path.q[1][i] - g->motion.path.q[0][i]);
      float speed = fmaxf(delta / (0.75f * duration), .005f);
      speed = fminf(speed, p->posvel_speed_rad_s[i]);
      if (!(speed > 0 && speed < in->joint[i].axis.mapping.velocity))
        return fault(g, LIFT_PLAN, i + 1);
      g->posvel_speed[i] = speed;
    }
    g->calibration = *p;
    memset(g->posvel_trim, 0, sizeof(g->posvel_trim));
    memset(g->posvel_stall, 0, sizeof(g->posvel_stall));
    memcpy(g->previous_ref, q, sizeof(q));
    memcpy(g->last_output_rad, q, sizeof(q));
    g->prepared_us = in->now_us;
    g->prepare_deadline_us = in->permit_until_us;
    return true;
  }
  // Monotone Hermite segments and monotone quantization put the extrema
  // at knots. Reject rail codes, decoded limit excursions and endpoints
  // outside the required settling tolerance before accepting alignment.
  for (unsigned n = 0; n <= g->motion.path.n; n++)
    for (int i = 0; i < 6; i++) {
      int sign = in->joint[i].axis.sign;
      float pm = g->pm0[i] + sign * (g->motion.path.q[n][i] - q[i]);
      float pos;
      uint16_t code;
      if (!encoded_position(pm, &code, &pos))
        return fault(g, LIFT_PLAN, i + 1);
      float actual = q[i] + sign * (pos - g->pm0[i]);
      if (!(actual >= model->joints[i].minimum &&
            actual <= model->joints[i].maximum))
        return fault(g, LIFT_PLAN, i + 1);
      if ((n == 0 || n == g->motion.path.n) &&
          !(fabsf(actual - g->motion.path.q[n][i]) <= p->limits.settle_rad[i]))
        return fault(g, LIFT_PLAN, i + 1);
      if (n == 0 && !g->fixed_lift)
        g->codes.position[0][i] = code;
    }
  g->calibration = *p;
  memcpy(g->previous_ref, q, sizeof(q));
  memcpy(g->last_output_rad, q, sizeof(q));
  g->prepared_us = in->now_us;
  g->prepare_deadline_us = in->permit_until_us;
  return true;
}

bool m6_group_replan_posvel(m6_group *g, const m6_move *move,
                            const m6_cycle_input *snapshot, uint64_t now_us) {
  if (!g || !move || !snapshot ||
      m6_commissioning_mode(&g->calibration) != DM_POSITION ||
      g->motion.phase != LIFT_AT_TARGET || move->kind != M6_MOVEJ ||
      !(move->duration_ms >= 1000 && move->duration_ms <= 120000)) {
    replan_debug_code = 1;
    return false;
  }
  m6_commissioning *p = &g->calibration;
  // The offline MIT lift code table is never read or changed by POS_VEL.
  // Commit the staged fields only after all six axes pass validation.
  static m6_group next;
  memcpy(&next, g, offsetof(m6_group, codes));
  memset(next.posvel_trim, 0, sizeof(next.posvel_trim));
  memset(next.posvel_stall, 0, sizeof(next.posvel_stall));
  lift_control *c = &next.motion;
  float q[6];
  bool recovering = false, relaxed[6] = {false};
  for (int i = 0; i < 6; ++i) {
    const m6_axis_input *a = &snapshot->joint[i];
    if (!fresh(p, snapshot, i, true) ||
        !(fabsf(a->sample.motor.position - a->pm_rad) <=
          p->encoder_disagreement_rad[i]))
      { replan_debug_code = 10 + i; return false; }
    q[i] = a->output_rad;
    if (!(q[i] >= next.model.joints[i].minimum &&
          q[i] <= next.model.joints[i].maximum))
      { replan_debug_code = 20 + i; return false; }
    // The live hold was just checked against the model. Only a narrower
    // commissioning interval can still require an inward target.
    relaxed[i] = p->retention == M6_PASSIVE_RETENTION && !target_inside(p, i, q[i]);
    if (relaxed[i] && !inward_target(p, i, q[i], move->goal[i] * RAD_PER_DEG)) {
      replan_debug_code = 33;
      return false;
    }
    recovering |= relaxed[i];
    next.pm0[i] = a->pm_rad;
  }
  next.recovering = recovering;
  c->phase = LIFT_LOCKED;
  if (!m6_begin_move_posvel(c, &next.model, q, &p->limits, move, p->epoch)) {
    replan_debug_code = 30;
    return false;
  }
  bool passive = p->retention == M6_PASSIVE_RETENTION;
  float path_error[6] = {0};
  for (int i = 0; i < 6; ++i) {
    if (passive) {
      unsigned first = recovering && relaxed[i] ? c->path.n : 0;
      for (unsigned n = first; n <= c->path.n; ++n) {
        float at = c->path.q[n][i];
        if (!target_inside(p, i, at))
          { replan_debug_code = 40 + i; return false; }
      }
    }
  }
  // Runtime pose geometry is checked every cycle with no error padding. The
  // path sweep itself already covers the sampled joint interval, so plan the
  // POS_VEL retarget against exact geometry rather than adding a conservative
  // tracking envelope that rejects otherwise clear large-amplitude paths.
  if (!(recovering
            ? m6_path_geometry_in_cell(&p->cell, &next.model, &c->path,
                                       path_error)
            : m6_path_in_cell(&p->cell, &next.model, &c->path, path_error))) {
    replan_debug_code = 60;
    return false;
  }
  float duration = move->duration_ms / 1000.0f;
  next.posvel_held_mask = 0;
  for (int i = 0; i < 6; ++i) {
    const m6_axis_input *a = &snapshot->joint[i];
    float delta = fabsf(c->path.q[1][i] - c->path.q[0][i]);
    // A repeated absolute target is already held. Subtracting the XOUT
    // residual from the measured PM on every waypoint accumulates backlash
    // corrections. Preserve the exact last command, never the old safety
    // anchor. Only reuse it while the same drive is still at that target.
    if (p->posvel_fixed_target && c->path.q[1][i] == g->motion.path.q[1][i]) {
      float pm_error = fabsf(a->pm_rad - g->posvel_goal_pm[i]);
      if (!((delta <= p->posvel_arrive_rad[i] && pm_error <= p->limits.tracking_rad[i]) ||
            (p->posvel_fixed_arrive_rad[i] > 0.f &&
             delta <= p->posvel_fixed_arrive_rad[i] && pm_error <= 0.1f * RAD_PER_DEG)))
        { replan_debug_code = 80 + i; return false; }
      next.posvel_held_mask |= 1U << i;
      next.posvel_speed[i] = g->posvel_speed[i];
      continue;
    }
    next.posvel_goal_pm[i] = a->pm_rad + a->axis.sign * (c->path.q[1][i] - q[i]);
    float speed = fmaxf(delta / (0.75f * duration), .005f);
    speed = fminf(speed, p->posvel_speed_rad_s[i]);
    if (!(speed > 0 && speed < (i < 3 ? 10.0f : 30.0f)))
      { replan_debug_code = 70 + i; return false; }
    next.posvel_speed[i] = speed;
  }
  c->stable = p->limits.stable_cycles;
  /* The retarget scan is outside the normal control tick. Skip the one-step
   * scan-spacing check and resynchronise on the next tick's own scan end. */
  c->last_us = 0;
  next.prepared_us = now_us;
  next.prepare_deadline_us = UINT64_MAX;
  memcpy(next.last_output_rad, q, sizeof(q));
  memcpy(g, &next, offsetof(m6_group, codes));
  replan_debug_code = 0;
  return true;
}

// Same linear code-to-unit mapping used by the MIT feedback codec.
static float decoded(unsigned value, float bound) {
  return value / 4095.0f * (2 * bound) - bound;
}

/* Small, slow output-shaft trim. POS_VEL controls the motor encoder; after
 * a direction reversal the output may stall in gear backlash outside the
 * arrival window. Ramp the PM target a tiny amount every cycle while the
 * output is near the target and has stopped moving, avoiding the perceptible
 * steps of a larger intermittent correction. The total trim stays bounded. */
#define POSVEL_TRIM_STEP_RAD 0.0005f
#define POSVEL_TRIM_LIMIT_RAD 0.100f
#define POSVEL_TRIM_RANGE_RAD 0.120f
#define POSVEL_TRIM_STALL_CYCLES 4U

static void posvel_update_trim(m6_group *g, const float target[6],
                               const float q[6]) {
  const m6_commissioning *p = &g->calibration;
  for (int i = 0; i < 6; ++i) {
    float error = target[i] - q[i];
    bool near = fabsf(error) > p->posvel_arrive_rad[i] &&
                fabsf(error) <= POSVEL_TRIM_RANGE_RAD;
    bool stopped = fabsf(q[i] - g->last_output_rad[i]) <= 0.0003f;
    if (near && stopped) {
      if (++g->posvel_stall[i] >= POSVEL_TRIM_STALL_CYCLES) {
        float step = error > 0 ? POSVEL_TRIM_STEP_RAD
                               : -POSVEL_TRIM_STEP_RAD;
        g->posvel_trim[i] = fmaxf(
            -POSVEL_TRIM_LIMIT_RAD,
            fminf(POSVEL_TRIM_LIMIT_RAD, g->posvel_trim[i] + step));
      }
    } else {
      g->posvel_stall[i] = 0;
    }
  }
}

static float posvel_position(const m6_group *g, int i, int sign, float target) {
  if (g->calibration.posvel_fixed_target &&
      ((g->posvel_held_mask & (1U << i)) || target == g->motion.path.q[1][i]))
    return g->posvel_goal_pm[i];
  return g->pm0[i] +
         sign * (target - g->motion.path.q[0][i] + g->posvel_trim[i]);
}

/* A reversed gearbox can leave a repeatable residual on XOUT even after
 * the drive has reached the commanded PM. Use the additional window only
 * on commissioned axes at the destination, never during the initial hold. */
static bool posvel_arrived(const m6_group *g, const m6_axis_input *a, int i,
                           float target, float q) {
  const m6_commissioning *p = &g->calibration;
  float error = fabsf(q - target);
  if (!(g->posvel_qvel[i] <= p->posvel_still_rad_s[i]))
    return false;
  if (p->posvel_done_pm_rad > 0 &&
      !(fabsf(a->sample.motor.position - g->posvel_goal_pm[i]) <= p->posvel_done_pm_rad))
    return false;
  if (error <= p->posvel_arrive_rad[i])
    return true;
  return p->posvel_fixed_target && error <= p->posvel_fixed_arrive_rad[i] &&
         fabsf(a->sample.motor.position -
               posvel_position(g, i, a->axis.sign, target)) <= 0.1f * RAD_PER_DEG;
}

/* With a fixed target, resend the same goal and speed for the drive
 * watchdog. The drive owns the acceleration and position loops. */
static bool posvel_output(m6_group *g, const m6_cycle_input *in,
                          const float q[6], const float velocity[6],
                          bool start_edge, struct m6_dm_frame frames[6]) {
  (void)velocity; /* raw motor-side speed is only a hard limit upstream */
  static const float limits[] = M6_LIMIT_DEG;
  const m6_commissioning *p = &g->calibration;
  lift_control *c = &g->motion;
  if (c->path.n != 1 ||
      (c->phase != LIFT_HOLD && c->phase != LIFT_TRACK &&
       c->phase != LIFT_AT_TARGET))
    return fault(g, LIFT_PERMIT, 0);
  if (c->last_us && (in->now_us <= c->last_us ||
                     in->now_us - c->last_us <
                         (M6_LIFT_PERIOD_MS * 1000U) - 500U ||
                     in->now_us - c->last_us >
                         (M6_LIFT_PERIOD_MS * 1000U) + 500U))
    return fault(g, LIFT_DEADLINE, 0);

  /* Use XOUT displacement speed for settle/hold decisions. Raw motor-side
   * feedback velocity contains gear dynamics and quantization that can trip
   * the handoff even while the output is stationary. */
  float dt = c->last_us ? (in->now_us - c->last_us) / 1000000.0f : 0.02f;
  for (int i = 0; i < 6; ++i)
    g->posvel_qvel[i] = fabsf(q[i] - g->last_output_rad[i]) / dt;

  float target[6];
  if (c->phase == LIFT_HOLD) {
    memcpy(target, c->path.q[0], sizeof(target));
    if (!start_edge) {
      bool steady = true;
      for (int i = 0; i < 6; ++i) {
        steady &= fabsf(q[i] - target[i]) <= p->posvel_arrive_rad[i] &&
                  g->posvel_qvel[i] <= p->posvel_still_rad_s[i];
      }
      if (steady && c->stable < p->limits.stable_cycles)
        ++c->stable;
      else if (!steady)
        c->stable = 0;
    }
  } else {
    memcpy(target, c->path.q[1], sizeof(target));
  }
  if (start_edge) {
    if (c->phase != LIFT_HOLD)
      return fault(g, LIFT_PERMIT, 0);
    c->phase = LIFT_TRACK;
    c->ticks = 0;
    c->stable = 0;
    c->start_us = in->now_us;
    c->motion_deadline_us =
        in->now_us +
        1000ULL * m6_move_budget_ms(c->steps * M6_LIFT_PERIOD_MS);
    memset(g->posvel_trim, 0, sizeof(g->posvel_trim));
    memset(g->posvel_stall, 0, sizeof(g->posvel_stall));
    memcpy(target, c->path.q[1], sizeof(target));
  } else if (c->phase == LIFT_TRACK) {
    if (!c->motion_deadline_us || in->now_us >= c->motion_deadline_us)
      return fault(g, LIFT_MOVE_TIMEOUT, 0);
    if (!p->posvel_fixed_target)
      posvel_update_trim(g, target, q);
    bool arrived = true;
    for (int i = 0; i < 6; ++i) {
      arrived &= posvel_arrived(g, &in->joint[i], i, target[i], q[i]);
    }
    if (arrived) {
      if (++c->stable >= p->limits.stable_cycles) {
        c->phase = LIFT_AT_TARGET;
        c->stable = 0;
      }
    } else {
      c->stable = 0;
    }
    ++c->ticks;
  } else {
    if (!p->posvel_fixed_target)
      posvel_update_trim(g, target, q);
    for (int i = 0; i < 6; ++i) {
      if (fabsf(q[i] - target[i]) > p->limits.tracking_rad[i])
        return fault(g, LIFT_TRACKING, i + 1);
    }
  }

  // Encode the six final position/speed pairs once at the start edge.
  // Keep every CAN acknowledgement, watchdog refresh and feedback check.
  bool reuse = p->posvel_fixed_target && !start_edge && c->phase != LIFT_HOLD;
  if (reuse) {
    memcpy(frames, g->posvel_frames, sizeof(g->posvel_frames));
  } else {
    memset(frames, 0, 6U * sizeof(*frames));
    memcpy(c->target_rad, target, sizeof(target));
    for (int i = 0; i < 6; ++i) {
      const m6_axis_input *a = &in->joint[i];
      const struct dm_limits *map = &a->axis.mapping;
      int sign = a->axis.sign;
      float pos = posvel_position(g, i, sign, target[i]);
      float speed = g->posvel_speed[i];
      struct dm_setpoint sp = {.position = pos, .velocity = speed};
      if (!(fabsf(pos) < map->position) || !(speed > 0) ||
          !(speed <= map->velocity) ||
          dm_pack_setpoint(DM_POSITION, map, &sp, frames[i].data) != 8)
        return fault(g, LIFT_PLAN, i + 1);
      if (!(g->recovering && c->phase == LIFT_HOLD) &&
          !(fabsf(target[i]) <= limits[i] * RAD_PER_DEG))
        return fault(g, LIFT_PLAN, i + 1);
      frames[i].id = dm_control_id(a->axis.id, DM_POSITION);
      frames[i].len = 8;
    }
    if (start_edge && p->posvel_fixed_target)
      memcpy(g->posvel_frames, frames, sizeof(g->posvel_frames));
  }
  c->last_us = in->now_us;
  c->permit_until_us = in->permit_until_us;
  memcpy(g->last_output_rad, q, sizeof(g->last_output_rad));
  return true;
}

// Apply the raw Flash bounds captured at alignment to feedback and to
// quantized MIT commands. Only an axis already outside can recover inward.
static bool within_configured_bounds(const m6_group *g, int i, float q) {
  const m6_commissioning *p = &g->calibration;
  if (p->retention != M6_PASSIVE_RETENTION ||
      (!p->passive.inset_rad && !p->passive.command_bounds[i]))
    return true;
  float inset = p->passive.command_bounds[i] ? 0.f : p->passive.inset_rad;
  float lo = p->passive.min_rad[i] - inset;
  float hi = p->passive.max_rad[i] + inset;
  float start = g->motion.path.q[0][i];
  if (g->recovering && start < lo)
    lo = start - p->limits.settle_rad[i];
  if (g->recovering && start > hi)
    hi = start + p->limits.settle_rad[i];
  return q >= lo && q <= hi;
}

bool m6_group_tick(m6_group *g, const m6_cycle_input *in, bool start_edge,
                   const float ff[6], struct m6_dm_frame frames[6]) {
  static const float limits[] = M6_LIMIT_DEG;
  if (!g || g->motion.phase == LIFT_LOCKED ||
      g->motion.phase == LIFT_STOP_REQUIRED) {
    group_debug_code = 1;
    return false;
  }
  const m6_commissioning *p = &g->calibration;
  if (!ff || !frames || !permission(p, in) || in->now_us <= g->prepared_us ||
      (!g->motion.last_us && in->now_us >= g->prepare_deadline_us)) {
    group_debug_code = 2;
    return fault(g, LIFT_PERMIT, 0);
  }
  lift_feedback fb = {.now_us = in->now_us,
                      .permit_until_us = in->permit_until_us,
                      .epoch = in->epoch,
                      .consent = in->consent,
                      .cell_ok = in->cell_ok,
                      // Internal supervisor checks the retention policy.
                      // The physical input itself is never rewritten.
                      .support_ok = m6_retention_valid(p, in->support_ok)};
  float ref[6], encoded_ff[6], encoded_q[6];
  struct m6_dm_frame pending[6] = {0};
  for (int i = 0; i < 6; i++) {
    const m6_axis_input *a = &in->joint[i];
    const struct dm_feedback *m = &a->sample.motor;
    float dpm = a->axis.sign * (m->position - g->pm0[i]);
    float dq = a->output_rad - g->motion.path.q[0][i];
    if (!fresh(p, in, i, true)) {
      group_debug_code = 10 + i;
      return fault(g, LIFT_FEEDBACK, i + 1);
    }
    if (a->received_us <= g->prepared_us ||
        a->received_us <= g->motion.last_us) {
      group_debug_code = 20 + i;
      return fault(g, LIFT_FEEDBACK, i + 1);
    }
    if (!(fabsf(dpm - dq) <= p->encoder_disagreement_rad[i])) {
      group_debug_code = 30 + i;
      return fault(g, LIFT_FEEDBACK, i + 1);
    }
    fb.device_ok[i] = true;
    fb.timeout_ticks[i] = a->axis.timeout_ticks;
    fb.response_us[i] = a->received_us;
    fb.q_rad[i] = a->output_rad;
    fb.velocity_rad_s[i] = a->axis.sign * m->velocity;
    fb.effort_nm[i] = a->axis.sign * m->torque;
  }
  bool inside_limits = true, well_inside = true;
  for (int i = 0; i < 6; ++i) {
    inside_limits &= fb.q_rad[i] >= g->model.joints[i].minimum &&
                     fb.q_rad[i] <= g->model.joints[i].maximum;
    if (p->retention == M6_PASSIVE_RETENTION) {
      if (!within_configured_bounds(g, i, fb.q_rad[i])) {
        g->limit_axis = i + 1;
        g->limit_q_rad = fb.q_rad[i];
        return fault(g, LIFT_WORKCELL, i + 1);
      }
      well_inside &= target_inside(p, i, fb.q_rad[i]);
    } else {
      well_inside &= inside_limits;
    }
  }
  if (g->recovering && !well_inside) {
    for (int i = 0; i < 6; ++i) {
      float lo = g->model.joints[i].minimum;
      float hi = g->model.joints[i].maximum;
      float start = g->motion.path.q[0][i];
      if (fb.q_rad[i] > hi) {
        if (!(start > hi &&
              fb.q_rad[i] <= start + p->limits.settle_rad[i]))
          return fault(g, LIFT_WORKCELL, i + 1);
      } else if (fb.q_rad[i] < lo) {
        if (!(start < lo &&
              fb.q_rad[i] >= start - p->limits.settle_rad[i]))
          return fault(g, LIFT_WORKCELL, i + 1);
      }
    }
    if (!m6_pose_geometry_in_cell(&p->cell, &g->model, fb.q_rad))
      return fault(g, LIFT_WORKCELL, 0);
  } else {
    if (g->recovering)
      g->recovering = false;
    if (!m6_pose_in_cell(&p->cell, &g->model, fb.q_rad))
      return fault(g, LIFT_WORKCELL, 0);
  }
  if (m6_commissioning_mode(p) == DM_POSITION)
    return posvel_output(g, in, fb.q_rad, fb.velocity_rad_s, start_edge,
                         frames);
  if (!lift_cycle(&g->motion, &fb, start_edge, ref))
    return false;
  const uint16_t *codes =
      g->motion.hold_only || g->motion.phase == LIFT_HOLD ||
              (g->motion.phase == LIFT_TRACK && !g->motion.ticks)
          ? g->codes.position[0]
          : NULL;
  if (g->fixed_lift) {
    // SETTLE reuses ticks as a timeout counter. Pin it to the final
    // group, and use the same first group for hold and the start edge.
    unsigned k = g->motion.phase == LIFT_TRACK  ? g->motion.ticks
                 : g->motion.phase == LIFT_HOLD ? 0
                                                : g->motion.steps;
    if (k >= M6_LIFT_SAMPLES || g->motion.steps != M6_LIFT_SAMPLES - 1)
      return fault(g, LIFT_PLAN, 0);
    codes = g->codes.position[k];
  }
  for (int i = 0; i < 6; i++) {
    const m6_axis_input *a = &in->joint[i];
    const struct dm_limits *map = &a->axis.mapping;
    const struct dm_feedback *m = &a->sample.motor;
    int sign = a->axis.sign;
    if (!(fabsf(ff[i]) <= p->max_feedforward_nm[i]) ||
        !(fabsf(ff[i] - g->previous_ff[i]) <= p->max_effort_step_nm[i]))
      return fault(g, LIFT_OVERLOAD, i + 1);
    struct dm_setpoint sp = {
        .position = g->pm0[i] + sign * (ref[i] - g->motion.path.q[0][i]),
        .kp = p->kp[i],
        .kd = p->kd[i],
        .torque = sign * ff[i]};
    /* MIT accepts a desired velocity in the same setpoint. Use the finite
     * difference of the already-smoothed reference, then reserve a little
     * effort headroom for quantization and gravity feed-forward. */
    const float dt = M6_LIFT_PERIOD_MS / 1000.0f;
    float desired_velocity = (ref[i] - g->previous_ref[i]) / dt;
    float effort_limit = 0.9f * p->limits.effort_nm[i];
    if (p->kd[i] > 0 && isfinite(desired_velocity)) {
      float base = p->kp[i] * (sp.position - m->position) + sp.torque;
      float lo = m->velocity + (-effort_limit - base) / p->kd[i];
      float hi = m->velocity + (effort_limit - base) / p->kd[i];
      if (lo > hi)
        return fault(g, LIFT_OVERLOAD, i + 1);
      desired_velocity = fminf(hi, fmaxf(lo, desired_velocity));
    }
    sp.velocity = desired_velocity;
    uint8_t *d = pending[i].data;
    if (!(fabsf(sp.position) < map->position) ||
        dm_pack_setpoint(DM_MIT, map, &sp, d) != 8)
      return fault(g, LIFT_PLAN, i + 1);
    // VectorSpin truncates the position field. Apply the same nearest
    // mapping as the preflight, checking stored points before publication.
    uint16_t code;
    float pos;
    if (!encoded_position(sp.position, &code, &pos) ||
        (codes && code != codes[i]))
      return fault(g, LIFT_PLAN, i + 1);
    d[0] = (uint8_t)(code >> 8);
    d[1] = (uint8_t)code;
    // Check the quantized fields. The PD estimate is not a hardware torque
    // limit.
    float vel = decoded((d[2] << 4) | (d[3] >> 4), map->velocity);
    float kp = (((d[3] & 15) << 8) | d[4]) / 4095.0f * 500;
    float kd = ((d[5] << 4) | (d[6] >> 4)) / 4095.0f * 5;
    float tau = decoded(((d[6] & 15) << 8) | d[7], map->torque);
    encoded_ff[i] = sign * tau;
    float effort = kp * (pos - m->position) + kd * (vel - m->velocity) + tau;
    float q = g->motion.path.q[0][i] + sign * (pos - g->pm0[i]);
    if (!within_configured_bounds(g, i, q))
      return fault(g, LIFT_WORKCELL, i + 1);
    encoded_q[i] = q;
    // lift_cycle checked XOUT against the previous reference. The new
    // quantized command must also track XOUT, independently of motor PM.
    if (!(fabsf(q - a->output_rad) <= p->limits.tracking_rad[i]))
      return fault(g, LIFT_TRACKING, i + 1);
    if (!(kp > 0 && kd > 0 && fabsf(q) <= limits[i] * RAD_PER_DEG &&
          fabsf(tau) <= p->max_feedforward_nm[i] &&
          fabsf(encoded_ff[i] - g->previous_encoded_ff[i]) <=
              p->max_effort_step_nm[i] &&
          fabsf(pos - m->position) <= p->limits.tracking_rad[i] &&
          fabsf(effort) < p->limits.effort_nm[i] &&
          fabsf(effort - m->torque) <= p->max_effort_step_nm[i]))
      return fault(g, LIFT_OVERLOAD, i + 1);
    pending[i].id = a->axis.id;
    pending[i].len = 8;
  }
  if (!m6_pose_in_cell(&p->cell, &g->model, encoded_q))
    return fault(g, LIFT_WORKCELL, 0);
  memcpy(g->previous_ff, ff, sizeof(g->previous_ff));
  memcpy(g->previous_ref, ref, sizeof(g->previous_ref));
  memcpy(g->last_output_rad, fb.q_rad, sizeof(g->last_output_rad));
  memcpy(g->previous_encoded_ff, encoded_ff, sizeof(g->previous_encoded_ff));
  memcpy(frames, pending, sizeof(pending));
  return true;
}
