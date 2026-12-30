/* SPDX-License-Identifier: Apache-2.0 */
#include "lift_control.h"
#include "../model/m6_geometry.h"
#include "lift_audit.h"
#include <math.h>
#include <string.h>

#define PERIOD_US (M6_LIFT_PERIOD_MS * 1000U)
#define JITTER_US 500U

static bool stop(lift_control *c, enum lift_fault why, unsigned axis) {
  c->phase = LIFT_STOP_REQUIRED;
  c->fault = why;
  c->axis = axis;
  c->epoch = 0;
  return false;
}

static bool positive(float v) { return isfinite(v) && v > 0; }

bool lift_begin(lift_control *c, const float q[6], const lift_limits *l,
                uint32_t epoch) {
  kin_model_t model;
  motion_model(&model, 0);
  const m6_move move = {.kind = M6_LIFT, .duration_ms = M6_LIFT_DURATION_MS};
  return m6_begin_move(c, &model, q, l, &move, epoch);
}

void m6_abort_move(lift_control *c) {
  if (c && c->phase != LIFT_STOP_REQUIRED)
    stop(c, LIFT_PERMIT, 0);
}

unsigned m6_service_axis(const m6_move *move) {
  if (!move || move->kind != M6_AXIS_STEP ||
      move->duration_ms != M6_AXIS_STEP_MS)
    return 0;
  unsigned selected = 0;
  for (unsigned i = 0; i < 6; i++) {
    if (move->goal[i] == 0)
      continue;
    if (selected || fabsf(move->goal[i]) != M6_AXIS_STEP_DEG)
      return 0;
    selected = i + 1;
  }
  return selected;
}

#define SETTLE_TICKS (M6_WRIST_SETTLE_MS / M6_LIFT_PERIOD_MS)

uint32_t m6_move_budget_ms(uint32_t duration_ms) {
  if (duration_ms < 100 || duration_ms > 120000 ||
      duration_ms % M6_LIFT_PERIOD_MS)
    return 0;
  uint32_t ticks = duration_ms / M6_LIFT_PERIOD_MS;
  uint32_t margin = ((ticks + 1U) / 2U) * M6_LIFT_PERIOD_MS;
  return duration_ms + (margin < 10000U ? 10000U : margin);
}

/* Longer wrist excursions need more than the nominal four seconds. Keep
 * the same speed and acceleration checks for both legs of every request. */
static unsigned wrist_ticks(float d) {
  float seconds = fmaxf(9.f * d, sqrtf(30.f * d));
  unsigned ticks = (unsigned)ceilf(seconds * (1000.f / M6_LIFT_PERIOD_MS));
  unsigned floor_ticks = M6_WRIST_LEAD_MS / M6_LIFT_PERIOD_MS;
  return ticks > floor_ticks ? ticks : floor_ticks;
}

uint32_t m6_wrist_duration_ms(const float q[6], const float goal[6]) {
  static const float limits[] = M6_LIMIT_DEG;
  if (!q || !goal)
    return 0;
  unsigned lead = 0;
  float second = 30.f, total = 0.f;
  for (unsigned i = 0; i < 6; ++i) {
    if (!(fabsf(q[i]) <= limits[i] * RAD_PER_DEG && fabsf(goal[i]) <= limits[i]))
      return 0;
    float d = fabsf(goal[i] * RAD_PER_DEG - q[i]);
    if (i == 4)
      lead = wrist_ticks(d);
    else
      second = fmaxf(second, (i < 3 ? 13.f : 9.f) * d);
    /* Also satisfy motion_min_time's conservative two-knot speed bound. */
    total = fmaxf(total, (i < 3 ? 22.f : 16.f) * d);
  }
  unsigned ticks = lead + SETTLE_TICKS +
                   (unsigned)ceilf(second * (1000.f / M6_LIFT_PERIOD_MS));
  unsigned bound = (unsigned)ceilf(total * (1000.f / M6_LIFT_PERIOD_MS));
  unsigned ms = (ticks > bound ? ticks : bound) * M6_LIFT_PERIOD_MS;
  return ms <= 120000 ? ms : 0;
}

/* Both legs use the same feedback frame and the same six enabled servos.
 * A zero slope at the intermediate knot keeps the other references fixed.
 * Evaluate this same time law in the dry run and in the cyclic controller. */
static void sample_tick(const lift_control *c, unsigned tick, float out[6]) {
  if (!c->wrist_first) {
    motion_sample(&c->path, tick * M6_LIFT_PERIOD_MS / 1000.0f, out);
    return;
  }
  if (tick >= c->steps || (tick >= c->wrist_end && tick <= c->wrist_ready)) {
    memcpy(out, c->path.q[tick >= c->steps ? 2 : 1], sizeof(c->target_rad));
    return;
  }
  unsigned leg = tick > c->wrist_ready;
  float u = leg ? (float)(tick - c->wrist_ready) / (c->steps - c->wrist_ready)
                : (float)tick / c->wrist_end;
  float f = u * u * u * (10 + u * (-15 + 6 * u));
  motion_sample_segment(&c->path, leg, fminf(f, 1.f), out);
}

static bool wrist_path(lift_control *c, const kin_model_t *m, const float goal[6]) {
  if (!motion_joints(m, goal, c->path.q[2]))
    return false;
  c->wrist_end = wrist_ticks(fabsf(c->path.q[2][4] - c->path.q[0][4]));
  c->wrist_ready = c->wrist_end + SETTLE_TICKS;
  if (c->steps <= c->wrist_ready)
    return false;
  c->path.n = 2;
  memcpy(c->path.q[1], c->path.q[0], sizeof(c->target_rad));
  c->path.q[1][4] = c->path.q[2][4];
  /* Hermite derivative control points for each moving joint are
   * [d, 2d, 0] or [0, 2d, d]. Bound each leg at its own duration. */
  for (unsigned i = 0; i < 6; ++i) {
    float t = (i == 4 ? c->wrist_end : c->steps - c->wrist_ready) *
              (M6_LIFT_PERIOD_MS / 1000.f);
    float d = fabsf(c->path.q[2][i] - c->path.q[0][i]);
    if (!(3.75f * d <= (i < 3 ? .35f : .5f) * t &&
          (4 * 1.875f * 1.875f + 2 * 5.774f) * d <=
              (i < 3 ? .5f : 1.f) * t * t))
      return false;
  }
  return true;
}

bool m6_begin_move(lift_control *c, const kin_model_t *m, const float q[6],
                   const lift_limits *l, const m6_move *move, uint32_t epoch) {
  if (!c || c->phase != LIFT_LOCKED)
    return false;
  if (!l || !q || !epoch || !l->stable_cycles ||
      l->settle_timeout_cycles <= l->stable_cycles)
    return stop(c, LIFT_CONFIG, 0);
  if (!move || !m || kin_model_validate(m) != KIN_STATUS_OK ||
      !m6_move_budget_ms(move->duration_ms))
    return stop(c, LIFT_CONFIG, 0);
  for (int i = 0; i < 6; ++i) {
    if (!positive(l->speed_rad_s[i]) || !positive(l->effort_nm[i]) ||
        !positive(l->tracking_rad[i]) || !positive(l->settle_rad[i]) ||
        !positive(l->still_rad_s[i]) || l->still_rad_s[i] > l->speed_rad_s[i] ||
        l->settle_rad[i] > l->tracking_rad[i])
      return stop(c, LIFT_CONFIG, i + 1);
    if (!(q[i] >= m->joints[i].minimum && q[i] <= m->joints[i].maximum))
      return stop(c, LIFT_PLAN, i + 1);
  }
  float goal[6];
  memcpy(goal, move->goal, sizeof(goal));
  if (move->kind == M6_MOVEP || move->kind == M6_MOVEL_POSE ||
      move->kind == M6_MOVEL_XYZ) {
    int fields = move->kind == M6_MOVEL_XYZ ? 3 : 6;
    for (int j = 0; j < fields; ++j)
      if (!(fabsf(goal[j]) <= (j < 3 ? 1000.0f : 180.0f)))
        return stop(c, LIFT_PLAN, 0);
  }
  memcpy(c->path.q[0], q, sizeof(c->target_rad));
  c->path.duration = move->duration_ms / 1000.0f;
  c->steps = move->duration_ms / M6_LIFT_PERIOD_MS;
  c->path.n = 1;
  c->hold_only = move->kind == M6_HOLD;
  c->wrist_first = move->kind == M6_WRIST_FIRST;
  bool valid = false;
  switch (move->kind) {
  case M6_HOLD:
    if (move->duration_ms != M6_HOLD_MS || l->stable_cycles > c->steps)
      return stop(c, LIFT_CONFIG, 0);
    for (int j = 0; j < 6; ++j)
      if (goal[j] != 0)
        return stop(c, LIFT_PLAN, j + 1);
    memcpy(c->path.q[1], q, sizeof(c->path.q[1]));
    valid = true;
    break;
  case M6_LIFT:
    motion_fk(m, q, goal);
    goal[2] += 5;
    valid = move->duration_ms == M6_LIFT_DURATION_MS &&
            motion_line(m, &c->path, goal);
    break;
  case M6_MOVEJ:
    valid = motion_joints(m, goal, c->path.q[1]);
    break;
  case M6_WRIST_FIRST:
    valid = l->stable_cycles <= SETTLE_TICKS && wrist_path(c, m, goal);
    break;
  case M6_AXIS_STEP: {
    unsigned axis = m6_service_axis(move);
    if (!axis)
      return stop(c, LIFT_PLAN, 0);
    // Freeze all other references in the controller's measured frame.
    // Never fill them from a stale PC snapshot or a zero placeholder.
    memcpy(c->path.q[1], q, sizeof(c->path.q[1]));
    c->path.q[1][axis - 1] += goal[axis - 1] * RAD_PER_DEG;
    valid = true;
    break;
  }
  case M6_MOVEP:
    valid = motion_ik(m, goal, q, c->path.q[1]);
    break;
  case M6_MOVEL_XYZ:
    valid = motion_line(m, &c->path, goal);
    break;
  case M6_MOVEL_POSE:
    valid = motion_line_pose(m, &c->path, goal);
    break;
  }
  if (!valid || !(motion_min_time(&c->path) <= c->path.duration))
    return stop(c, LIFT_PLAN, 0);
  // Check all commanded increments before accepting any reference.
  float prev[6], next[6];
  memcpy(prev, q, sizeof(prev));
  for (unsigned k = 1; k <= c->steps; k++) {
    sample_tick(c, k, next);
    for (int i = 0; i < 6; i++)
      if (!(next[i] >= m->joints[i].minimum &&
            next[i] <= m->joints[i].maximum &&
            fabsf(next[i] - prev[i]) <=
                l->speed_rad_s[i] * ((PERIOD_US - JITTER_US) / 1000000.0f)))
        return stop(c, LIFT_PLAN, i + 1);
    memcpy(prev, next, sizeof(prev));
  }
  c->limits = *l;
  c->motion_deadline_us = 0;
  memcpy(c->target_rad, q, sizeof(c->target_rad));
  c->epoch = epoch;
  c->phase = LIFT_HOLD;
  return true;
}

bool m6_begin_move_posvel(lift_control *c, const kin_model_t *m,
                          const float q[6], const lift_limits *l,
                          const m6_move *move, uint32_t epoch) {
  if (!c || c->phase != LIFT_LOCKED)
    return false;
  if (!l || !q || !epoch || !l->stable_cycles ||
      l->settle_timeout_cycles <= l->stable_cycles)
    return stop(c, LIFT_CONFIG, 0);
  if (!move || !m || kin_model_validate(m) != KIN_STATUS_OK ||
      move->kind != M6_MOVEJ || !m6_move_budget_ms(move->duration_ms))
    return stop(c, LIFT_CONFIG, 0);
  for (int i = 0; i < 6; ++i) {
    if (!positive(l->speed_rad_s[i]) || !positive(l->effort_nm[i]) ||
        !positive(l->tracking_rad[i]) || !positive(l->settle_rad[i]) ||
        !positive(l->still_rad_s[i]) || l->still_rad_s[i] > l->speed_rad_s[i] ||
        l->settle_rad[i] > l->tracking_rad[i])
      return stop(c, LIFT_CONFIG, i + 1);
    if (!(q[i] >= m->joints[i].minimum && q[i] <= m->joints[i].maximum))
      return stop(c, LIFT_PLAN, i + 1);
  }
  float goal[6];
  if (!motion_joints(m, move->goal, goal))
    return stop(c, LIFT_PLAN, 0);
  c->path.duration = move->duration_ms / 1000.0f;
  c->steps = move->duration_ms / M6_LIFT_PERIOD_MS;
  c->path.n = 1;
  c->hold_only = false;
  c->wrist_first = false;
  memcpy(c->path.q[0], q, sizeof(c->path.q[0]));
  memcpy(c->path.q[1], goal, sizeof(c->path.q[1]));
  // Both endpoints have passed the joint bounds. For the single linear
  // POS_VEL reference every step is identical and lies in their interval.
  // Avoid constructing up to 6000 unused points and rounding past an edge.
  const float dt = (PERIOD_US - JITTER_US) / 1000000.0f;
  for (int i = 0; i < 6; ++i)
    if (!(fabsf(goal[i] - q[i]) / c->steps <= l->speed_rad_s[i] * dt))
      return stop(c, LIFT_PLAN, i + 1);
  c->limits = *l;
  c->motion_deadline_us = 0;
  memcpy(c->target_rad, q, sizeof(c->target_rad));
  c->epoch = epoch;
  c->phase = LIFT_HOLD;
  return true;
}

bool lift_cycle(lift_control *c, const lift_feedback *in, bool start_edge,
                float out[6]) {
  static const float limit_deg[] = M6_LIMIT_DEG;
  if (!c || c->phase == LIFT_LOCKED || c->phase == LIFT_STOP_REQUIRED)
    return false;
  if (in && (c->phase == LIFT_TRACK || c->phase == LIFT_SETTLE) &&
      in->now_us >= c->motion_deadline_us)
    return stop(c, LIFT_MOVE_TIMEOUT, 0);
  if (!in || !out || !in->consent || !in->cell_ok || !in->support_ok ||
      in->epoch != c->epoch || in->permit_until_us <= in->now_us ||
      (c->permit_until_us && in->now_us >= c->permit_until_us))
    return stop(c, LIFT_PERMIT, 0);
  if (!in->now_us ||
      (c->last_us && (in->now_us <= c->last_us ||
                      in->now_us - c->last_us < PERIOD_US - JITTER_US ||
                      in->now_us - c->last_us > PERIOD_US + JITTER_US)))
    return stop(c, LIFT_DEADLINE, 0);
  const lift_limits *l = &c->limits;
  bool stable = true;
  for (int i = 0; i < 6; i++) {
    if (!in->device_ok[i] || in->timeout_ticks[i] != 2000 ||
        in->response_us[i] <= c->last_us || in->response_us[i] > in->now_us ||
        in->now_us - in->response_us[i] >= PERIOD_US ||
        in->response_us[i] <= c->previous_response_us[i] ||
        !(fabsf(in->q_rad[i]) <= limit_deg[i] * RAD_PER_DEG) ||
        !(fabsf(in->velocity_rad_s[i]) <= l->speed_rad_s[i]))
      return stop(c, LIFT_FEEDBACK, i + 1);
    if (!(fabsf(in->effort_nm[i]) < l->effort_nm[i]))
      return stop(c, LIFT_OVERLOAD, i + 1);
    float error = fabsf(in->q_rad[i] - c->target_rad[i]);
    if (!(error <= l->tracking_rad[i]))
      return stop(c, LIFT_TRACKING, i + 1);
    if (error > l->settle_rad[i] ||
        fabsf(in->velocity_rad_s[i]) > l->still_rad_s[i])
      stable = false;
  }
  if (start_edge && (c->hold_only || c->phase != LIFT_HOLD ||
                     c->stable < l->stable_cycles || !stable))
    return stop(c, LIFT_PERMIT, 0);
  c->last_us = in->now_us;
  c->permit_until_us = in->permit_until_us;
  memcpy(c->previous_response_us, in->response_us,
         sizeof(c->previous_response_us));
  if (!stable)
    c->stable = 0;
  else if (c->stable < l->stable_cycles)
    c->stable++;
  if (c->hold_only) {
    // Count actual exchanges. No tracking phase, wait extension or restart.
    if (c->phase != LIFT_HOLD || c->ticks >= c->steps)
      return stop(c, LIFT_DEADLINE, 0);
    if (!c->ticks)
      c->start_us = in->now_us;
    uint64_t elapsed = in->now_us - c->start_us;
    uint64_t due = (uint64_t)c->ticks * PERIOD_US;
    if (elapsed + JITTER_US < due || elapsed > due + JITTER_US)
      return stop(c, LIFT_DEADLINE, 0);
    if (++c->ticks == c->steps) {
      if (c->stable < l->stable_cycles)
        return stop(c, LIFT_SETTLE_TIMEOUT, 0);
      c->phase = LIFT_AT_TARGET;
    }
  } else if (start_edge) {
    uint64_t budget = 1000ULL * m6_move_budget_ms(c->steps * M6_LIFT_PERIOD_MS);
    if (!budget || in->now_us > UINT64_MAX - budget)
      return stop(c, LIFT_MOVE_TIMEOUT, 0);
    c->motion_deadline_us = in->now_us + budget;
    c->phase = LIFT_TRACK;
    c->start_us = in->now_us;
    c->ticks = 0;
  } else if (c->phase == LIFT_TRACK) {
    ++c->ticks;
    uint64_t elapsed = in->now_us - c->start_us;
    uint64_t due = (uint64_t)c->ticks * PERIOD_US;
    if (elapsed < due - JITTER_US || elapsed > due + JITTER_US)
      return stop(c, LIFT_DEADLINE, 0);
    if (c->wrist_first && c->ticks == c->wrist_ready + 1 &&
        c->stable < l->stable_cycles)
      return stop(c, LIFT_SETTLE_TIMEOUT, 0);
    sample_tick(c, c->ticks, c->target_rad);
    if (c->wrist_first && c->ticks == c->wrist_end)
      c->stable = 0;
    if (c->ticks == c->steps) {
      c->phase = LIFT_SETTLE;
      c->stable = c->ticks = 0;
    }
  } else if (c->phase == LIFT_SETTLE) {
    if (c->stable == l->stable_cycles)
      c->phase = LIFT_AT_TARGET;
    else if (++c->ticks >= l->settle_timeout_cycles)
      return stop(c, LIFT_SETTLE_TIMEOUT, 0);
  } else if (c->phase == LIFT_AT_TARGET && !stable) {
    return stop(c, LIFT_TRACKING, 0);
  }
  memcpy(out, c->target_rad, sizeof(c->target_rad));
  return true;
}
