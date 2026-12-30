/* SPDX-License-Identifier: Apache-2.0 */
/* Host-only software-in-the-loop test. Synthetic measurements, clock and
 * configuration. No board adapter, device, power or site session functions. */
#if defined(__ZEPHYR__) || !defined(M6_TEST_PLANT)
#error "Only build as the host test fixture"
#endif
#include "gravity.h"
#include "group_io.h"
#include "joint_program.h"
#include "lift_audit.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
  float position[6], kp[6], kd[6], bias[6], reference[6];
  unsigned axis, replies, phase, wrist_ready;
} model_step;

typedef struct {
  m6_group group;
  m6_cycle_input input;
  struct m6_dm_frame feedback[6];
  model_step pending;
  uint64_t now;
  unsigned drop, next;
  bool stopped, passive, wrist_first, preview;
  unsigned hold_ticks;
  double offset[6]; /* Signed output minus motor in radians. */
} plant;

static bool sample(plant *s, const double q[6], const double v[6],
                   const double torque[6], bool active) {
  for (int j = 0; j < 6; ++j) {
    m6_axis_input *a = &s->input.joint[j];
    const struct dm_limits map = a->axis.mapping;
    const int sign = a->axis.sign;
    if (!(fabs(q[j]) < map.position && fabs(v[j]) < map.velocity &&
          fabs(torque[j]) < map.torque))
      return false;
    /* Fixed encoder offset, no backlash, noise or filtering. */
    a->output_rad = (float)q[j];
    a->pm_rad = sign * (float)(q[j] - s->offset[j]);
    if (!(fabsf(a->pm_rad) < map.position))
      return false;
    a->received_us = s->input.now_us - (6 - j) * 100;
    unsigned p = lround((a->pm_rad / map.position + 1.) * 32767.5);
    unsigned w = lround((sign * v[j] / map.velocity + 1.) * 2047.5);
    unsigned t = lround((sign * torque[j] / map.torque + 1.) * 2047.5);
    s->feedback[j] =
        (struct m6_dm_frame){.len = 8,
                             .data = {a->axis.id | (active ? 16 : 0), p >> 8, p,
                                      w >> 4, (w << 4) | (t >> 8), t, 25, 25}};
    if (m6_dm_feedback(&a->axis, &s->feedback[j], &a->sample))
      return false;
  }
  return true;
}

static bool exchange(void *ctx, const struct m6_dm_frame *tx,
                     struct m6_dm_frame *rx, uint64_t deadline) {
  plant *s = ctx;
  model_step *out = &s->pending;
  unsigned j = s->next++;
  s->now += 200;
  if (j >= 6 || tx->id != j + 1 || tx->len != 8 || tx->flags ||
      s->now >= deadline || s->drop == j + 1)
    return false;
  const struct m6_dm_axis *a = &s->input.joint[j].axis;
  const uint8_t *b = tx->data;
  float vel = ((b[2] << 4) | (b[3] >> 4)) / 4095.f * 2 * a->mapping.velocity -
              a->mapping.velocity;
  float ff = (((b[6] & 15) << 8) | b[7]) / 4095.f * 2 * a->mapping.torque -
             a->mapping.torque;
  out->kp[j] = (((b[3] & 15) << 8) | b[4]) / 4095.f * 500;
  out->kd[j] = ((b[5] << 4) | (b[6] >> 4)) / 4095.f * 5;
  out->position[j] = a->sign * (((b[0] << 8) | b[1]) / 65535.f * 25 - 12.5f) +
                     s->offset[j];
  out->bias[j] = a->sign * (ff + out->kd[j] * vel);
  /* Replies share one physics sample. No claim to model hardware latency. */
  *rx = s->feedback[j];
  return true;
}

static uint64_t clock_us(void *ctx) { return ((plant *)ctx)->now; }
static void stop(void *ctx) { ((plant *)ctx)->stopped = true; }
static bool permitted(void *ctx, uint32_t epoch, uint32_t tool, uint32_t zone) {
  plant *s = ctx;
  return !s->stopped && epoch == 1 && tool == 1 && zone == 1;
}

plant *test_plant_new(void) { return calloc(1, sizeof(plant)); }
/* Host-only exercise of the unfixtured code path. These synthetic limits
 * belong to the idealized plant. Never export them to a board profile. */
plant *test_plant_new_passive(void) {
  plant *s = test_plant_new();
  if (s)
    s->passive = true;
  return s;
}
void test_plant_free(plant *s) { free(s); }

/* Fail the next simulated exchange on a moving plant, after good replies. */
bool test_plant_drop_reply(plant *s, unsigned axis) {
  if (!s || s->stopped || s->drop || !s->input.now_us || !axis || axis > 6)
    return false;
  s->drop = axis;
  return true;
}

bool test_plant_preview(plant *s) {
  if (!s || s->input.now_us || s->passive)
    return false;
  s->preview = true;
  return true;
}

/* Host-only test of continued, monitored six-axis control at the target.
 * No reset of the original reference, timestamps or actuator feedback. */
bool test_plant_hold_profile(plant *s, const double offset[6], unsigned ticks,
                             bool wrist_first) {
  if (!s || s->input.now_us || ticks > 6000 || !offset)
    return false;
  for (unsigned i = 0; i < 6; ++i)
    if (!(fabs(offset[i]) <= 2 * RAD_PER_DEG))
      return false;
  memcpy(s->offset, offset, sizeof(s->offset));
  s->hold_ticks = ticks;
  s->wrist_first = wrist_first;
  return true;
}

static lift_limits plant_limits(bool preview) {
  lift_limits l = {.stable_cycles = 10, .settle_timeout_cycles = 200};
  for (int j = 0; j < 6; ++j) {
    l.speed_rad_s[j] = j < 3 ? .35f : .5f;
    l.still_rad_s[j] = preview ? m6_preview_still_rad_s(j) : .01f;
    l.settle_rad[j] = .001f;
    l.tracking_rad[j] = .01f;
    l.effort_nm[j] = j < 3 ? 12 : 3;
  }
  return l;
}

/* Re-plan the two legs for each new virtual starting position. */
bool test_wrist_schedule(const float q[6], const float target[6],
                         uint32_t ms[3]) {
  kin_model_t model;
  motion_model(&model, 0);
  lift_control c = {0};
  lift_limits l = plant_limits(true);
  m6_move move;
  uint32_t duration = m6_wrist_duration_ms(q, target);
  if (!ms || !duration || !m6_wrist_first_target(&move, target, duration) ||
      !m6_begin_move(&c, &model, q, &l, &move, 1))
    return false;
  ms[0] = c.wrist_end * M6_LIFT_PERIOD_MS;
  ms[1] = (c.wrist_ready - c.wrist_end) * M6_LIFT_PERIOD_MS;
  ms[2] = (c.steps - c.wrist_ready) * M6_LIFT_PERIOD_MS;
  return true;
}

bool test_plant_begin_move(plant *s, const m6_workcell *cell, const double q[6],
                      const double v[6], const double torque[6],
                      const float *pose, unsigned drop, unsigned axis,
                      int direction, const float *joints, uint32_t duration_ms,
                      float end_rad[6]) {
  if (!s || !cell || !q || !v || !torque || s->input.now_us || drop > 6)
    return false;
  if (!end_rad || (pose && (axis || joints)) || (axis && joints))
    return false;
  kin_model_t model;
  motion_model(&model, 0);
  m6_move move = {.kind = M6_HOLD, .duration_ms = M6_HOLD_MS};
  if (axis || direction) {
    if (!m6_joint_step(&move, axis, direction))
      return false;
  } else if (joints) {
    if (!(s->wrist_first ? m6_wrist_first_target(&move, joints, duration_ms)
                         : m6_joint_target(&move, joints, duration_ms)))
      return false;
  } else if (pose) {
    move.kind = M6_MOVEL_POSE;
    move.duration_ms = 6000;
    memcpy(move.goal, pose, sizeof(move.goal));
  }
  s->drop = drop;
  m6_commissioning p = {
      .cell = *cell, .epoch = 1, .tool_revision = 1, .zone_revision = 1};
  s->input = (m6_cycle_input){.epoch = 1,
                              .tool_revision = 1,
                              .zone_revision = 1,
                              .consent = true,
                              .cell_ok = true,
                              .support_ok = !s->passive,
                              .now_us = 10000,
                              .permit_until_us = 25000};
  p.limits = plant_limits(s->preview);
  if (s->passive) {
    p.retention = M6_PASSIVE_RETENTION;
    p.passive = (m6_passive_envelope){.epoch = 1,
                                      .tool_revision = 1,
                                      .zone_revision = 1,
                                      .observe_us = 3000000};
  }
  /* The first three simulated position actuators are clipped to the
   * representable MIT gain ranges. These are not measured drive gains. */
  const float kp[] = {500, 500, 500, 150, 150, 80};
  const float kd[] = {5, 5, 5, 1, 1.3f, .35f};
  for (int j = 0; j < 6; ++j) {
    bool big = j < 3;
    m6_axis_input *a = &s->input.joint[j];
    a->axis = m6_dm_reference[j];
    a->axis.mapping = (struct dm_limits){12.5f, big ? 10 : 30, big ? 28 : 10};
    a->axis.timeout_ticks = 2000;
    a->axis.mode = DM_MIT;
    a->ratio = big ? 40 : 10;
    p.kp[j] = kp[j];
    p.kd[j] = kd[j];
    if (s->passive) {
      p.passive.min_rad[j] = model.joints[j].minimum + 2 * RAD_PER_DEG;
      p.passive.max_rad[j] = model.joints[j].maximum - 2 * RAD_PER_DEG;
      p.passive.max_drift_rad[j] = p.limits.settle_rad[j];
    }
    p.max_feedforward_nm[j] = big ? 3 : .5f;
    p.max_effort_step_nm[j] = big ? 3 : .5f;
    p.max_temperature_c[j] = 60;
    p.encoder_disagreement_rad[j] = .001f;
  }
  if (!sample(s, q, v, torque, false) ||
      !m6_group_plan(&s->group, &p, &model, &move, &s->input))
    return false;
  const m6_path *path = &s->group.motion.path;
  memcpy(end_rad, path->q[path->n], sizeof(path->q[0]));
  return true;
}

uint32_t test_plant_duration_ms(const plant *s) {
  return s->group.motion.steps * M6_LIFT_PERIOD_MS;
}

const char *test_plant_step(plant *s, const double q[6], const double v[6],
                            const double torque[6], bool gravity,
                            model_step *out) {
  if (!s || !q || !v || !torque || !out || s->stopped ||
      s->group.motion.phase == LIFT_LOCKED ||
      (s->group.motion.phase == LIFT_AT_TARGET &&
       (!s->hold_ticks || s->group.motion.hold_only)))
    return "inactive";
  if (s->group.motion.phase == LIFT_AT_TARGET)
    --s->hold_ticks;
  *out = (model_step){0};
  m6_cycle_input *in = &s->input;
  in->now_us += 5000;
  in->permit_until_us = in->now_us + 15000;
  in->cycle_deadline_us = in->now_us + 4400;
  s->now = in->now_us;
  s->next = 0;
  float ff[6] = {0}, angles[6];
  for (int j = 0; j < 6; ++j)
    angles[j] = (float)q[j];
  if (!sample(s, q, v, torque, true) ||
      (gravity && !m6_gravity_bare(angles, ff))) {
    stop(s);
    return "sample";
  }
  lift_control *ctl = &s->group.motion;
  bool start = !ctl->hold_only && ctl->phase == LIFT_HOLD &&
               ctl->stable == ctl->limits.stable_cycles;
  const m6_group_io io = {s, clock_us, permitted, exchange, stop};
  m6_group_result r;
  bool ok = m6_group_exchange(&s->group, in, start, ff, &io, &r);
  out->axis = r.axis;
  out->phase = ctl->phase;
  for (unsigned mask = r.confirmed_mask; mask; mask >>= 1)
    out->replies += mask & 1;
  if (!ok || r.attempted_mask != 63 || r.confirmed_mask != 63 || s->stopped) {
    stop(s);
    if (r.reason == M6_BUS_EXCHANGE)
      return "exchange";
    if (r.reason == M6_BUS_FEEDBACK)
      return "reply";
    if (ctl->fault == LIFT_TRACKING)
      return "tracking";
    if (ctl->fault == LIFT_FEEDBACK)
      return "feedback";
    if (ctl->fault == LIFT_OVERLOAD)
      return "effort";
    if (ctl->fault == LIFT_SETTLE_TIMEOUT)
      return "settle";
    if (ctl->fault == LIFT_MOVE_TIMEOUT)
      return "motion_timeout";
    return "controller";
  }
  s->pending.phase = ctl->phase;
  s->pending.wrist_ready = ctl->wrist_first && ctl->phase == LIFT_TRACK &&
                           ctl->ticks == ctl->wrist_ready + 1;
  s->pending.replies = out->replies;
  memcpy(s->pending.reference, ctl->target_rad, sizeof(ctl->target_rad));
  *out = s->pending;
  return NULL;
}
