/* SPDX-License-Identifier: Apache-2.0 */
/* Host only. The CAN and site functions here are in-memory doubles. */
#include "../firmware/src/h723_can.h"
#include "joint_worker.h"
#include "session.h"
#include <assert.h>
#include <math.h>
#include <string.h>

static struct {
  m6_session s;
  m6_session_ops ops;
  m6_site bus;
  m6_site_inputs v;
  m6_commissioning cfg;
  kin_model_t model;
  m6_move move;
  m6_cycle_input feedback;
  uint64_t t;
  unsigned power, releases, holds, cuts, emergencies, cycles, observations;
  unsigned feedforward_us;
  bool stale, denied, wrong_power, bad_reply, no_ack, refuse_cut, stop_failed;
  bool unstable_last, released_during_transition;
  unsigned stop_injection;
  bool interrupt_handoff;
} f;

static bool passive(void) { return f.cfg.retention == M6_PASSIVE_RETENTION; }
static bool retained(void) {
  return passive() ? !f.v.restrained && !f.v.support_ok : f.v.restrained;
}

// A nonzero sampled pose distinguishes "hold here" from "go to zero".
static const float held_rad[] = {-0.1f, -0.5f, -0.7f, 0.12f, 0.07f, -0.96f};

uint64_t m6_can_now_us(void) { return f.t; }
bool m6_can_start(void) { return !f.power && !f.cycles; }
bool m6_can_posvel_snapshot(m6_cycle_input *out, uint64_t deadline) {
  (void)out;
  (void)deadline;
  return false;
}

static bool read_inputs(void *ctx, m6_site_inputs *v) {
  assert(ctx == &f);
  *v = f.v;
  v->sampled_us = f.stale ? f.s.sample_us : ++f.t;
  v->permit_until_us = f.t + 30000;
  return true;
}
static bool permit(void *ctx, uint32_t epoch, uint32_t tool, uint32_t zone) {
  assert(ctx == &f && epoch == 4 && tool == 2 && zone == 3);
  return !f.denied;
}
static bool take(void *ctx, const m6_group *g, uint64_t deadline) {
  assert(ctx == &f && g == &f.s.group && !f.power && retained() &&
         deadline > f.t);
  f.t += 1700;
  ++f.power;
  f.v.power_confirmed = !f.wrong_power;
  f.v.power_inhibited = false;
  return true;
}
static bool release(void *ctx, uint64_t deadline) {
  assert(f.move.kind != M6_HOLD);
  assert(ctx == &f && !f.releases && f.v.restrained && deadline > f.t);
  ++f.releases;
  f.v.restrained = false;
  if (f.released_during_transition)
    f.v.start = false;
  return true;
}
static bool hold(void *ctx, uint64_t deadline) {
  assert(f.move.kind != M6_HOLD);
  assert(f.t < deadline);
  assert(ctx == &f && !f.holds && f.s.group.motion.phase == LIFT_AT_TARGET);
  ++f.holds;
  return true;
}
static bool cut(void *ctx, uint64_t deadline) {
  assert(f.t < deadline);
  f.t += 1700;
  assert(ctx == &f && retained() && !f.cuts);
  if (passive() && !f.s.hold_after_target)
    assert(f.s.phase == M6_SESSION_SETTLED && !f.releases && !f.holds);
  if (f.move.kind == M6_HOLD)
    assert(!f.holds && !f.releases && f.cycles == 60);
  else if (!f.s.hold_after_target)
    assert(f.holds == (passive() ? 0U : 1U));
  ++f.cuts;
  return !f.refuse_cut;
}
static bool stop(void *ctx) {
  assert(ctx == &f && !f.emergencies);
  ++f.emergencies;
  return !f.stop_failed;
}
static bool effort(void *ctx, const m6_group *g, float ff[6]) {
  assert(ctx == &f && g == &f.s.group);
  f.t += f.feedforward_us;
  for (int i = 0; i < 6; i++)
    ff[i] = 0;
  return true;
}
static void feedback(m6_group const *g, const m6_cycle_input *in,
                     bool powered) {
  m6_cycle_input *r = &f.feedback;
  *r = *in;
  f.t += 100;
  r->now_us = f.t;
  for (int i = 0; i < 6; ++i) {
    m6_axis_input *a = &r->joint[i];
    a->axis = m6_dm_reference[i];
    a->axis.mapping =
        (struct dm_limits){12.5f, i < 3 ? 10 : 30, i < 3 ? 28 : 10};
    a->axis.mode = DM_MIT;
    a->axis.timeout_ticks = 2000;
    a->ratio = i < 3 ? 40 : 10;
    a->received_us = f.t - 60 + i;
    a->output_rad =
        f.move.kind == M6_HOLD ? held_rad[i] : g->motion.target_rad[i];
    if (f.observations && i == 2) {
      if (f.stop_injection == 1) a->output_rad += 0.00015f * f.observations;
      if (f.stop_injection == 2) a->output_rad += 0.001f;
      if (f.stop_injection == 3) a->output_rad += (f.observations % 2 ? 0.0005f : -0.0005f);
      if (f.stop_injection == 4) a->sample.motor.velocity = 0.011f;
      if (f.stop_injection == 5) a->sample.motor.motor_temperature = 60;
      if (f.stop_injection == 6) a->received_us = f.s.stop.last_us;
    }
    a->sample.motor.position = a->output_rad * a->axis.sign;
    if (f.move.kind == M6_HOLD)
      a->pm_rad = a->sample.motor.position;
    if (f.unstable_last && powered && f.cycles == 60 && i == 5)
      a->sample.motor.velocity = 0.02f; // Below speed limit, above stillness.
    a->sample.motor.state = powered ? 1 : 0;
    if (f.stop_injection == 7 && f.observations == 1 && i == 2)
      a->sample.motor.state = 1;
  }
}

bool m6_can_align(m6_group *g, const m6_commissioning *cfg,
                  const kin_model_t *model, const m6_move *move,
                  const m6_cycle_input *in, const m6_site *site, uint64_t end) {
  assert(end > f.t && !f.power && retained());
  f.bus = *site;
  feedback(g, in, false);
  return m6_group_plan(g, cfg, model, move, &f.feedback);
}
bool m6_can_cycle(m6_group *g, const m6_cycle_input *in, bool start,
                  const float ff[6], m6_group_result *r) {
  assert(f.power && !f.cuts && !f.emergencies && f.v.power_confirmed);
  assert(f.bus.permitted(f.bus.context, 4, 2, 3));
  assert(in->cycle_deadline_us == f.s.permit_until_us);
  assert(in->cycle_deadline_us <= f.s.last_tick_us + 5000);
  assert(in->cycle_deadline_us < in->permit_until_us);
  if (f.move.kind == M6_HOLD)
    assert(!start && retained() && !f.v.start && f.cycles < 60);
  if (passive()) assert(!in->support_ok && retained());
  f.cycles++;
  if (f.t + 4287 >= in->cycle_deadline_us) {
    f.t = in->cycle_deadline_us;
    f.bus.stop_all(f.bus.context);
    return false;
  }
  f.t += 2700;
  feedback(g, in, true);
  struct m6_dm_frame frames[6];
  if (!m6_group_tick(g, &f.feedback, start, ff, frames) || f.bad_reply) {
    f.bus.stop_all(f.bus.context);
    return false;
  }
  if (f.move.kind == M6_HOLD)
    for (int i = 0; i < 6; ++i) {
      assert(g->motion.target_rad[i] == held_rad[i]);
      const struct m6_dm_frame *tx = &frames[i];
      assert(tx->id == (unsigned)i + 1 && !tx->flags && tx->len == 8);
      float pm = ((tx->data[0] << 8) | tx->data[1]) / 65535.0f * 25 - 12.5f;
      assert(fabsf(pm - f.feedback.joint[i].pm_rad) <= M6_LIFT_ROUNDING_RAD);
    }
  f.t += 1487;
  *r = (m6_group_result){.confirmed_mask = f.no_ack ? 31 : 63,
                         .attempted_mask = 63};
  return true;
}
bool m6_can_stop_observe(m6_stop_check *s, const m6_group *g,
                         const m6_cycle_input *in, bool inhibited,
                         bool restrained) {
  assert(f.v.power_inhibited && inhibited && retained() && restrained == f.v.restrained &&
         (f.cuts || f.emergencies));
  f.observations++;
  f.t += 2700;
  feedback(g, in, false);
  return m6_stop_observe(s, g, &f.feedback, restrained);
}

static void setup(void) {
  memset(&f, 0, sizeof(f));
  f.t = UINT64_C(0x100000000);
  f.ops = (m6_session_ops){.context = &f,
                           .read = read_inputs,
                           .permitted = permit,
                           .take_power = take,
                           .release_restraint = release,
                           .request_restraint = hold,
                           .withdraw_power = cut,
                           .stop_all = stop,
                           .feedforward = effort,
                           .observation_lead_us = 2800,
                           .stop_window_us = 50000};
  f.v = (m6_site_inputs){.cell_ok = true,
                         .tcp_clear = true,
                         .group_permitted = true,
                         .consent = true,
                         .support_ok = true,
                         .epoch = 4,
                         .tool_revision = 2,
                         .zone_revision = 3,
                         .restrained = true,
                         .power_inhibited = true};
  motion_model(&f.model, 0);
  f.move = (m6_move){.kind = M6_MOVEJ, .duration_ms = 200};
  m6_commissioning *p = &f.cfg;
  p->cell.bounds = (m6_box){{-500, -500, -100}, {500, 500, 500}};
  p->limits.stable_cycles = 3;
  p->limits.settle_timeout_cycles = 8;
  p->epoch = 4;
  p->tool_revision = 2;
  p->zone_revision = 3;
  for (int i = 0; i < 6; i++) {
    f.move.goal[i] = 0.1f;
    p->limits.speed_rad_s[i] = 0.2f;
    p->limits.still_rad_s[i] = 0.01f;
    p->limits.effort_nm[i] = 1;
    p->limits.tracking_rad[i] = 0.01f;
    p->limits.settle_rad[i] = 0.001f;
    p->kp[i] = 12;
    p->kd[i] = 0.5f;
    p->encoder_disagreement_rad[i] = 0.002f;
    p->max_feedforward_nm[i] = 0.8f;
    p->max_effort_step_nm[i] = 0.4f;
    p->max_temperature_c[i] = 60;
  }
}
static bool begin(void) {
  return m6_session_begin(&f.s, &f.ops, &f.cfg, &f.model, &f.move,
                          f.t + 1000000);
}
static enum m6_session_phase tick(void) {
  if (f.s.phase == M6_SESSION_OBSERVING) {
    assert(f.s.next_observation_us > f.t);
    f.t = f.s.next_observation_us;
  } else if (f.s.phase >= M6_SESSION_ALIGNED &&
             f.s.phase < M6_SESSION_INHIBITING) {
    assert(f.t < f.s.last_tick_us + 5000);
    f.t = f.s.last_tick_us + 5000;
  } else
    f.t += 4900;
  return m6_session_tick(&f.s);
}
static void to_hold(void) {
  setup();
  assert(begin());
  assert(tick() == M6_SESSION_ALIGNED && !f.power);
  f.v.arm = true;
  assert(tick() == M6_SESSION_POWERED && f.power == 1 && f.cycles == 0);
  f.v.arm = false;
  assert(tick() == M6_SESSION_HOLD && f.cycles == 1);
}
static void to_target(void) {
  to_hold();
  for (int i = 0; i < 3; i++)
    assert(tick() == M6_SESSION_HOLD);
  f.v.start = true;
  assert(tick() == M6_SESSION_MOVING && f.releases == 1);
  for (int i = 0; i < 42; i++)
    assert(tick() == M6_SESSION_MOVING);
  assert(tick() == M6_SESSION_HANDOFF);
  assert(tick() == M6_SESSION_HANDOFF && !f.cuts && f.holds == 1);
  f.v.restrained = true;
  assert(tick() == M6_SESSION_RESTRAINED && !f.cuts);
  unsigned count = f.cycles;
  assert(tick() == M6_SESSION_INHIBITING && f.cuts == 1 && count == f.cycles);
}

static void setup_hold_only(void) {
  setup();
  f.move = (m6_move){.kind = M6_HOLD, .duration_ms = 300};
}

static void hold_cycles(unsigned count) {
  setup_hold_only();
  assert(begin() && tick() == M6_SESSION_ALIGNED && !f.power);
  f.v.arm = true;
  assert(tick() == M6_SESSION_POWERED && f.power == 1 && !f.cycles);
  f.v.arm = false;
  for (unsigned i = 1; i <= count; ++i) {
    assert(tick() == (i == 60 ? M6_SESSION_RESTRAINED : M6_SESSION_HOLD));
    assert(f.cycles == i && f.v.restrained && !f.holds && !f.releases);
    assert(!f.cuts && !f.emergencies && !f.s.fault);
  }
}

static void test_hold_only(void) {
  setup_hold_only();
  f.ops.request_restraint = NULL;
  f.ops.release_restraint = NULL;
  assert(
      m6_session_begin(&f.s, &f.ops, &f.cfg, &f.model, &f.move, f.t + 300000));
  f.v.arm = true;
  assert(tick() == M6_SESSION_INHIBITING && !f.power && !f.cycles);
  assert(f.s.fault == M6_SESSION_DEADLINE);

  hold_cycles(60);
  assert(tick() == M6_SESSION_INHIBITING && f.cuts == 1 && f.cycles == 60);
  assert(tick() == M6_SESSION_INHIBITING && !f.observations);
  f.v.power_confirmed = false;
  f.v.power_inhibited = true;
  assert(tick() == M6_SESSION_OBSERVING);
  for (int i = 0; i < 5; ++i)
    assert(tick() == M6_SESSION_OBSERVING);
  assert(tick() == M6_SESSION_STOPPED && f.s.stop.disabled_mask == 0x3f);
  assert(f.observations == 6 && f.cycles == 60 && f.power == 1 && f.cuts == 1);
  assert(!f.s.fault && !f.holds && !f.releases && !f.emergencies);
  assert(!begin() && tick() == M6_SESSION_STOPPED);

  for (int i = 0; i < 9; ++i) {
    setup_hold_only();
    if (i < 2)
      f.move.duration_ms = i ? 305 : 295;
    else if (i == 2)
      f.move.goal[5] = NAN;
    else
      f.move.goal[i - 3] = 0.001f;
    assert(!begin() && f.s.fault && !f.power && !f.cycles);
  }
  // Neither control can initiate motion, even after a long stable hold.
  const unsigned counts[] = {0, 30, 59, 60};
  for (unsigned i = 0; i < sizeof(counts) / sizeof(*counts); ++i)
    for (int fault = 0; fault < 2; ++fault) {
      hold_cycles(counts[i]);
      if (fault)
        f.v.start = true;
      else
        f.v.restrained = false;
      assert(tick() == M6_SESSION_INHIBITING && f.s.fault);
      assert(f.emergencies == 1 && !f.holds && !f.releases && !f.cuts);
      assert(f.cycles == counts[i]);
    }

  hold_cycles(59);
  f.unstable_last = true;
  assert(tick() == M6_SESSION_INHIBITING && f.s.fault);
  assert(f.cycles == 60 && f.emergencies == 1 && !f.cuts);
}

static void setup_service(void) {
  setup();
  f.move = (m6_move){.kind = M6_AXIS_STEP, .duration_ms = M6_AXIS_STEP_MS};
  f.move.goal[4] = -M6_AXIS_STEP_DEG;
  f.v.tcp_clear = true;
  f.v.group_permitted = false;
  f.v.permitted_axis = 5;
}

static void test_service(void) {
  for (int i = 0; i < 4; ++i) {
    setup_service();
    if (i == 0) f.v.tcp_clear = false;
    if (i == 1) f.v.permitted_axis = 6;
    if (i == 2) f.move.goal[0] = M6_AXIS_STEP_DEG;
    if (i == 3) f.v.support_ok = false;
    assert(!begin() && !f.power && !f.cycles);
  }
  for (int i = 0; i < 5; ++i) {
    setup_service();
    assert(begin() && tick() == M6_SESSION_ALIGNED);
    f.v.arm = true;
    assert(tick() == M6_SESSION_POWERED);
    f.v.arm = false;
    for (int k = 0; k < 4; k++)
      assert(tick() == M6_SESSION_HOLD);
    f.v.start = true;
    if (i == 4) {
      f.released_during_transition = true;
      assert(tick() == M6_SESSION_INHIBITING);
      assert(f.s.fault == M6_SESSION_TRANSITION && f.emergencies == 1);
      assert(f.releases == 1 && !f.s.group.motion.ticks);
      continue;
    }
    assert(tick() == M6_SESSION_MOVING);
    assert(tick() == M6_SESSION_MOVING);
    if (i == 0) f.v.tcp_clear = false;
    if (i == 1) f.v.permitted_axis = 4;
    if (i == 2) f.v.start = false;
    if (i != 3) {
      unsigned sent = f.cycles;
      assert(tick() == M6_SESSION_INHIBITING);
      assert(f.cycles == sent && f.emergencies == 1 && f.s.fault);
      continue;
    }
    for (int k = 0; k < 170 && f.s.phase == M6_SESSION_MOVING; k++)
      tick();
    assert(f.s.phase == M6_SESSION_HANDOFF && f.holds == 1);
    f.v.restrained = true;
    assert(tick() == M6_SESSION_RESTRAINED);
    assert(tick() == M6_SESSION_INHIBITING && f.cuts == 1);
    f.v.power_confirmed = false;
    f.v.power_inhibited = true;
    assert(tick() == M6_SESSION_OBSERVING);
    for (int k = 0; k < 6; k++) tick();
    assert(f.s.phase == M6_SESSION_STOPPED && !f.emergencies && !f.s.fault);
  }
}

/* Exercise the actual scheduling loop with a synthetic clock and site.
 * No CAN adapter, Zephyr worker or physical input driver is linked here. */
static bool release_group;
static enum m6_session_phase cancel_phase;
static bool cancel_requested(void) {
  return f.s.phase == cancel_phase;
}
static void worker_wakeup(uint64_t due) {
  assert(due > f.t);
  f.t = due;
  f.v.arm = f.s.phase == M6_SESSION_ALIGNED;
  if (f.move.kind != M6_HOLD && f.s.phase == M6_SESSION_HOLD && f.cycles >= 4)
    f.v.start = true;
  if (release_group && f.s.phase == M6_SESSION_MOVING)
    f.v.start = false;
  if (f.s.phase == M6_SESSION_HANDOFF) {
    f.v.restrained = !passive();
    if (f.interrupt_handoff)
      f.v.power_confirmed = false;
  }
  if (f.s.phase == M6_SESSION_INHIBITING) {
    f.v.power_inhibited = true;
    f.v.power_confirmed = false;
    f.v.restrained = !passive();
  }
}

static bool run_job(void) {
  const m6_joint_job job = {.move = f.move,
                            .calibration = f.cfg,
                            .model = f.model,
                            .site = f.ops,
                            .cancel_requested = cancel_requested,
                            .deadline_us = f.t + (f.move.kind == M6_WRIST_FIRST ?
                                                    8000000 : 2000000)};
  return m6_joint_run(&f.s, &job, worker_wakeup);
}

/* Synthetic qualification, intentionally narrow and unrelated to real poses. */
static void setup_passive(void) {
  setup();
  f.v.restrained = f.v.support_ok = false;
  f.ops.release_restraint = f.ops.request_restraint = NULL;
  f.ops.stop_window_us = 120000;
  f.cfg.retention = M6_PASSIVE_RETENTION;
  m6_passive_envelope *e = &f.cfg.passive;
  e->epoch = f.cfg.epoch;
  e->tool_revision = f.cfg.tool_revision;
  e->zone_revision = f.cfg.zone_revision;
  e->observe_us = 50000;
  for (unsigned i = 0; i < 6; ++i) {
    e->min_rad[i] = -1.0f;
    e->max_rad[i] = 0.2f;
    e->max_drift_rad[i] = 0.0008f;
  }
}

static void test_passive(void) {
  for (unsigned n = 0; n < 3; ++n) {
    setup_passive();
    if (n == 1)
      f.move = (m6_move){.kind = M6_HOLD, .duration_ms = M6_HOLD_MS};
    if (n == 2) {
      assert(m6_joint_step(&f.move, 5, -1));
      f.v.permitted_axis = 5;
      f.v.group_permitted = false;
    }
    assert(run_job() && f.s.phase == M6_SESSION_STOPPED);
    assert(f.power == 1 && f.cuts == 1 && !f.holds && !f.releases);
    assert(f.observations >= 10 && f.s.stop.disabled_mask == 63);
    assert(!f.v.support_ok && !f.v.restrained && !f.emergencies);
  }
  for (unsigned i = 0; i < 18; ++i) {
    setup_passive();
    switch (i) {
    case 0:
      f.cfg.retention = M6_EXTERNAL_RESTRAINT;
      break;
    case 1:
      f.cfg.retention = (enum m6_retention_mode)9;
      break;
    case 2:
      ++f.cfg.passive.epoch;
      break;
    case 3:
      ++f.cfg.passive.tool_revision;
      break;
    case 4:
      ++f.cfg.passive.zone_revision;
      break;
    case 5:
      f.cfg.passive.max_drift_rad[1] = NAN;
      break;
    case 6:
      f.cfg.passive.max_drift_rad[2] = 0.0011f;
      break;
    case 7:
      f.cfg.passive.max_rad[3] = 0.012f;
      break; // endpoint + error
    case 8:
      f.cfg.passive.observe_us = 20000;
      break;
    case 9:
      f.ops.stop_window_us = 59000;
      break;
    case 10:
      f.v.support_ok = true;
      break;
    case 11:
      f.v.restrained = true;
      break;
    case 12:
      f.ops.request_restraint = hold;
      break;
    case 13:
      f.ops.stop_all = NULL;
      break;
    case 14:
      f.v.power_inhibited = false;
      break;
    case 15:
      f.v.tcp_clear = false;
      break;
    case 16:
      f.v.consent = false;
      break;
    case 17:
      motion_model(&f.model, 10);
      break;
    }
    assert(!run_job() && f.s.fault && !f.power && !f.cycles);
  }
  for (unsigned i = 1; i <= 7; ++i) {
    setup_passive();
    f.stop_injection = i;
    assert(!run_job() && f.s.phase == M6_SESSION_UNCONFIRMED);
    assert(f.cuts == 1 && f.emergencies == 1 && f.s.fault == M6_SESSION_STOP);
  }
  setup_passive();
  f.interrupt_handoff = true;
  assert(!run_job() && !f.cuts && f.s.fault && f.emergencies == 1);
  setup_passive();
  release_group = true;
  assert(!run_job() && f.emergencies == 1 && !f.cuts && f.s.fault);
  release_group = false;
}

static void test_joint_program(void) {
  for (cancel_phase = M6_SESSION_ALIGNED; cancel_phase <= M6_SESSION_MOVING;
       ++cancel_phase) {
    setup();
    assert(!run_job() && f.s.fault == M6_SESSION_STOP && f.emergencies == 1);
    assert(f.s.phase == M6_SESSION_STOPPED && f.s.stop.disabled_mask == 63);
    if (cancel_phase == M6_SESSION_ALIGNED)
      assert(!f.power && !f.cycles);
    if (cancel_phase == M6_SESSION_MOVING)
      assert(f.cycles == 5);
  }
  cancel_phase = M6_SESSION_LOCKED;
  for (unsigned axis = 1; axis <= 6; ++axis)
    for (int sign = -1; sign <= 1; sign += 2) {
      setup_service();
      assert(m6_joint_step(&f.move, axis, sign));
      f.v.permitted_axis = axis;
      assert(run_job() && f.s.phase == M6_SESSION_STOPPED);
      assert(f.s.service_axis == axis && !f.s.joint_group);
      assert(f.releases == 1 && f.cuts == 1 && f.holds == 1);
      for (unsigned j = 0; j < 6; ++j) {
        float deg = axis == j + 1 ? sign * M6_AXIS_STEP_DEG : 0;
        assert(fabsf(f.s.group.motion.target_rad[j] - deg * RAD_PER_DEG) <
               1e-6f);
      }
      assert(!run_job() && f.power == 1);
    }
  setup();
  const float target[] = {0.15f, -0.10f, 0.20f, -0.25f, 0.30f, -0.35f};
  assert(!m6_wrist_first_target(&f.move, target, 4300));
  assert(m6_wrist_first_target(&f.move, target, 6000));
  assert(run_job() && !f.s.service_axis && f.s.joint_group);
  assert(f.releases == 1 && f.power == 1 && f.cuts == 1 && f.holds == 1);
  setup();
  f.v.group_permitted = false;
  assert(m6_wrist_first_target(&f.move, target, 6000));
  assert(!run_job() && !f.power && !f.cycles);
  setup();
  assert(m6_joint_target(&f.move, target, 800));
  assert(run_job() && !f.s.service_axis && f.s.joint_group);
  for (unsigned j = 0; j < 6; ++j)
    assert(fabsf(f.s.group.motion.target_rad[j] - target[j] * RAD_PER_DEG) <
           1e-6f);
  setup_hold_only();
  assert(run_job() && !f.releases && f.cycles == 60);
  for (int i = 0; i < 8; ++i) {
    setup();
    switch (i) {
    case 0: f.v.group_permitted = false; break;
    case 1: f.v.tcp_clear = false; break;
    case 2: f.v.permitted_axis = 1; break;
    case 3: f.ops.stop_all = NULL; break;
    case 4: f.ops.feedforward = NULL; break;
    case 5: f.move.goal[4] = NAN; break;
    case 6: f.move.kind = M6_LIFT; break;
    case 7: f.v.support_ok = false; break;
    }
    assert(!run_job() && !f.power && !f.cycles && f.s.fault);
  }
  setup();
  release_group = true;
  assert(!run_job() && f.emergencies == 1 && f.s.fault == M6_SESSION_INPUT);
  assert(f.s.phase == M6_SESSION_STOPPED && f.cycles == 5 && !f.cuts);
  release_group = false;
  setup();
  assert(begin());
  f.v.arm = true;
  assert(tick() == M6_SESSION_POWERED);
  f.v.arm = false;
  for (int i = 0; i < 4; ++i)
    assert(tick() == M6_SESSION_HOLD);
  f.s.deadline_us = f.t + 200000;
  f.v.start = true;
  assert(tick() == M6_SESSION_INHIBITING &&
         f.s.fault == M6_SESSION_DEADLINE && !f.releases);
}

static void test_move_timeout(void) {
  for (int mid_cycle = 0; mid_cycle <= 1; ++mid_cycle) {
    to_hold();
    for (int i = 0; i < 3; ++i)
      assert(tick() == M6_SESSION_HOLD);
    f.v.start = true;
    assert(tick() == M6_SESSION_MOVING);
    unsigned count = f.cycles;
    f.s.group.motion.motion_deadline_us =
        f.s.last_tick_us + 5000 + (mid_cycle ? 1500 : 0);
    assert(tick() == M6_SESSION_INHIBITING);
    assert(f.s.fault == M6_SESSION_MOVE_TIMEOUT && f.emergencies == 1);
    assert(f.cycles == count + mid_cycle && f.s.stop_requested);
    assert(f.s.group.motion.phase == LIFT_STOP_REQUIRED);
    // The stop request alone must not be reported as confirmed.
    for (int i = 0; i < 12; ++i)
      tick();
    assert(f.s.phase == M6_SESSION_UNCONFIRMED && f.emergencies == 1);
    assert(f.s.fault == M6_SESSION_MOVE_TIMEOUT && f.cycles == count + mid_cycle);
  }
}

static void test_indefinite_target_hold(void) {
  setup_passive();
  assert(begin());
  assert(tick() == M6_SESSION_ALIGNED && !f.power);
  f.v.arm = true;
  assert(tick() == M6_SESSION_POWERED && f.power == 1 && f.cycles == 0);
  f.v.arm = false;
  assert(tick() == M6_SESSION_HOLD && f.cycles == 1);
  f.s.hold_after_target = true;
  for (int i = 0; i < 3; ++i)
    assert(tick() == M6_SESSION_HOLD);
  f.v.start = true;
  assert(tick() == M6_SESSION_MOVING);
  for (int i = 0; i < 43; ++i)
    assert(tick() == (i == 42 ? M6_SESSION_HANDOFF : M6_SESSION_MOVING));
  unsigned cycles = f.cycles;
  for (int i = 0; i < 100; ++i)
    assert(tick() == M6_SESSION_HANDOFF);
  assert(f.cycles > cycles && !f.cuts && !f.emergencies && !f.s.fault);
  f.v.start = false;
  assert(tick() == M6_SESSION_INHIBITING && f.cuts == 1 && !f.s.fault);
}

int main(void) {
  test_move_timeout();
  test_indefinite_target_hold();
  test_passive();
  test_joint_program();
  test_service();
  test_hold_only();
  to_target();
  unsigned sent = f.cycles;
  assert(tick() == M6_SESSION_INHIBITING && !f.observations);
  f.v.power_confirmed = false;
  f.v.power_inhibited = true;
  assert(tick() == M6_SESSION_OBSERVING);
  for (int i = 0; i < 5; i++)
    assert(tick() == M6_SESSION_OBSERVING);
  assert(tick() == M6_SESSION_STOPPED);
  assert(!f.s.fault && !f.emergencies && f.cycles == sent);
  assert(!begin() && tick() == M6_SESSION_STOPPED);
  for (int i = 0; i < 6; ++i) {
    setup();
    switch (i) {
    case 0:
      f.v.arm = true;
      break;
    case 1:
      f.v.start = true;
      break;
    case 2:
      f.ops.stop_all = NULL;
      break;
    case 3:
      f.cfg.kp[3] = 0;
      break;
    case 4:
      f.v.power_inhibited = false;
      break;
    case 5:
      f.v.restrained = false;
      break;
    }
    assert(!begin() && f.s.fault && !f.power && !begin());
  }
  setup();
  assert(begin());
  f.v.arm = true;
  f.wrong_power = true;
  assert(tick() == M6_SESSION_INHIBITING && !f.cycles && f.emergencies);
  setup();
  assert(begin());
  uint64_t lease = f.s.permit_until_us;
  for (int i = 0; i < 4; i++)
    assert(tick() == M6_SESSION_ALIGNED && f.s.permit_until_us == lease);
  f.v.arm = true;
  assert(tick() == M6_SESSION_INHIBITING && !f.power);
  to_hold();
  f.t = f.s.last_tick_us + 5600;
  assert(m6_session_tick(&f.s) == M6_SESSION_INHIBITING &&
         f.s.fault == M6_SESSION_DEADLINE);
  to_hold();
  f.feedforward_us = 712; // Plus 1 us sampling and 4287 us CAN = 5000.
  assert(tick() == M6_SESSION_INHIBITING && f.emergencies == 1);
  assert(f.t == f.s.last_tick_us + 5000 && f.cycles == 2);
  to_hold();
  f.s.permit_until_us = f.s.last_tick_us + 9000;
  assert(tick() == M6_SESSION_INHIBITING && f.emergencies == 1);
  assert(f.t == f.s.last_tick_us + 4000 && f.cycles == 2);
  to_hold();
  f.feedforward_us = 4999;
  assert(tick() == M6_SESSION_INHIBITING && f.emergencies == 1);
  assert(f.t == f.s.last_tick_us + 5000 && f.cycles == 1);
  for (int i = 0; i < 12; ++i) {
    to_hold();
    switch (i) {
    case 0:
      f.v.start = true;
      break; // before stable window
    case 1:
      f.v.support_ok = false;
      break;
    case 2:
      f.v.tool_revision++;
      break;
    case 3:
      f.v.consent = false;
      break;
    case 4:
      f.v.restrained = false;
      break;
    case 5:
      f.v.power_confirmed = false;
      break;
    case 6:
      f.stale = true;
      break;
    case 7:
      f.bad_reply = true;
      break;
    case 8:
      f.no_ack = true;
      break;
    case 9:
      f.denied = true;
      break;
    case 10:
      f.stop_failed = true;
      m6_session_abort(&f.s);
      break;
    case 11:
      f.s.permit_until_us = f.s.last_tick_us + 5000;
      break;
    }
    assert(tick() == M6_SESSION_INHIBITING && f.emergencies == 1 &&
           !f.releases);
    sent = f.cycles;
    m6_session_abort(&f.s);
    assert(!begin() && f.s.fault && f.s.stop_accepted == !f.stop_failed);
    f.t += 60000;
    assert(tick() == M6_SESSION_UNCONFIRMED && !f.observations &&
           f.cycles == sent);
  }
  to_hold();
  for (int i = 0; i < 3; ++i)
    assert(tick() == M6_SESSION_HOLD);
  f.v.start = true;
  f.no_ack = true;
  assert(tick() == M6_SESSION_INHIBITING && !f.releases && f.emergencies == 1);
  to_target();
  f.v.power_confirmed = false;
  f.v.power_inhibited = true;
  assert(tick() == M6_SESSION_OBSERVING);
  f.v.restrained = false;
  assert(tick() == M6_SESSION_UNCONFIRMED && f.emergencies == 1);
}
