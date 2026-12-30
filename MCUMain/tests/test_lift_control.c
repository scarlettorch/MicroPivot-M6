/* SPDX-License-Identifier: Apache-2.0 */
/* Pure supervisor tests. Synthetic limits and perfect one-step feedback are
 * test fixtures only. No CAN code, ports, hardware clocks or drive enables. */
#include "lift_audit.h"
#include "lift_control.h"
#include <assert.h>
#include <math.h>
#include <string.h>

enum {
  PERIOD = M6_LIFT_PERIOD_MS * 1000,
  STEPS = M6_LIFT_DURATION_MS / M6_LIFT_PERIOD_MS
};
static const float q0[] = {0.83046f * RAD_PER_DEG,  -46.87316f * RAD_PER_DEG,
                           75.84605f * RAD_PER_DEG, 2.6601f * RAD_PER_DEG,
                           58.84454f * RAD_PER_DEG, -55.61954f * RAD_PER_DEG};
static const float sentinel[] = {11, 12, 13, 14, 15, 16};

typedef struct {
  lift_control ctl;
  lift_feedback fb;
  float out[6];
} rig;

static lift_limits test_limits(void) {
  lift_limits l = {.stable_cycles = 4, .settle_timeout_cycles = 12};
  for (int i = 0; i < 6; ++i) {
    l.speed_rad_s[i] = 0.2f;
    l.effort_nm[i] = 2;
    l.tracking_rad[i] = 0.01f;
    l.settle_rad[i] = 0.001f;
    l.still_rad_s[i] = 0.005f;
  }
  return l;
}

static void reset(rig *r) {
  *r = (rig){.fb = {.now_us = UINT32_MAX - 2 * PERIOD,
                    .epoch = 13,
                    .consent = true,
                    .cell_ok = true,
                    .support_ok = true}};
  for (int i = 0; i < 6; ++i) {
    r->fb.device_ok[i] = true;
    r->fb.timeout_ticks[i] = 2000;
  }
  memcpy(r->out, q0, sizeof(q0));
}

static void init(rig *r) {
  reset(r);
  lift_limits l = test_limits();
  assert(lift_begin(&r->ctl, q0, &l, r->fb.epoch));
  assert(r->ctl.phase == LIFT_HOLD);
}

static void feedback(rig *r) {
  r->fb.now_us += PERIOD;
  r->fb.permit_until_us = r->fb.now_us + 3 * PERIOD;
  memcpy(r->fb.q_rad, r->out, sizeof(r->out));
  for (int i = 0; i < 6; ++i)
    r->fb.response_us[i] = r->fb.now_us - (6 - i) * 100;
}

static void cycle(rig *r, bool start) {
  feedback(r);
  assert(lift_cycle(&r->ctl, &r->fb, start, r->out));
}

static void start_track(rig *r) {
  init(r);
  for (unsigned n = 0; n < r->ctl.limits.stable_cycles + 1; ++n) {
    cycle(r, false);
    assert(r->ctl.phase == LIFT_HOLD);
    assert(!memcmp(q0, r->out, sizeof(q0)));
  }
  cycle(r, true);
  assert(r->ctl.phase == LIFT_TRACK);
  assert(!memcmp(q0, r->out, sizeof(q0)));
}

static void reject(rig *r, bool start, enum lift_fault fault, unsigned axis) {
  memcpy(r->out, sentinel, sizeof(sentinel));
  assert(!lift_cycle(&r->ctl, &r->fb, start, r->out));
  assert(!memcmp(sentinel, r->out, sizeof(sentinel)));
  assert(r->ctl.phase == LIFT_STOP_REQUIRED && r->ctl.fault == fault);
  assert(r->ctl.axis == axis && r->ctl.epoch == 0);
  // A fresh heartbeat, valid measurements and a new epoch cannot restart it.
  rig good;
  init(&good);
  feedback(&good);
  assert(!lift_cycle(&r->ctl, &good.fb, false, r->out));
  assert(!lift_begin(&r->ctl, q0, &good.ctl.limits, good.fb.epoch + 1));
  assert(!memcmp(sentinel, r->out, sizeof(sentinel)));
  assert(r->ctl.fault == fault && r->ctl.axis == axis);
}

static void test_plan(void) {
  rig r = {0};
  assert(!lift_cycle(&r.ctl, &r.fb, true, r.out));
  assert(r.ctl.phase == LIFT_LOCKED);
  lift_limits missing = {0}, l = test_limits();
  assert(!lift_begin(&r.ctl, q0, &missing, 13));
  assert(r.ctl.fault == LIFT_CONFIG);
  for (int i = 0; i < 6; ++i) {
    lift_control bad = {0};
    lift_limits limits = l;
    limits.effort_nm[i] = NAN;
    assert(!lift_begin(&bad, q0, &limits, 13));
    assert(bad.fault == LIFT_CONFIG && bad.axis == (unsigned)i + 1);
    float invalid[6];
    memcpy(invalid, q0, sizeof(q0));
    invalid[i] = INFINITY;
    bad = (lift_control){0};
    assert(!lift_begin(&bad, invalid, &l, 13));
    assert(bad.fault == LIFT_PLAN && bad.axis == (unsigned)i + 1);
  }
  lift_control slow = {0};
  l.speed_rad_s[1] = l.still_rad_s[1];
  assert(!lift_begin(&slow, q0, &l, 13));
  assert(slow.fault == LIFT_PLAN && slow.axis == 2);
}

static void test_hold_and_permit(void) {
  rig r;
  init(&r);
  feedback(&r);
  reject(&r, true, LIFT_PERMIT, 0); // A start edge before settling.
  init(&r);
  for (unsigned i = 0; i < r.ctl.limits.stable_cycles; ++i)
    cycle(&r, false);
  r.fb.velocity_rad_s[5] = 2 * r.ctl.limits.still_rad_s[5];
  cycle(&r, false);
  assert(r.ctl.stable == 0);
  r.fb.velocity_rad_s[5] = 0;
  feedback(&r);
  reject(&r, true, LIFT_PERMIT, 0);
  for (int fault = 0; fault < 7; ++fault) {
    start_track(&r);
    feedback(&r);
    switch (fault) {
    case 0:
      r.fb.consent = false;
      break;
    case 1:
      r.fb.support_ok = false;
      break;
    case 2:
      r.fb.cell_ok = false;
      break;
    case 3:
      ++r.fb.epoch;
      break;
    case 4:
      r.fb.permit_until_us = r.fb.now_us;
      break;
    case 5:
      // At the expiry tick a new lease cannot retroactively cover the gap.
      r.fb.permit_until_us = r.fb.now_us + PERIOD;
      assert(lift_cycle(&r.ctl, &r.fb, false, r.out));
      feedback(&r);
      break;
    case 6:
      break; // Duplicate start during tracking.
    }
    reject(&r, fault == 6, LIFT_PERMIT, 0);
  }
}

static void test_feedback(void) {
  rig r;
  for (int i = 0; i < 6; ++i) {
    for (int fault = 0; fault < 10; ++fault) {
      start_track(&r);
      feedback(&r);
      enum lift_fault expected = LIFT_FEEDBACK;
      switch (fault) {
      case 0:
        r.fb.timeout_ticks[i] = 0;
        break;
      case 1:
        r.fb.device_ok[i] = false;
        break;
      case 2:
        r.fb.response_us[i] = r.fb.now_us + 1;
        break;
      case 3:
        r.fb.response_us[i] = r.fb.now_us - PERIOD;
        break;
      case 4:
        r.fb.response_us[i] = r.ctl.previous_response_us[i];
        break;
      case 5:
        r.fb.q_rad[i] = NAN;
        break;
      case 6:
        r.fb.velocity_rad_s[i] = -INFINITY;
        break;
      case 7:
        r.fb.effort_nm[i] = NAN;
        expected = LIFT_OVERLOAD;
        break;
      case 8:
        r.fb.effort_nm[i] = -r.ctl.limits.effort_nm[i];
        expected = LIFT_OVERLOAD;
        break;
      case 9:
        r.fb.q_rad[i] += 2 * r.ctl.limits.tracking_rad[i];
        expected = LIFT_TRACKING;
        break;
      }
      reject(&r, false, expected, i + 1);
    }
  }
  start_track(&r);
  feedback(&r);
  r.fb.now_us += 1000;
  reject(&r, false, LIFT_DEADLINE, 0);
  start_track(&r);
  feedback(&r);
  r.fb.now_us = r.ctl.last_us;
  reject(&r, false, LIFT_DEADLINE, 0);
}

static void test_trajectory(void) {
  rig r;
  start_track(&r);
  kin_model_t model;
  motion_model(&model, 0);
  float begin[6], tcp[6];
  motion_fk(&model, q0, begin);
  float prev_z = begin[2];
  for (int k = 1; k <= STEPS; ++k) {
    cycle(&r, false);
    assert(r.ctl.phase == (k < STEPS ? LIFT_TRACK : LIFT_SETTLE));
    motion_fk(&model, r.out, tcp);
    assert(hypotf(tcp[0] - begin[0], tcp[1] - begin[1]) < 0.01f);
    assert(tcp[2] >= prev_z - 0.001f);
    prev_z = tcp[2];
    for (int j = 3; j < 6; ++j)
      assert(fabsf(tcp[j] - begin[j]) < 0.01f);
  }
  assert(fabsf(tcp[2] - begin[2] - 5) < 0.01f);

  rig drifting = r;
  drifting.fb.velocity_rad_s[1] = 2 * drifting.ctl.limits.still_rad_s[1];
  for (unsigned n = 1; n < drifting.ctl.limits.settle_timeout_cycles; ++n) {
    cycle(&drifting, false);
    assert(drifting.ctl.phase == LIFT_SETTLE);
  }
  feedback(&drifting);
  reject(&drifting, false, LIFT_SETTLE_TIMEOUT, 0);

  for (unsigned n = 1; n < r.ctl.limits.stable_cycles; ++n) {
    cycle(&r, false);
    assert(r.ctl.phase == LIFT_SETTLE);
  }
  cycle(&r, false);
  assert(r.ctl.phase == LIFT_AT_TARGET);
  float end[6];
  memcpy(end, r.out, sizeof(end));
  cycle(&r, false);
  assert(!memcmp(end, r.out, sizeof(end)));
  rig replay = r;
  feedback(&replay);
  reject(&replay, true, LIFT_PERMIT, 0);
  feedback(&r);
  r.fb.velocity_rad_s[3] = 2 * r.ctl.limits.still_rad_s[3];
  reject(&r, false, LIFT_TRACKING, 0);
}

static void test_stop_and_clock(void) {
  rig r;
  start_track(&r);
  feedback(&r);
  r.fb.now_us -= 500;
  for (int i = 0; i < 6; ++i)
    r.fb.response_us[i] -= 500;
  assert(lift_cycle(&r.ctl, &r.fb, false, r.out));
  feedback(&r);
  r.fb.now_us += 500;
  assert(lift_cycle(&r.ctl, &r.fb, false, r.out));
  m6_abort_move(&r.ctl);
  m6_abort_move(&r.ctl);
  feedback(&r);
  reject(&r, false, LIFT_PERMIT, 0);
  start_track(&r);
  feedback(&r);
  r.fb.now_us -= 501;
  reject(&r, false, LIFT_DEADLINE, 0);
  m6_abort_move(&r.ctl);
  assert(r.ctl.fault == LIFT_DEADLINE);
}

static void test_motion_kinds(void) {
  kin_model_t model;
  motion_model(&model, 35);
  lift_limits limits = test_limits();
  float start[6], goal[6], wanted_q[6];
  motion_fk(&model, q0, start);
  for (int i = 0; i < 6; ++i)
    wanted_q[i] = q0[i] + (i % 2 ? 1 : -1) * RAD_PER_DEG;
  motion_fk(&model, wanted_q, goal);
  const enum m6_move_kind kinds[] = {M6_MOVEJ, M6_MOVEP, M6_MOVEL_XYZ,
                                     M6_MOVEL_POSE};
  for (unsigned j = 0; j < sizeof(kinds) / sizeof(kinds[0]); ++j) {
    m6_move move = {.kind = kinds[j], .duration_ms = 2000};
    for (int i = 0; i < 6; ++i)
      move.goal[i] =
          move.kind == M6_MOVEJ ? wanted_q[i] / RAD_PER_DEG : goal[i];
    rig r;
    reset(&r);
    assert(m6_begin_move(&r.ctl, &model, q0, &limits, &move, r.fb.epoch));
    assert(!m6_begin_move(&r.ctl, &model, q0, &limits, &move, r.fb.epoch));
    for (unsigned i = 0; i < limits.stable_cycles; ++i)
      cycle(&r, false);
    cycle(&r, true);
    for (unsigned i = 0; i < move.duration_ms / M6_LIFT_PERIOD_MS; ++i)
      cycle(&r, false);
    assert(r.ctl.phase == LIFT_SETTLE);
    float actual[6];
    motion_fk(&model, r.out, actual);
    for (int i = 0; i < 6; ++i) {
      if (move.kind == M6_MOVEJ)
        assert(fabsf(r.out[i] - wanted_q[i]) < 1e-6f);
      float expected = move.kind == M6_MOVEL_XYZ && i >= 3 ? start[i] : goal[i];
      assert(fabsf(actual[i] - expected) < 0.012f);
    }
  }
  for (int invalid = 0; invalid < 6; ++invalid) {
    lift_control ctl = {0};
    m6_move move = {.kind = M6_MOVEJ, .duration_ms = 2000};
    switch (invalid) {
    case 0:
      move.duration_ms++;
      break;
    case 1:
      move.duration_ms = 120005;
      break;
    case 2:
      move.goal[1] = NAN;
      break;
    case 3:
      move.kind = (enum m6_move_kind)99;
      break;
    case 4:
      move.kind = M6_MOVEP;
      memcpy(move.goal, goal, sizeof(move.goal));
      move.goal[3] += 360;
      break;
    case 5:
      move.kind = M6_MOVEL_POSE;
      memcpy(move.goal, goal, sizeof(move.goal));
      move.goal[5] -= 360;
      break;
    }
    assert(!m6_begin_move(&ctl, &model, q0, &limits, &move, 13));
    assert(ctl.phase == LIFT_STOP_REQUIRED);
  }
}

static void test_wrist_first(void) {
  kin_model_t model;
  motion_model(&model, 0);
  lift_limits l = test_limits();
  m6_move m = {.kind = M6_WRIST_FIRST, .duration_ms = 34300};
  const unsigned mid = (M6_WRIST_LEAD_MS + M6_WRIST_SETTLE_MS) /
                       M6_LIFT_PERIOD_MS;
  for (int i = 0; i < 6; i++)
    m.goal[i] = q0[i] / RAD_PER_DEG + (i == 4 ? 2.f : -1.f);
  assert(m6_wrist_duration_ms(q0, m.goal) == 34300);
  float far[6];
  memcpy(far, q0, sizeof(far));
  far[4] = -55 * RAD_PER_DEG;
  m.duration_ms = m6_wrist_duration_ms(far, m.goal);
  assert(m.duration_ms > 34300 && m.duration_ms % 5 == 0);
  lift_control extended = {0};
  lift_limits standard = l;
  standard.speed_rad_s[4] = .5f;
  assert(m6_begin_move(&extended, &model, far, &standard, &m, 1));
  assert(extended.wrist_ready > mid);
  far[4] = NAN;
  assert(!m6_wrist_duration_ms(far, m.goal));
  m.duration_ms = 34300;
  for (int unstable = 0; unstable <= 1; ++unstable) {
    rig r;
    reset(&r);
    assert(m6_begin_move(&r.ctl, &model, q0, &l, &m, r.fb.epoch));
    for (unsigned i = 0; i < l.stable_cycles; ++i)
      cycle(&r, false);
    cycle(&r, true);
    for (unsigned i = 1; i <= mid; ++i) {
      cycle(&r, false);
      for (unsigned j = 0; j < 6; ++j)
        if (j != 4)
          assert(r.out[j] == q0[j]);
      if (i >= M6_WRIST_LEAD_MS / M6_LIFT_PERIOD_MS)
        assert(r.out[4] == r.ctl.path.q[2][4]);
    }
    if (unstable) {
      feedback(&r);
      r.fb.velocity_rad_s[4] = 2 * l.still_rad_s[4];
      reject(&r, false, LIFT_SETTLE_TIMEOUT, 0);
      continue;
    }
    for (unsigned i = mid + 1; i <= r.ctl.steps + l.stable_cycles; ++i) {
      cycle(&r, false);
      assert(r.out[4] == r.ctl.path.q[2][4]);
    }
    assert(r.ctl.phase == LIFT_AT_TARGET);
  }
}

static void test_absolute_timeout(void) {
  assert(!m6_move_budget_ms(0) && !m6_move_budget_ms(101));
  assert(!m6_move_budget_ms(120005) && !m6_move_budget_ms(UINT32_MAX));
  assert(m6_move_budget_ms(100) == 10100);
  assert(m6_move_budget_ms(20005) == 30010);
  assert(m6_move_budget_ms(34300) == 51450);
  assert(m6_move_budget_ms(120000) == 180000);
  rig r;
  start_track(&r);
  assert(r.ctl.motion_deadline_us == r.fb.now_us + 13000000);
  feedback(&r);
  r.ctl.motion_deadline_us = r.fb.now_us;
  reject(&r, false, LIFT_MOVE_TIMEOUT, 0);

  // A live, moving measurement can keep settling unfinished. Allow a long
  // settling window in this fixture to exercise the real, unmodified budget.
  start_track(&r);
  uint64_t end = r.ctl.motion_deadline_us;
  r.ctl.limits.settle_timeout_cycles = 5000;
  while (r.ctl.phase == LIFT_TRACK)
    cycle(&r, false);
  r.fb.velocity_rad_s[4] = 2 * r.ctl.limits.still_rad_s[4];
  while (r.fb.now_us + PERIOD < end) {
    cycle(&r, false);
    assert(r.ctl.phase == LIFT_SETTLE && r.ctl.motion_deadline_us == end);
  }
  feedback(&r);
  assert(r.fb.now_us == end);
  reject(&r, false, LIFT_MOVE_TIMEOUT, 0);

  init(&r);
  r.fb.now_us = UINT64_MAX - 100000;
  for (unsigned i = 0; i < r.ctl.limits.stable_cycles; ++i)
    cycle(&r, false);
  feedback(&r);
  reject(&r, true, LIFT_MOVE_TIMEOUT, 0);
}

static void test_schedule_drift(void) {
  for (int jitter = -500; jitter <= 500; jitter += 1000) {
    rig r;
    start_track(&r);
    r.fb.now_us += jitter;
    cycle(&r, false);
    r.fb.now_us += jitter;
    feedback(&r);
    reject(&r, false, LIFT_DEADLINE, 0);
  }
}

int main(void) {
  test_plan();
  test_hold_and_permit();
  test_feedback();
  test_trajectory();
  test_stop_and_clock();
  test_schedule_drift();
  test_absolute_timeout();
  test_motion_kinds();
  test_wrist_first();
  return 0;
}
