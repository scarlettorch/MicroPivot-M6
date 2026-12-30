/* SPDX-License-Identifier: Apache-2.0 */
/* Offline only. Limits, gains and feedback are synthetic. One alignment
 * replays a disabled-arm capture. No transport or drive-power operations. */
#include "group_io.h"
#include "../firmware/src/station.h"
#include "retention.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

enum { PERIOD = M6_LIFT_PERIOD_MS * 1000 };
typedef struct {
  m6_group group;
  m6_commissioning calibration;
  kin_model_t model;
  m6_move move;
  m6_cycle_input in;
  float ff[6];
  struct m6_dm_frame frames[6];
} fixture;

static void init(fixture *f) {
  *f = (fixture){.move = {.kind = M6_MOVEJ, .duration_ms = 1000}};
  motion_model(&f->model, 0);
  m6_commissioning *p = &f->calibration;
  p->cell.bounds = (m6_box){{-500, -500, -100}, {500, 500, 500}};
  m6_cycle_input *in = &f->in;
  p->limits.stable_cycles = 4;
  p->limits.settle_timeout_cycles = 10;
  p->tool_revision = in->tool_revision = 2;
  p->zone_revision = in->zone_revision = 3;
  p->epoch = in->epoch = 4;
  in->consent = in->cell_ok = in->support_ok = true;
  in->now_us = 100000;
  in->permit_until_us = in->now_us + 3 * PERIOD;
  for (int i = 0; i < 6; ++i) {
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
    m6_axis_input *a = &in->joint[i];
    a->axis = m6_dm_reference[i];
    a->axis.mapping =
        (struct dm_limits){12.5f, i < 3 ? 10 : 30, i < 3 ? 28 : 10};
    a->axis.mode = DM_MIT;
    a->axis.timeout_ticks = 2000;
    a->ratio = i < 3 ? 40 : 10;
    a->received_us = in->now_us - (6 - i) * 100;
    a->output_rad = (i - 2) * 0.1f;
    a->pm_rad = a->sample.motor.position = 0.4f + i * 0.1f;
    f->move.goal[i] = a->output_rad / RAD_PER_DEG + 1;
  }
}

static bool plan(fixture *f) {
  return m6_group_plan(&f->group, &f->calibration, &f->model, &f->move, &f->in);
}

static bool tick(fixture *f, bool start) {
  return m6_group_tick(&f->group, &f->in, start, f->ff, f->frames);
}

static void advance(fixture *f) {
  f->in.now_us += PERIOD;
  f->in.permit_until_us = f->in.now_us + 3 * PERIOD;
  f->in.cycle_deadline_us = f->in.now_us + PERIOD - 600;
  for (int i = 0; i < 6; ++i) {
    m6_axis_input *a = &f->in.joint[i];
    a->sample.motor.state = 1;
    a->received_us = f->in.now_us - (6 - i) * 100;
  }
}

static void fail_tick(fixture *f) {
  // Even a failure during packing of the sixth command must leave all six
  // caller frames unchanged. A latched fault must not generate more output.
  struct m6_dm_frame before[6];
  memset(f->frames, 0xa7, sizeof(f->frames));
  memcpy(before, f->frames, sizeof(before));
  float last_ff[6], last_encoded_ff[6];
  memcpy(last_ff, f->group.previous_ff, sizeof(last_ff));
  memcpy(last_encoded_ff, f->group.previous_encoded_ff, sizeof(last_encoded_ff));
  assert(!tick(f, false));
  assert(f->group.motion.phase == LIFT_STOP_REQUIRED);
  assert(f->group.motion.fault != LIFT_OK);
  assert(!memcmp(before, f->frames, sizeof(before)));
  assert(!memcmp(last_ff, f->group.previous_ff, sizeof(last_ff)));
  assert(!memcmp(last_encoded_ff, f->group.previous_encoded_ff,
                 sizeof(last_encoded_ff)));
  fixture clean;
  init(&clean);
  advance(&clean);
  assert(!m6_group_tick(&f->group, &clean.in, false, clean.ff, f->frames));
  assert(!memcmp(before, f->frames, sizeof(before)));
}

static void test_encoded_output_tracking(void) {
  // PM=0 rounds up half a count. XOUT and MIT both track the original
  // hold, and MIT also tracks the encoded hold. Only XOUT can fail here.
  for (int i = 4; i <= 5; ++i) {
    for (int outside = 0; outside <= 1; ++outside) {
      fixture f;
      init(&f);
      m6_axis_input *a = &f.in.joint[i];
      a->pm_rad = a->sample.motor.position = 0;
      assert(plan(&f));
      advance(&f);
      f.ff[0] = 0.1f;
      int sign = a->axis.sign;
      float lag = outside ? 0.0099f : 0.0097f;
      float q0 = a->output_rad;
      a->output_rad -= sign * lag;
      a->sample.motor.position = -0.009f;
      const float limit = f.calibration.limits.tracking_rad[i];
      assert(f.group.codes.position[0][i] == 32768);
      float pos = 32768 / 65535.0f * 25 - 12.5f;
      assert(lag < limit && fabsf(pos - a->sample.motor.position) < limit);
      assert((fabsf(q0 + sign * pos - a->output_rad) > limit) == outside);
      if (outside) {
        fail_tick(&f);
        assert(f.group.motion.fault == LIFT_TRACKING);
        assert(f.group.motion.axis == (unsigned)i + 1);
      } else {
        assert(tick(&f, false));
      }
    }
  }
}

static void test_trajectory(void) {
  fixture f;
  init(&f);
  assert(!tick(&f, false)); // Locked at boot.
  assert(plan(&f));
  assert(f.group.motion.phase == LIFT_HOLD);
  assert(!plan(&f));
  float start[6], pm[6];
  for (int i = 0; i < 6; ++i) {
    start[i] = f.in.joint[i].output_rad;
    pm[i] = f.in.joint[i].pm_rad;
    f.ff[i] = 0.1f;
  }
  unsigned hold = f.calibration.limits.stable_cycles;
  unsigned steps = f.move.duration_ms / 5;
  for (unsigned k = 0; k <= hold + steps + hold; ++k) {
    advance(&f);
    assert(tick(&f, k == hold));
    if (k < hold)
      assert(f.group.motion.phase == LIFT_HOLD);
    if (k == hold)
      assert(f.group.motion.phase == LIFT_TRACK);
    if (k == hold + steps)
      assert(f.group.motion.phase == LIFT_SETTLE);
    for (int i = 0; i < 6; ++i) {
      m6_axis_input *a = &f.in.joint[i];
      const struct m6_dm_frame *frame = &f.frames[i];
      assert(frame->len == 8 && !frame->flags && frame->id == (unsigned)i + 1);
      const uint8_t *d = frame->data;
      float pos = ((d[0] << 8) | d[1]) / 65535.0f * 25 - 12.5f;
      float tau =
          (((d[6] & 15) << 8) | d[7]) / 4095.0f * 2 * a->axis.mapping.torque -
          a->axis.mapping.torque;
      int sign = i == 4 ? -1 : 1;
      assert(fabsf(tau - sign * f.ff[i]) <
             2 * a->axis.mapping.torque / 4095 + 1e-6f);
      if (k <= hold)
        assert(fabsf(pos - pm[i]) < M6_LIFT_ROUNDING_RAD);
      if (k >= hold + steps)
        assert(fabsf(pos - (pm[i] + sign * RAD_PER_DEG)) <
               M6_LIFT_ROUNDING_RAD);
      // Reconstruct synthetic feedback independently from each MIT field.
      a->sample.motor.position = pos;
      a->sample.motor.torque = tau;
      a->output_rad = start[i] + sign * (pos - pm[i]);
    }
  }
  assert(f.group.motion.phase == LIFT_AT_TARGET);
  for (int i = 0; i < 6; ++i)
    assert(fabsf(f.in.joint[i].output_rad - start[i] - RAD_PER_DEG) <
           M6_LIFT_ROUNDING_RAD);
  assert(f.in.joint[4].sample.motor.position < pm[4]); // J5 reversed.
  advance(&f);
  f.in.consent = false;
  fail_tick(&f);
}

// build/readings/wrist-v13-20261222-233636/lift-actual.json
// The measured PM and signed XOUT are distinct coordinates at alignment.
static const float lift_deg[] = {-9.19655f, -42.27745f, 86.33258f,
                                 0.61185f,  51.41986f,  -55.63253f};
static const float lift_pm[] = {-0.15838814f,  -0.73303747f, 1.4986795f,
                                0.0077315569f, -0.90945959f, -0.98527431f};
static const int lift_sign[] = {1, 1, 1, 1, -1, 1};
static const unsigned hold_code[] = {32352, 30846, 36696, 32788, 30383, 30185};

static void init_lift(fixture *f, float q0[6]) {
  init(f);
  f->move = (m6_move){.kind = M6_LIFT, .duration_ms = 3000};
  assert(motion_joints(&f->model, lift_deg, q0));
  for (int i = 0; i < 6; ++i) {
    m6_axis_input *a = &f->in.joint[i];
    assert(a->axis.sign == lift_sign[i]);
    a->output_rad = q0[i];
    a->pm_rad = lift_pm[i];
    a->sample.motor.position = hold_code[i] / 65535.0f * 25 - 12.5f;
  }
}

static float mixed_z(const kin_model_t *model, const float prev[6],
                     const float next[6], unsigned mask) {
  float q[6], tcp[6];
  for (int i = 0; i < 6; ++i)
    q[i] = mask & (1U << i) ? next[i] : prev[i];
  motion_fk(model, q, tcp);
  return tcp[2];
}

// Last disabled sample in verify-arm-20261223-0049. Only the starting
// coordinates are measured. All subsequent feedback is a software echo.
static void test_slow_line_position_fields(void) {
  const float initial[] = {-5.96068f, -29.93639f, -39.48841f,
                           6.6088f,   3.97712f,   -55.65762f};
  const float pm[] = {-0.10287833f, -0.51775908f, -0.6789639f,
                      0.11240554f,  -0.06237793f, -0.9853124f};
  fixture f;
  init(&f);
  float q0[6], tcp[6];
  assert(motion_joints(&f.model, initial, q0));
  motion_fk(&f.model, q0, tcp);
  f.move = (m6_move){.kind = M6_MOVEL_XYZ,
                     .duration_ms = 6000,
                     .goal = {tcp[0], tcp[1], tcp[2] + 1}};
  for (int i = 0; i < 6; ++i) {
    f.in.joint[i].output_rad = q0[i];
    f.in.joint[i].pm_rad = f.in.joint[i].sample.motor.position = pm[i];
  }
  assert(plan(&f));
  const unsigned start = f.calibration.limits.stable_cycles;
  const unsigned end = start + 1200;
  float actual[6], tip[6];
  for (unsigned n = 0; n <= end + start; ++n) {
    advance(&f);
    assert(tick(&f, n == start));
    for (int i = 0; i < 6; ++i) {
      m6_axis_input *axis = &f.in.joint[i];
      int sign = lift_sign[i];
      float ref = f.group.motion.target_rad[i];
      float expected = pm[i] + sign * (ref - q0[i]);
      unsigned code = (f.frames[i].data[0] << 8) | f.frames[i].data[1];
      assert(code == (unsigned)floorf((expected + 12.5f) / 25 * 65535 + 0.5f));
      assert(code > 0 && code < 65535);
      if (n <= start)
        assert(code == f.group.codes.position[0][i]);
      float pos = code / 65535.0f * 25 - 12.5f;
      actual[i] = q0[i] + sign * (pos - pm[i]);
      assert(fabsf(actual[i] - ref) <= M6_LIFT_ROUNDING_RAD);
      axis->output_rad = actual[i];
      axis->sample.motor.position = pos;
    }
  }
  motion_fk(&f.model, actual, tip);
  assert(fabsf(tip[2] - tcp[2] - 1) < 0.1f);
  assert(f.group.motion.phase == LIFT_AT_TARGET);
}

static void test_position_preflight(void) {
  fixture f;
  init(&f);
  f.calibration.limits.settle_rad[0] = 1e-7f;
  assert(!plan(&f) && f.group.motion.fault == LIFT_PLAN);
  init(&f);
  // Endpoint inside the float limits but rounded to a forbidden rail code.
  f.in.joint[0].pm_rad = f.in.joint[0].sample.motor.position =
      12.49995f - RAD_PER_DEG;
  assert(!plan(&f) && f.group.motion.fault == LIFT_PLAN);
  init(&f);
  assert(plan(&f));
  f.group.codes.position[0][5] ^= 1;
  advance(&f);
  fail_tick(&f);
}

static void test_lift_capture(void) {
  fixture f;
  float q0[6], prev[6], origin[6], tcp[6];
  init_lift(&f, q0);
  memcpy(prev, q0, sizeof(prev));
  motion_fk(&f.model, q0, origin);
  assert(fabsf(origin[2] - 6.69185f) < 0.001f);
  assert(plan(&f) && f.group.motion.phase == LIFT_HOLD);
  assert(f.group.motion.steps == 600);
  const unsigned stable = f.calibration.limits.stable_cycles;
  const unsigned end = stable + 600;
  unsigned samples = 0;
  // Include the start edge (t=0), all 600 increments and repeated copies
  // of both endpoint frames through HOLD, SETTLE and AT_TARGET.
  for (unsigned k = 0; k <= end + stable + 1; ++k) {
    advance(&f);
    assert(tick(&f, k == stable));
    if (k < stable)
      assert(f.group.motion.phase == LIFT_HOLD);
    else if (k < end)
      assert(f.group.motion.phase == LIFT_TRACK);
    else if (k < end + stable)
      assert(f.group.motion.phase == LIFT_SETTLE);
    else
      assert(f.group.motion.phase == LIFT_AT_TARGET);
    if (k >= stable && k <= end)
      ++samples;
    unsigned n = k < stable ? 0 : k > end ? 600 : k - stable;
    float ref[6], next[6];
    motion_sample(&f.group.motion.path, n * 5 / 1000.0f, ref);
    for (int i = 0; i < 6; ++i) {
      m6_axis_input *a = &f.in.joint[i];
      const struct m6_dm_frame *frame = &f.frames[i];
      assert(frame->id == (unsigned)i + 1 && !frame->flags && frame->len == 8);
      const uint8_t *d = frame->data;
      float pm = lift_pm[i] + lift_sign[i] * (ref[i] - q0[i]);
      float code = (pm + 12.5f) / 25.0f * 65535.0f;
      unsigned actual = (d[0] << 8) | d[1];
      assert(actual == (unsigned)floorf(code + 0.5f));
      if (!n)
        assert(actual == hold_code[i]);
      // Ideal tracking of the actual wire code, not the unquantized target.
      struct m6_dm_frame rx = {
          .len = 8, .data = {0x10 | frame->id, d[0], d[1], 0x80, 8, 0, 25, 26}};
      assert(!m6_dm_feedback(&a->axis, &rx, &a->sample));
      float position = actual / 65535.0f * 25 - 12.5f;
      assert(a->sample.motor.position == position);
      next[i] = q0[i] + lift_sign[i] * (position - lift_pm[i]);
      assert(fabsf(next[i] - ref[i]) < 0.000193f);
      a->output_rad = next[i];
    }
    for (unsigned mask = 0; mask < 64; ++mask)
      assert(mixed_z(&f.model, prev, next, mask) >= origin[2]);
    motion_fk(&f.model, next, tcp);
    assert(hypotf(tcp[0] - origin[0], tcp[1] - origin[1]) < 0.1f);
    memcpy(prev, next, sizeof(prev));
  }
  assert(samples == 601);
  assert(fabsf(tcp[2] - origin[2] - 5) < 0.1f);
  assert(f.in.joint[4].sample.motor.position < lift_pm[4]);
  assert(f.in.joint[4].output_rad > q0[4]);
}

static void test_lift_mixed_start(void) {
  fixture f;
  float q0[6], held[6];
  init_lift(&f, q0);
  // Same nearest codes, but a small change in J3's alignment makes the
  // J3-only corner dip. No in-order prefix (even the full group) dips.
  f.in.joint[2].pm_rad -= 0.00009f;
  for (int i = 0; i < 6; ++i) {
    const m6_axis_input *a = &f.in.joint[i];
    float code = (a->pm_rad + 12.5f) / 25.0f * 65535.0f;
    assert((unsigned)floorf(code + 0.5f) == hold_code[i]);
    held[i] = q0[i] + lift_sign[i] * (a->sample.motor.position - a->pm_rad);
  }
  float z0 = mixed_z(&f.model, q0, held, 0);
  for (unsigned n = 1; n <= 6; ++n)
    assert(mixed_z(&f.model, q0, held, (1U << n) - 1) >= z0);
  assert(mixed_z(&f.model, q0, held, 1U << 2) < z0 - 0.003f);
  assert(!plan(&f));
  assert(f.group.motion.phase == LIFT_STOP_REQUIRED);
  assert(f.group.motion.fault == LIFT_PLAN);
  advance(&f);
  fail_tick(&f);
}

static void test_alignment(void) {
  fixture f;
  init(&f);
  assert(!m6_group_plan(&f.group, NULL, &f.model, &f.move, &f.in));
  for (int n = 0; n < 22; ++n) {
    init(&f);
    m6_axis_input *j = &f.in.joint[5];
    m6_commissioning *p = &f.calibration;
    switch (n) {
    case 0:
      p->kp[5] = 0;
      break;
    case 1:
      p->kd[5] = NAN;
      break;
    case 2:
      p->max_temperature_c[5] = 0;
      break;
    case 3:
      p->max_effort_step_nm[5] = 0;
      break;
    case 4:
      p->max_feedforward_nm[5] = p->limits.effort_nm[5];
      break;
    case 5:
      p->encoder_disagreement_rad[5] = 0;
      break;
    case 6:
      j->axis.mode = DM_POSITION;
      break;
    case 7:
      j->axis.timeout_ticks = 0;
      break;
    case 8:
      j->sample.motor.state = 1;
      break;
    case 9:
      j->pm_rad = NAN;
      break;
    case 10:
      j->pm_rad += 0.01f;
      break;
    case 11:
      j->sample.motor.velocity = 0.1f;
      break;
    case 12:
      j->sample.motor.position = j->pm_rad = 12.499f;
      break;
    case 13:
      j->output_rad = INFINITY;
      break;
    case 14:
      f.in.now_us = f.in.permit_until_us;
      break;
    case 15:
      p->epoch = f.in.epoch = 0;
      break;
    case 16:
      p->limits.effort_nm[5] = j->axis.mapping.torque;
      break;
    case 17:
      p->kp[5] = 0.001f;
      break;
    case 18:
      p->kd[5] = 0.0001f;
      break;
    case 19:
      p->limits.still_rad_s[5] = 0.005f; // Below the wrist's 12-bit floor.
      break;
    case 20:
      p->cell = (m6_workcell){0};
      break;
    case 21:
      p->cell.count = 1;
      p->cell.keepouts[0] = p->cell.bounds;
      break;
    }
    assert(!plan(&f));
    assert(f.group.motion.phase == LIFT_STOP_REQUIRED);
    assert(!tick(&f, false));
  }
}

static void test_interlocks(void) {
  for (int n = 0; n < 11; ++n) {
    fixture f;
    init(&f);
    assert(plan(&f));
    advance(&f);
    if (n != 0) {
      assert(tick(&f, false));
      advance(&f);
    }
    switch (n) {
    case 0: // Renewed after preparation's original deadline.
      f.in.now_us = f.group.prepare_deadline_us;
      f.in.permit_until_us = f.in.now_us + PERIOD;
      for (int i = 0; i < 6; ++i)
        f.in.joint[i].received_us = f.in.now_us - 100;
      break;
    case 1:
      f.in.cell_ok = false;
      break;
    case 2:
      f.in.support_ok = false;
      break;
    case 3:
      f.in.consent = false;
      break;
    case 4:
      ++f.in.tool_revision;
      break;
    case 5:
      ++f.in.zone_revision;
      break;
    case 6:
      ++f.in.epoch;
      break;
    case 7:
      f.in.permit_until_us = f.in.now_us;
      break;
    case 8:
      f.in.now_us += 1000;
      break;
    case 9:
      f.in.now_us -= PERIOD;
      break;
    case 10:
      f.in.now_us -= 500;
      for (int i = 0; i < 6; ++i)
        f.in.joint[i].received_us -= 500;
      f.in.joint[5].received_us = f.group.motion.last_us;
      break;
    }
    fail_tick(&f);
  }
}

static void test_axis_faults(void) {
  for (int i = 0; i < 6; ++i) {
    for (int n = 0; n < 21; ++n) {
      fixture f;
      init(&f);
      assert(plan(&f));
      advance(&f);
      assert(tick(&f, false));
      advance(&f);
      m6_axis_input *j = &f.in.joint[i];
      switch (n) {
      case 0:
        j->axis.id = 0;
        break;
      case 1:
        j->axis.master = 1;
        break;
      case 2:
        j->axis.sign *= -1;
        break;
      case 3:
        j->axis.mode = DM_PVT;
        break;
      case 4:
        j->axis.mapping.velocity += 1;
        break;
      case 5:
        j->axis.timeout_ticks = 0;
        break;
      case 6:
        j->ratio += 1;
        break;
      case 7:
        j->sample.motor.state = 0;
        break;
      case 8:
        j->sample.motor.motor_temperature = 60;
        break;
      case 9:
        j->sample.motor.mos_temperature = 60;
        break;
      case 10:
        j->received_us = 0;
        break;
      case 11:
        j->received_us = f.in.now_us - PERIOD;
        break;
      case 12:
        j->received_us = f.in.now_us + 1;
        break;
      case 13:
        j->sample.motor.torque = -1;
        break;
      case 14:
        j->sample.motor.velocity = 0.25f;
        break;
      case 15:
        j->output_rad += 0.005f;
        break; // PM unchanged.
      case 16: // Consistent encoders, but too far from the held pose.
        j->output_rad += 0.02f;
        j->sample.motor.position += j->axis.sign * 0.02f;
        break;
      case 17:
        f.ff[i] = NAN;
        break;
      case 18:
        f.ff[i] = 0.41f;
        break; // Step only.
      case 19:
        f.ff[i] = 0.81f;
        break;
      case 20:
        j->sample.motor.torque = -0.7f;
        break; // PD effort mismatch.
      }
      fail_tick(&f);
      assert(f.group.motion.axis == (unsigned)i + 1);
    }
  }
}

typedef struct {
  uint64_t now, deadline;
  unsigned attempts, fault_at, stops;
  enum m6_bus_fault inject;
  enum { NORMAL, VELOCITY_DRIFT, POSITION_DRIFT } drift;
  bool permit;
} mock_bus;

typedef struct {
  uint64_t now, deadline;
  unsigned attempts, stops;
  bool permit;
  float pm[6], pdes[6], vdes[6];
  float vel[6];
} posvel_bus;

static uint64_t clock_us(void *ctx) { return ((mock_bus *)ctx)->now; }

static bool permit(void *ctx, uint32_t epoch, uint32_t tool, uint32_t zone) {
  assert(epoch == 4 && tool == 2 && zone == 3);
  return ((mock_bus *)ctx)->permit;
}

static void request_stop(void *ctx) { ++((mock_bus *)ctx)->stops; }

static bool exchange(void *ctx, const struct m6_dm_frame *tx,
                     struct m6_dm_frame *rx, uint64_t deadline) {
  mock_bus *bus = ctx;
  assert(!bus->stops && bus->permit && bus->now < deadline);
  assert(deadline <= bus->deadline && tx->id == bus->attempts + 1);
  assert(!tx->flags && tx->len == 8);
  ++bus->attempts;
  bus->now += 100;
  // Feedback with position copied from the command, near-zero speed/effort.
  *rx = (struct m6_dm_frame){
      .len = 8,
      .data = {0x10 | tx->id, tx->data[0], tx->data[1], 0x80, 0x08, 0, 25, 26}};
  if (bus->attempts == bus->fault_at) {
    switch (bus->inject) {
    case M6_BUS_EXCHANGE:
      return false;
    case M6_BUS_GUARD:
      bus->permit = false;
      break;
    case M6_BUS_DEADLINE:
      bus->now = deadline;
      break;
    case M6_BUS_FEEDBACK:
      if (bus->drift == VELOCITY_DRIFT)
        rx->data[4] |= 0x10; // Wrist 2049 = 0.02198 rad/s.
      else if (bus->drift == POSITION_DRIFT)
        rx->data[2] ^= 4; // Four counts = 0.001526 rad.
      else
        rx->data[0] ^= 1;
      break;
    default:
      assert(0);
    }
  }
  return true;
}

static uint64_t posvel_clock_us(void *ctx) {
  return ((posvel_bus *)ctx)->now;
}

static bool posvel_permit(void *ctx, uint32_t epoch, uint32_t tool,
                          uint32_t zone) {
  assert(epoch == 4 && tool == 2 && zone == 3);
  return ((posvel_bus *)ctx)->permit;
}

static void posvel_request_stop(void *ctx) { ++((posvel_bus *)ctx)->stops; }

static bool posvel_exchange(void *ctx, const struct m6_dm_frame *tx,
                            struct m6_dm_frame *rx, uint64_t deadline) {
  posvel_bus *bus = ctx;
  assert(!bus->stops && bus->permit && bus->now < deadline);
  assert(deadline <= bus->deadline);
  assert(tx->id == 0x100U + bus->attempts + 1);
  assert(!tx->flags && tx->len == 8);
  unsigned axis = bus->attempts++;
  bus->pdes[axis] = dm_bits_float(tx->data[0] | (uint32_t)tx->data[1] << 8 |
                                  (uint32_t)tx->data[2] << 16 |
                                  (uint32_t)tx->data[3] << 24);
  bus->vdes[axis] = dm_bits_float(tx->data[4] | (uint32_t)tx->data[5] << 8 |
                                  (uint32_t)tx->data[6] << 16 |
                                  (uint32_t)tx->data[7] << 24);
  float vrange = axis < 3 ? 10.0f : 30.0f;
  unsigned vcode = (unsigned)floorf(
      (bus->vel[axis] + vrange) / (2.0f * vrange) * 4095.0f + 0.5f);
  assert(vcode > 0 && vcode < 4095);
  unsigned code = (unsigned)floorf(
      (bus->pm[axis] + 12.5f) / 25.0f * 65535.0f + 0.5f);
  assert(code > 0 && code < 65535);
  *rx = (struct m6_dm_frame){
      .len = 8,
      .data = {0x10 | (axis + 1), (uint8_t)(code >> 8), (uint8_t)code,
               (uint8_t)(vcode >> 4),
               (uint8_t)(((vcode & 15) << 4) | 8), 0, 25, 26}};
  bus->now += 100;
  return true;
}

static void init_posvel(fixture *f) {
  init(f);
  m6_commissioning *p = &f->calibration;
  p->control_mode = DM_POSITION;
  p->limits.stable_cycles = 2;
  for (int i = 0; i < 6; ++i) {
    m6_axis_input *a = &f->in.joint[i];
    a->axis.mode = DM_POSITION;
    p->limits.tracking_rad[i] = 0.010f;
    p->limits.settle_rad[i] = 0.005f;
    p->limits.still_rad_s[i] = 0.050f;
    p->limits.speed_rad_s[i] = 0.200f;
    p->encoder_disagreement_rad[i] = 0.010f;
    p->posvel_speed_rad_s[i] = 0.200f;
    p->posvel_accel_rad_s2[i] = 0.200f;
    p->posvel_decel_rad_s2[i] = 0.200f;
    p->posvel_arrive_rad[i] = 0.005f;
    p->posvel_still_rad_s[i] = 0.050f;
    f->move.goal[i] = a->output_rad / RAD_PER_DEG + 1.0f;
  }
}

static void run_posvel(posvel_bus *bus, fixture *f, bool start,
                       m6_group_result *r) {
  bus->now = f->in.now_us;
  bus->deadline = f->in.cycle_deadline_us;
  bus->attempts = bus->stops = 0;
  m6_group_io io = {bus, posvel_clock_us, posvel_permit, posvel_exchange,
                    posvel_request_stop};
  assert(m6_group_exchange(&f->group, &f->in, start, f->ff, &io, r));
  assert(bus->attempts == 6 && !bus->stops && r->confirmed_mask == 0x3f);
}

static void set_posvel_feedback(posvel_bus *bus, fixture *f,
                                const float target[6],
                                const float pm0[6], const float q0[6],
                                float wrist_offset, float xout_drift,
                                float velocity) {
  for (int i = 0; i < 6; ++i) {
    m6_axis_input *a = &f->in.joint[i];
    a->output_rad = target[i] + xout_drift;
    a->sample.motor.velocity = velocity;
    a->sample.velocity_rad_s = a->axis.sign * velocity;
    a->sample.motor.torque = 0;
    a->sample.effort_nm = 0;
    float pm = pm0[i] + a->axis.sign * (target[i] - q0[i]);
    if (i == 3)
      pm += wrist_offset;
    a->sample.motor.position = pm;
    bus->pm[i] = pm;
    bus->vel[i] = velocity;
  }
}

static void test_posvel_handoff_uses_xout(void) {
  fixture f;
  init_posvel(&f);
  assert(plan(&f));
  float q0[6], pm0[6];
  for (int i = 0; i < 6; ++i) {
    q0[i] = f.in.joint[i].output_rad;
    pm0[i] = f.group.pm0[i];
  }
  posvel_bus bus = {.permit = true};
  for (int i = 0; i < 6; ++i)
    bus.pm[i] = pm0[i];
  m6_group_result r;

  advance(&f);
  run_posvel(&bus, &f, true, &r);
  assert(f.group.motion.phase == LIFT_TRACK);
  for (int i = 0; i < 6; ++i) {
    float expected = pm0[i] + f.in.joint[i].axis.sign *
                                  (f.group.motion.path.q[1][i] - q0[i]);
    assert(fabsf(bus.pdes[i] - expected) < 1e-5f);
    assert(bus.vdes[i] > 0 &&
           bus.vdes[i] <= f.calibration.posvel_speed_rad_s[i]);
  }

  for (int stable = 0; stable < 3; ++stable) {
    advance(&f);
    set_posvel_feedback(&bus, &f, f.group.motion.path.q[1], pm0, q0,
                        0.008f, 0, 0);
    run_posvel(&bus, &f, false, &r);
  }
  // J4's PM feedback is 0.008 rad behind XOUT: inside the encoder
  // disagreement allowance, outside posvel_arrive_rad (0.005 rad). The
  // output encoder reached the target and must authorize the handoff.
  assert(f.group.motion.phase == LIFT_AT_TARGET);

  advance(&f);
  set_posvel_feedback(&bus, &f, f.group.motion.path.q[1], pm0, q0,
                      0.008f, 0.0002f, 0);
  run_posvel(&bus, &f, false, &r);
  // A small output-shaft settling inside the hold tracking envelope is
  // legitimate and must not be judged against the tighter arrival window.
  assert(f.group.motion.phase == LIFT_AT_TARGET);

  advance(&f);
  set_posvel_feedback(&bus, &f, f.group.motion.path.q[1], pm0, q0,
                      0.008f, 0, 0);
  f.in.joint[3].output_rad += 0.002f;
  f.in.joint[3].sample.motor.velocity = 0.060f;
  bus.vel[3] = 0.060f;
  bus.now = f.in.now_us;
  bus.deadline = f.in.cycle_deadline_us;
  bus.attempts = bus.stops = 0;
  m6_group_io io = {&bus, posvel_clock_us, posvel_permit, posvel_exchange,
                    posvel_request_stop};
  assert(!m6_group_exchange(&f.group, &f.in, false, f.ff, &io, &r));
  assert(r.reason == M6_BUS_FEEDBACK && r.axis == 4 && bus.stops == 1);
}

static void test_posvel_recovers_from_outside_limit(void) {
  fixture f;
  init_posvel(&f);
  m6_axis_input *j2 = &f.in.joint[1];
  j2->output_rad = 80.0f * RAD_PER_DEG; // Above the 75 degree model limit.
  f.move.duration_ms = 12000;
  f.move.goal[1] = 60.0f;
  assert(plan(&f));
  assert(f.group.recovering);
  assert(f.group.motion.path.q[0][1] > f.model.joints[1].maximum);
  assert(f.group.motion.path.q[1][1] >= f.model.joints[1].minimum &&
         f.group.motion.path.q[1][1] <= f.model.joints[1].maximum);

  float q0[6], pm0[6];
  for (int i = 0; i < 6; ++i) {
    q0[i] = f.group.motion.path.q[0][i];
    pm0[i] = f.group.pm0[i];
  }
  posvel_bus bus = {.permit = true};
  memcpy(bus.pm, pm0, sizeof(pm0));
  m6_group_result r;

  advance(&f);
  run_posvel(&bus, &f, false, &r);
  assert(f.group.motion.phase == LIFT_HOLD && f.group.recovering);

  advance(&f);
  run_posvel(&bus, &f, true, &r);
  assert(f.group.motion.phase == LIFT_TRACK && f.group.recovering);

  // Small settling at the outside mechanical stop is tolerated during
  // recovery, but still bounded by the normal per-axis settle envelope.
  advance(&f);
  set_posvel_feedback(&bus, &f, q0, pm0, q0, 0, 0, 0);
  f.in.joint[1].output_rad += 0.004f;
  f.in.joint[1].sample.motor.position += 0.004f;
  bus.pm[1] += 0.004f;
  run_posvel(&bus, &f, false, &r);
  assert(f.group.recovering);

  advance(&f);
  set_posvel_feedback(&bus, &f, f.group.motion.path.q[1], pm0, q0, 0, 0, 0);
  run_posvel(&bus, &f, false, &r);
  assert(!f.group.recovering && f.group.motion.phase == LIFT_TRACK);

  // The recovery is one-way: a target still outside the normal range is
  // rejected rather than accepted as a new normal operating pose.
  fixture bad;
  init_posvel(&bad);
  bad.in.joint[1].output_rad = 80.0f * RAD_PER_DEG;
  bad.move.duration_ms = 12000;
  bad.move.goal[1] = 85.0f;
  assert(!plan(&bad));
  assert(bad.group.motion.fault == LIFT_PLAN);
}

static void test_posvel_measured_j3_home(void) {
  fixture f;
  init_posvel(&f);
  const float current[] = {-93.901f, 13.269f, 121.149f, 18.395f, 44.740f, 86.811f};
  const float home[] = {-89.675f, 67.932f, 90.f, 15.f, 63.042f, 100.f};
  m6_commissioning *p = &f.calibration;
  p->retention = M6_PASSIVE_RETENTION;
  p->posvel_fixed_target = true;
  f.in.support_ok = false;
  p->passive.epoch = p->epoch;
  p->passive.tool_revision = p->tool_revision;
  p->passive.zone_revision = p->zone_revision;
  p->passive.observe_us = 1200000;
  f.move.duration_ms = 8000;
  for (int i = 0; i < 6; ++i) {
    p->passive.command_bounds[i] = true;
    p->passive.min_rad[i] = f.model.joints[i].minimum;
    p->passive.max_rad[i] = f.model.joints[i].maximum;
    p->passive.max_drift_rad[i] = .005f;
    p->posvel_fixed_arrive_rad[i] = .005f;
    f.in.joint[i].output_rad = current[i] * RAD_PER_DEG;
    f.move.goal[i] = home[i];
  }
  p->passive.min_rad[2] = -110.f * RAD_PER_DEG;
  p->passive.max_rad[2] = 110.f * RAD_PER_DEG;
  p->passive.min_rad[3] = -140.f * RAD_PER_DEG;
  p->passive.max_rad[3] = 140.f * RAD_PER_DEG;
  p->passive.max_rad[5] = 100.f * RAD_PER_DEG;
  assert(plan(&f) && f.group.recovering);
  assert(f.group.motion.path.q[0][2] == f.in.joint[2].output_rad);
  advance(&f);
  assert(tick(&f, false) && f.group.recovering);
  advance(&f);
  assert(tick(&f, true) && f.group.recovering);
  assert(f.group.posvel_goal_pm[2] < f.in.joint[2].pm_rad);
}

static void test_posvel_asymmetric_lower_edge(void) {
  fixture f;
  init_posvel(&f);
  m6_commissioning *p = &f.calibration;
  p->retention = M6_PASSIVE_RETENTION;
  f.in.support_ok = false;
  p->passive.epoch = p->epoch;
  p->passive.tool_revision = p->tool_revision;
  p->passive.zone_revision = p->zone_revision;
  p->passive.observe_us = 1200000;
  for (int i = 0; i < 6; ++i) {
    p->passive.min_rad[i] = -1.f;
    p->passive.max_rad[i] = 1.f;
    p->passive.max_drift_rad[i] = .005f;
  }
  // J4 starts at +0.1 rad, near the positive lower limit. Increasing
  // the angle by one degree moves into the allowed interval.
  p->passive.min_rad[3] = .095f;
  fixture bad = f;
  bad.move.goal[3] -= 2.f;
  assert(!plan(&bad));
  // A J4 recovery must not allow a different joint to leave its own
  // Flash interval. This drift is small enough to pass normal tracking.
  fixture edge = f;
  edge.calibration.passive.command_bounds[3] = true;
  edge.calibration.passive.min_rad[3] = 0.f;
  edge.calibration.passive.max_rad[3] = 90.f * RAD_PER_DEG;
  edge.move.goal[3] = 0.f;
  fixture outside = edge;
  outside.move.goal[3] = -.001f;
  assert(!plan(&outside));
  assert(plan(&edge) && !edge.group.recovering);
  advance(&edge);
  assert(tick(&edge, false));
  fixture drift = f;
  drift.calibration.passive.inset_rad = .001f;
  drift.calibration.passive.min_rad[5] = .297f;
  assert(plan(&drift));
  advance(&drift);
  drift.in.joint[5].output_rad -= .006f;
  assert(!tick(&drift, false));
  assert(drift.group.motion.fault == LIFT_WORKCELL);
  assert(plan(&f) && f.group.recovering);
}

// Repeated level points kept J4=0 while XOUT settled at +0.217 and
// +0.112 deg. Re-anchoring PM at each new pose walks the wrist past zero.
static void test_fixed_retarget_keeps_motor_goal(void) {
  fixture f;
  init_posvel(&f);
  m6_commissioning *p = &f.calibration;
  p->posvel_fixed_target = true;
  p->retention = M6_PASSIVE_RETENTION;
  f.in.support_ok = false;
  p->passive.epoch = p->epoch;
  p->passive.tool_revision = p->tool_revision;
  p->passive.zone_revision = p->zone_revision;
  p->passive.observe_us = 1200000;
  for (int i = 0; i < 6; ++i) {
    p->passive.min_rad[i] = -1.f;
    p->passive.max_rad[i] = 1.f;
    p->passive.max_drift_rad[i] = .005f;
  }
  p->passive.command_bounds[3] = true;
  p->passive.min_rad[3] = 0;
  f.move.goal[3] = 0;
  assert(plan(&f));
  advance(&f);
  assert(tick(&f, true));
  uint8_t original[8];
  memcpy(original, f.frames[3].data, sizeof(original));
  float pm = f.group.pm0[3] - f.group.motion.path.q[0][3];
  const float residual[] = {.21723f, .11161f};
  for (int n = 0; n < 2; ++n) {
    for (int i = 0; i < 6; ++i) {
      m6_axis_input *a = &f.in.joint[i];
      float q = f.group.motion.path.q[1][i];
      a->pm_rad = a->sample.motor.position = i == 3 ? pm :
          f.group.pm0[i] + a->axis.sign * (q - f.group.motion.path.q[0][i]);
      a->output_rad = q + (i == 3 ? residual[n] * RAD_PER_DEG : 0.f);
    }
    for (int k = 0; k < 4; ++k) {
      advance(&f);
      assert(tick(&f, false));
    }
    assert(f.group.motion.phase == LIFT_AT_TARGET);
    f.move.goal[0] += 1.f;
    assert(m6_group_replan_posvel(&f.group, &f.move, &f.in, f.in.now_us));
    advance(&f);
    assert(tick(&f, true));
    assert(!memcmp(original, f.frames[3].data, sizeof(original)));
  }
  // A genuinely different target must move the axis.
  f.in.joint[0].output_rad = f.group.motion.path.q[1][0];
  f.in.joint[0].pm_rad = f.in.joint[0].sample.motor.position =
      f.group.pm0[0] + (f.group.motion.path.q[1][0] - f.group.motion.path.q[0][0]);
  for (int k = 0; k < 4; ++k) {
    advance(&f);
    assert(tick(&f, false));
  }
  assert(f.group.motion.phase == LIFT_AT_TARGET);
  fixture stale = f;
  stale.in.joint[3].pm_rad += .012f;
  stale.in.joint[3].sample.motor.position = stale.in.joint[3].pm_rad;
  assert(!m6_group_replan_posvel(&stale.group, &stale.move, &stale.in, stale.in.now_us));
  f.move.goal[3] = .5f;
  assert(m6_group_replan_posvel(&f.group, &f.move, &f.in, f.in.now_us));
  advance(&f);
  assert(tick(&f, true));
  assert(memcmp(original, f.frames[3].data, sizeof(original)));
  f.in.joint[3].output_rad = -.001f * RAD_PER_DEG;
  advance(&f);
  assert(!tick(&f, false));
  assert(f.group.motion.fault == LIFT_WORKCELL && f.group.motion.axis == 4);
  assert(f.group.limit_axis == 4 && f.group.limit_q_rad == f.in.joint[3].output_rad);
}

static void test_posvel_return_after_sag(void) {
  fixture f;
  init_posvel(&f);
  const float q[] = {-67.29f, -15.61f, 120.33f, 15.36f, 49.43f, -85.04f};
  const float h[] = {-91.89492f, 58.74285f, 74.65324f, -2.27389f, 69.46178f, -83.08146f};
  f.move.duration_ms = 8000;
  f.calibration.cell = trip_cell;
  f.calibration.posvel_fixed_target = true;
  for (int i = 0; i < 6; ++i) {
    f.in.joint[i].output_rad = q[i] * RAD_PER_DEG;
    f.move.goal[i] = h[i];
    f.calibration.limits.speed_rad_s[i] = 2.f;
  }
  // A raised physical floor must still reject this same recovery.
  fixture raised = f;
  raised.calibration.cell.bounds.min[2] = 9;
  assert(!plan(&raised) && raised.group.motion.fault == LIFT_WORKCELL);
  assert(plan(&f) && f.group.recovering);
  assert(fabsf(f.group.motion.path.q[0][2] - q[2]*RAD_PER_DEG) < .00001f);
  advance(&f);
  assert(tick(&f, false));
  advance(&f);
  assert(tick(&f, true));
}

static void test_posvel_setpoint(bool fixed, bool hold) {
  fixture f;
  init_posvel(&f);
  f.calibration.cell.bounds =
      (m6_box){{-2000, -2000, -2000}, {2000, 2000, 2000}};
  for (int i = 0; i < 6; ++i) {
    f.calibration.limits.tracking_rad[i] = 0.100f;
    f.calibration.limits.settle_rad[i] = 0.020f;
    f.calibration.encoder_disagreement_rad[i] = 0.080f;
  }
  f.calibration.posvel_fixed_target = fixed;
  f.calibration.posvel_arrive_rad[3] = 0.020f;
  assert(plan(&f));
  float q0[6], pm0[6];
  for (int i = 0; i < 6; ++i) {
    q0[i] = f.in.joint[i].output_rad;
    pm0[i] = f.group.pm0[i];
  }
  posvel_bus bus = {.permit = true};
  memcpy(bus.pm, pm0, sizeof(pm0));
  m6_group_result r;
  advance(&f);
  run_posvel(&bus, &f, true, &r);

  // J4 stops 0.03 rad ahead of its target: the output is still outside the
  // desk J4 arrival window while the motor-side feedback is stationary.
  if (hold)
    f.group.motion.phase = LIFT_AT_TARGET;
  float previous = bus.pdes[3], speed = bus.vdes[3];
  unsigned changes = 0;
  for (int k = 0; k < 25; ++k) {
    advance(&f);
    set_posvel_feedback(&bus, &f, f.group.motion.path.q[1], pm0, q0, 0, 0, 0);
    f.in.joint[3].output_rad += 0.030f;
    run_posvel(&bus, &f, false, &r);
    changes += bus.pdes[3] != previous;
    previous = bus.pdes[3];
    assert(bus.vdes[3] == speed);
  }
  assert(f.group.motion.phase == (hold ? LIFT_AT_TARGET : LIFT_TRACK));
  assert(changes == (fixed ? 0U : 21U));
#ifdef M6_TEST_DESK_PERIOD
  printf("J4 %s, %s, %d us: %u setpoint changes in 25 frames\n",
         hold ? "hold" : "approach", fixed ? "fixed" : "trim", PERIOD, changes);
#endif
  float trim = fixed ? 0 : -0.0005f * changes;
  assert(fabsf(f.group.posvel_trim[3] - trim) < 1e-6f);
  float base = f.group.pm0[3] +
               f.in.joint[3].axis.sign *
                   (f.group.motion.path.q[1][3] - q0[3]);
  assert(fabsf(bus.pdes[3] - (base + trim)) < 1e-5f);
}

static void test_posvel_fixed_arrival(void) {
  fixture f;
  init_posvel(&f);
  f.calibration.cell.bounds =
      (m6_box){{-2000, -2000, -2000}, {2000, 2000, 2000}};
  m6_commissioning *p = &f.calibration;
  p->limits.stable_cycles = 20;
  p->limits.settle_timeout_cycles = 1200;
  p->limits.tracking_rad[3] = 0.12f;
  p->limits.settle_rad[3] = 0.04f;
  p->encoder_disagreement_rad[3] = 0.105f;
  p->posvel_arrive_rad[3] = 0.020f;
  p->posvel_fixed_arrive_rad[3] = 2.2f * RAD_PER_DEG;
  fixture bad = f;
  assert(!plan(&bad)); // This option must not leak into the trim profile.
  assert(bad.group.motion.fault == LIFT_CONFIG && bad.group.motion.axis == 4);
  p->posvel_fixed_target = true;
  bad = f;
  p->posvel_done_pm_rad = 0.15f * RAD_PER_DEG;
  bad.calibration.posvel_fixed_arrive_rad[3] = 0.041f;
  assert(!plan(&bad));
  assert(bad.group.motion.fault == LIFT_CONFIG && bad.group.motion.axis == 4);
  assert(plan(&f));
  float *q0 = f.group.motion.path.q[0], *pm0 = f.group.pm0;
  posvel_bus bus = {.permit = true};
  m6_group_result r;
  memcpy(bus.pm, pm0, sizeof(bus.pm));
  advance(&f);
  run_posvel(&bus, &f, true, &r);
  float goal = bus.pdes[3], speed = bus.vdes[3];
  for (unsigned k = 0; k < 45; ++k) {
    advance(&f);
    // PM still short, XOUT too far, then the measured steady residual.
    // Interrupt the steady count once with a motor-side deviation.
    float pm_error = k < 10 ? 0.11f : 0.014f;
    float xout_error = (k >= 10 && k < 20) ? -2.21f : -2.05f;
    set_posvel_feedback(&bus, &f, f.group.motion.path.q[1], pm0, q0,
                        pm_error * RAD_PER_DEG, 0, 0);
    // J1 output is on target but the drive has not finished its approach.
    if (k == 24) {
      bus.pm[0] -= 0.20f * RAD_PER_DEG;
      f.in.joint[0].sample.motor.position = bus.pm[0];
    }
    f.in.joint[3].output_rad += xout_error * RAD_PER_DEG;
    run_posvel(&bus, &f, false, &r);
    assert(bus.pdes[3] == goal && bus.vdes[3] == speed);
    assert(f.group.motion.phase == (k == 44 ? LIFT_AT_TARGET : LIFT_TRACK));
    if (k <= 20 || k == 24)
      assert(f.group.motion.stable == 0);
  }
}

static void test_motion_timeout(void) {
  // Expire before J1 or during each of the six request/reply transactions.
  for (unsigned n = 0; n <= 6; ++n) {
    fixture f;
    init(&f);
    assert(plan(&f));
    unsigned stable = f.calibration.limits.stable_cycles;
    for (unsigned k = 0; k <= stable; ++k) {
      advance(&f);
      assert(tick(&f, k == stable));
    }
    advance(&f);
    uint64_t end = f.in.now_us + n * 100;
    f.group.motion.motion_deadline_us = end;
    mock_bus bus = {.now = f.in.now_us, .deadline = end, .permit = true};
    m6_group_io io = {&bus, clock_us, permit, exchange, request_stop};
    m6_group_result r;
    assert(!m6_group_exchange(&f.group, &f.in, false, f.ff, &io, &r));
    assert(bus.stops == 1 && r.stop_requested && bus.attempts == n);
    assert(r.attempted_mask == (1U << n) - 1);
    assert(r.confirmed_mask == (n ? (1U << (n - 1)) - 1 : 0));
    assert(r.reason == (n ? M6_BUS_DEADLINE : M6_BUS_CONTROLLER));
    assert(f.group.motion.phase == LIFT_STOP_REQUIRED);
    advance(&f);
    assert(!tick(&f, false));
  }
}

static void test_handoff_feedback(void) {
  // Position and speed are plausible during tracking but must not
  // authorize a transition after an otherwise stable input scan.
  enum { START, HOLD_END, SETTLED, TRACKING };
  for (int stage = START; stage <= TRACKING; ++stage) {
    for (int drift = NORMAL; drift <= POSITION_DRIFT; ++drift) {
      fixture f;
      init(&f);
      if (stage == HOLD_END)
        f.move = (m6_move){.kind = M6_HOLD, .duration_ms = M6_HOLD_MS};
      else
        for (int i = 0; i < 6; ++i)
          f.move.goal[i] = f.in.joint[i].output_rad / RAD_PER_DEG;
      assert(plan(&f));
      unsigned stable = f.calibration.limits.stable_cycles;
      unsigned steps = f.group.motion.steps;
      const unsigned before[] = {[START] = stable,
                                 [HOLD_END] = steps - 1,
                                 [SETTLED] = stable + steps + stable,
                                 [TRACKING] = stable + 1};
      for (unsigned k = 0; k < before[stage]; ++k) {
        advance(&f);
        assert(tick(&f, stage != HOLD_END && k == stable));
      }
      advance(&f);
      mock_bus bus = {.now = f.in.now_us,
                      .deadline = f.in.cycle_deadline_us,
                      .permit = true,
                      .fault_at = drift == NORMAL ? 0 : 6,
                      .inject = M6_BUS_FEEDBACK,
                      .drift = drift};
      m6_group_io io = {&bus, clock_us, permit, exchange, request_stop};
      m6_group_result r;
      bool ok = m6_group_exchange(&f.group, &f.in, stage == START, f.ff, &io, &r);
      assert(bus.attempts == 6 && r.attempted_mask == 0x3f);
      float speed = fabsf(r.replies[5].velocity_rad_s);
      float error = fabsf(r.replies[5].motor.position - f.group.pm0[5]);
      const lift_limits *limits = &f.calibration.limits;
      assert(speed <= limits->speed_rad_s[5] && error <= limits->tracking_rad[5]);
      assert((speed > limits->still_rad_s[5]) == (drift == VELOCITY_DRIFT));
      assert((error > limits->settle_rad[5]) == (drift == POSITION_DRIFT));
      if (drift == NORMAL || stage == TRACKING) {
        assert(ok && !bus.stops && !r.stop_requested && r.confirmed_mask == 0x3f);
        assert(f.group.motion.phase == (stage == START || stage == TRACKING
                                            ? LIFT_TRACK : LIFT_AT_TARGET));
      } else {
        assert(!ok && r.reason == M6_BUS_FEEDBACK && r.axis == 6);
        assert(r.confirmed_mask == 0x1f && r.stop_requested && bus.stops == 1);
        assert(f.group.motion.phase == LIFT_STOP_REQUIRED);
      }
    }
  }
}

static void test_bus(void) {
  // The first unconfirmed drive may already have received its command.
  // No subsequent drive may be addressed and the stop callback is mandatory.
  const enum m6_bus_fault faults[] = {
      M6_BUS_OK,       M6_BUS_CONTROLLER, M6_BUS_INTERFACE, M6_BUS_GUARD,
      M6_BUS_EXCHANGE, M6_BUS_DEADLINE,   M6_BUS_FEEDBACK};
  for (unsigned k = 0; k < sizeof(faults) / sizeof(*faults); ++k) {
    enum m6_bus_fault why = faults[k];
    bool partial = why == M6_BUS_EXCHANGE || why == M6_BUS_DEADLINE ||
                   why == M6_BUS_FEEDBACK || why == M6_BUS_GUARD;
    for (unsigned axis = partial ? 1 : 0; axis <= (partial ? 6U : 0U); ++axis) {
      fixture f;
      init(&f);
      if (why != M6_BUS_CONTROLLER)
        assert(plan(&f));
      advance(&f);
      if (why == M6_BUS_DEADLINE)
        f.in.permit_until_us = f.in.now_us + 1000;
      mock_bus bus = {.now = f.in.now_us,
                      .deadline = f.in.now_us +
                                  (why == M6_BUS_DEADLINE ? 1000 : PERIOD),
                      .permit = true,
                      .inject = why,
                      .fault_at = axis};
      m6_group_io io = {.context = &bus,
                        .now_us = clock_us,
                        .permitted = permit,
                        .exchange = exchange,
                        .stop_all = request_stop};
      if (why == M6_BUS_INTERFACE)
        io.exchange = NULL;
      m6_group_result report;
      memset(&report, 0x55, sizeof(report));
      bool ok = m6_group_exchange(&f.group, &f.in, false, f.ff, &io, &report);
      assert(ok == (why == M6_BUS_OK) && report.reason == why &&
             report.axis == axis);
      unsigned sent = ok ? 6 : axis, confirmed = ok ? 6 : (axis ? axis - 1 : 0);
      assert(bus.attempts == sent && report.attempted_mask == (1U << sent) - 1);
      assert(report.confirmed_mask == (1U << confirmed) - 1);
      for (unsigned i = 0; i < confirmed; ++i) {
        assert(report.received_us[i] == f.in.now_us + (i + 1) * 100);
        assert(report.replies[i].motor.state == 1);
      }
      if (ok) {
        assert(!bus.stops && !report.stop_requested);
        continue;
      }
      assert(bus.stops == 1 && report.stop_requested);
      assert(f.group.motion.phase == LIFT_STOP_REQUIRED);
      io.exchange = exchange;
      bus.permit = true;
      advance(&f);
      assert(!m6_group_exchange(&f.group, &f.in, false, f.ff, &io, &report));
      assert(report.reason == M6_BUS_CONTROLLER && bus.attempts == sent);
      assert(!report.attempted_mask && !report.confirmed_mask);
    }
  }
}

static void test_cycle_budget(void) {
  // A long lease cannot extend a short worker slot. The end is exclusive.
  const unsigned remaining[] = {0, PERIOD + 1, 100, 600, 601};
  for (unsigned i = 0; i < sizeof(remaining) / sizeof(*remaining); ++i) {
    fixture f;
    init(&f);
    assert(plan(&f));
    advance(&f);
    f.in.cycle_deadline_us = f.in.now_us + remaining[i];
    mock_bus bus = {
        .now = f.in.now_us, .deadline = f.in.cycle_deadline_us, .permit = true};
    m6_group_io io = {&bus, clock_us, permit, exchange, request_stop};
    m6_group_result r;
    bool ok = m6_group_exchange(&f.group, &f.in, false, f.ff, &io, &r);
    if (remaining[i] == 601) {
      assert(ok && r.confirmed_mask == 63 && !bus.stops);
      assert(f.group.motion.permit_until_us == f.in.permit_until_us);
      continue;
    }
    unsigned sent = remaining[i] > PERIOD ? 0 : remaining[i] / 100;
    assert(!ok && r.reason == M6_BUS_DEADLINE && r.axis == sent);
    assert(bus.attempts == sent && bus.stops == 1 && r.stop_requested);
    assert(r.confirmed_mask == (sent ? (1U << (sent - 1)) - 1 : 0));
  }
  // A renewed lease cannot extend the unexpired previous one mid-group.
  fixture f;
  init(&f);
  assert(plan(&f));
  advance(&f);
  f.in.permit_until_us = f.in.now_us + PERIOD + 200;
  assert(tick(&f, false));
  advance(&f);
  mock_bus bus = {
      .now = f.in.now_us, .deadline = f.in.now_us + 200, .permit = true};
  m6_group_io io = {&bus, clock_us, permit, exchange, request_stop};
  m6_group_result r;
  assert(!m6_group_exchange(&f.group, &f.in, false, f.ff, &io, &r));
  assert(r.reason == M6_BUS_DEADLINE && r.axis == 2 && r.confirmed_mask == 1);
  assert(bus.stops == 1 && bus.attempts == 2);
}

static void test_wire_limits(void) {
  fixture f;
  init(&f);
  f.calibration.max_feedforward_nm[4] = 0.3f;
  assert(plan(&f));
  advance(&f);
  f.ff[4] = 0.3f; // J5 reversed. Encoded field exceeds the request.
  fail_tick(&f);
  assert(f.group.motion.axis == 5 && f.group.motion.fault == LIFT_OVERLOAD);

  init(&f);
  assert(plan(&f));
  advance(&f);
  f.in.joint[5].received_us = f.in.now_us - 4900;
  mock_bus bus = {
      .now = f.in.now_us, .deadline = f.in.now_us + PERIOD, .permit = true};
  m6_group_io io = {&bus, clock_us, permit, exchange, request_stop};
  m6_group_result report;
  assert(!m6_group_exchange(&f.group, &f.in, false, f.ff, &io, &report));
  assert(report.reason == M6_BUS_DEADLINE && report.axis == 6);
  assert(report.attempted_mask == 31 && report.confirmed_mask == 31);
  assert(bus.stops == 1 && bus.attempts == 5);
}

static void begin_stop(fixture *f, m6_stop_check *s) {
  init(f);
  *s = (m6_stop_check){0};
  assert(plan(f));
  advance(f);
  assert(tick(f, false));
  uint64_t now = f->in.now_us;
  assert(!m6_stop_begin(s, &f->group, now, now + PERIOD * 16));
  m6_abort_move(&f->group.motion);
  assert(!m6_stop_begin(s, &f->group, now, now));
  assert(m6_stop_begin(s, &f->group, now, now + PERIOD * 16));
  assert(!m6_stop_begin(s, &f->group, now, now + PERIOD * 17));
}

static void test_stop(void) {
  fixture f;
  m6_stop_check s;
  begin_stop(&f, &s);
  for (int n = 0; n < 4; ++n) {
    advance(&f);
    // Peak wrist reading from the 2026-12-22 disabled-arm capture.
    if (n == 3)
      f.in.joint[4].sample.motor.velocity = 0.02198f;
    assert(!m6_stop_observe(&s, &f.group, &f.in, true));
    assert(s.state == M6_STOP_WAIT);
  }
  assert(!s.stable_cycles);
  f.in.joint[4].sample.motor.velocity = 0.00733f;
  for (int n = 0; n < 10; ++n) {
    advance(&f);
    if (n >= 4)
      for (int i = 0; i < (n < 6 ? 5 : 6); ++i)
        f.in.joint[i].sample.motor.state = 0;
    assert(m6_stop_observe(&s, &f.group, &f.in, true) == (n == 9));
    if (n >= 3 && n < 9)
      assert(s.state == M6_STOP_SUPPORTED);
  }
  assert(s.state == M6_STOP_CONFIRMED && s.disabled_mask == 0x3f);
  assert(!tick(&f, false));
  assert(!m6_stop_observe(&s, &f.group, &f.in, true));
  for (int k = 0; k < 14; ++k) {
    begin_stop(&f, &s);
    for (int n = 0; n < 5; ++n) {
      advance(&f);
      if (n == 4)
        f.in.joint[5].sample.motor.state = 0;
      assert(!m6_stop_observe(&s, &f.group, &f.in, true));
    }
    assert(s.state == M6_STOP_SUPPORTED);
    advance(&f);
    m6_axis_input *a = &f.in.joint[5];
    a->sample.motor.state = 0;
    switch (k) {
    case 0:
      f.in.support_ok = false;
      break;
    case 1:
      break; // lost external restraint bit
    case 2:
      a->sample.motor.state = 1;
      break;
    case 3:
      a->received_us = s.last_us;
      break;
    case 4:
      s.deadline_us = f.in.now_us;
      break;
    case 5:
      a->sample.motor.state = 8;
      break;
    case 6:
      a->sample.motor.velocity = NAN;
      break;
    case 7:
      ++f.in.epoch;
      break;
    case 8:
      a->axis.id = 1;
      break;
    case 9: // Both positions drift in agreement despite zero speed.
      a->output_rad += 0.0012f;
      a->sample.motor.position += 0.0012f;
      break;
    case 10:
      a->sample.motor.position += 0.05f;
      break;
    case 11:
      f.in.now_us -= 600;
      break;
    case 12:
      a->axis.timeout_ticks = 0;
      break;
    case 13:
      ++f.in.tool_revision;
      break;
    }
    assert(!m6_stop_observe(&s, &f.group, &f.in, k != 1));
    assert(s.state == M6_STOP_UNCONFIRMED);
    assert(!m6_stop_observe(&s, &f.group, &f.in, true));
  }
  begin_stop(&f, &s);
  for (int i = 0; i < 16; ++i) {
    advance(&f);
    assert(!m6_stop_observe(&s, &f.group, &f.in, true));
  }
  assert(s.state == M6_STOP_UNCONFIRMED); // Drives still enabled.
}

static void test_service_axis(void) {
  fixture f;
  for (int axis = 0; axis < 6; ++axis) {
    for (int dir = -1; dir <= 1; dir += 2) {
      init(&f);
      f.move = (m6_move){.kind = M6_AXIS_STEP, .duration_ms = M6_AXIS_STEP_MS};
      f.move.goal[axis] = dir * M6_AXIS_STEP_DEG;
      assert(m6_service_axis(&f.move) == (unsigned)axis + 1);
      assert(plan(&f));
      unsigned start = f.calibration.limits.stable_cycles;
      uint16_t initial[6] = {0};
      for (unsigned k = 0; k <= start * 2 + M6_AXIS_STEP_MS / 5; k++) {
        advance(&f);
        assert(tick(&f, k == start));
        for (int j = 0; j < 6; j++) {
          const uint8_t *d = f.frames[j].data;
          uint16_t code = (uint16_t)((d[0] << 8) | d[1]);
          if (!k)
            initial[j] = code;
          if (j != axis || k <= start)
            assert(code == initial[j]);
          m6_axis_input *a = &f.in.joint[j];
          float pm = code / 65535.0f * 25 - 12.5f;
          float dq = a->axis.sign * (pm - a->pm_rad);
          a->sample.motor.position = pm;
          a->output_rad = f.group.motion.path.q[0][j] + dq;
          if (j == axis && k >= start + M6_AXIS_STEP_MS / 5)
            assert(fabsf(dq - dir * M6_AXIS_STEP_DEG * RAD_PER_DEG) <
                   M6_LIFT_ROUNDING_RAD);
        }
      }
      assert(f.group.motion.phase == LIFT_AT_TARGET);
    }
  }
  for (int n = 0; n < 8; n++) {
    init(&f);
    f.move = (m6_move){.kind = M6_AXIS_STEP, .duration_ms = M6_AXIS_STEP_MS,
                       .goal = {M6_AXIS_STEP_DEG}};
    switch (n) {
    case 0: f.move.goal[0] = 0; break;
    case 1: f.move.goal[2] = -M6_AXIS_STEP_DEG; break;
    case 2: f.move.goal[0] = NAN; break;
    case 3: f.move.duration_ms -= 5; break;
    case 4: f.move.goal[0] *= 2; break;
    case 5: f.in.joint[0].output_rad = f.model.joints[0].maximum; break;
    case 6: f.in.joint[5].axis.timeout_ticks = 0; break;
    case 7: f.calibration.cell.bounds.max[2] = 10; break;
    }
    assert(!plan(&f));
    assert(!tick(&f, true));
  }
}

int main(void) {
  test_posvel_fixed_arrival();
  test_posvel_asymmetric_lower_edge();
  test_fixed_retarget_keeps_motor_goal();
  test_posvel_return_after_sag();
  test_posvel_measured_j3_home();
#ifdef M6_TEST_DESK_PERIOD
  for (int fixed = 0; fixed <= 1; ++fixed) {
    test_posvel_setpoint(fixed, false);
    test_posvel_setpoint(fixed, true);
  }
  return 0;
#endif
  test_posvel_handoff_uses_xout();
  test_posvel_recovers_from_outside_limit();
  for (int fixed = 0; fixed <= 1; ++fixed) {
    test_posvel_setpoint(fixed, false);
    test_posvel_setpoint(fixed, true);
  }
  test_motion_timeout();
  test_encoded_output_tracking();
  test_handoff_feedback();
  test_service_axis();
  test_alignment();
  test_interlocks();
  test_axis_faults();
  test_trajectory();
  test_slow_line_position_fields();
  test_position_preflight();
  test_lift_capture();
  test_lift_mixed_start();
  test_bus();
  test_cycle_budget();
  test_wire_limits();
  test_stop();
  return 0;
}
