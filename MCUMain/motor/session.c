/* SPDX-License-Identifier: Apache-2.0 */
#include "session.h"
#include "../core/lift_audit.h"
#include "../firmware/src/h723_can.h"
#include <math.h>

#define PERIOD (M6_LIFT_PERIOD_MS * 1000U)

static uint64_t earlier(uint64_t a, uint64_t b) { return a < b ? a : b; }

static bool allowed(void *ctx, uint32_t epoch, uint32_t tool, uint32_t zone) {
  m6_session *s = ctx;
  return !s->stop_requested &&
         s->site.permitted(s->site.context, epoch, tool, zone) &&
         m6_can_now_us() < s->permit_until_us;
}

/* Both transport faults and application faults converge here. The transport
 * may already have requested an independent stop before returning. */
static void emergency(void *ctx) {
  m6_session *s = ctx;
  if (!s->stop_requested) {
    s->stop_requested = true;
    s->stop_accepted = s->site.stop_all(s->site.context);
  }
}

static void stopping(m6_session *s, enum m6_session_fault fault) {
  m6_abort_move(&s->group.motion);
  if (fault) {
    if (!s->fault)
      s->fault = fault;
    emergency(s);
  } else {
    s->group.motion.fault = LIFT_OK; // planned power withdrawal
  }
  if (s->phase < M6_SESSION_INHIBITING) {
    s->phase = M6_SESSION_INHIBITING;
    uint64_t now = m6_can_now_us();
    s->deadline_us = now + s->site.stop_window_us;
    if (s->deadline_us <= now || !s->group.calibration.epoch)
      s->phase = M6_SESSION_UNCONFIRMED;
  }
}

void m6_session_abort(m6_session *s) {
  if (s && s->phase > M6_SESSION_LOCKED && s->phase < M6_SESSION_STOPPED)
    stopping(s, M6_SESSION_STOP);
}

bool m6_session_retarget_posvel(m6_session *s, const m6_move *move) {
  if (!s || !move || s->phase != M6_SESSION_HANDOFF ||
      !s->hold_after_target || s->stop_requested ||
      m6_commissioning_mode(&s->group.calibration) != DM_POSITION ||
      s->group.motion.phase != LIFT_AT_TARGET)
    return false;
  uint64_t started = m6_can_now_us();
  m6_cycle_input snapshot;
  if (!m6_can_posvel_snapshot(&snapshot, started + 100000U) ||
      !m6_group_replan_posvel(&s->group, move, &snapshot, m6_can_now_us()))
    return false;
  s->phase = M6_SESSION_HOLD;
  s->start = false; /* v.start is still held: the next tick is a new edge */
  s->last_tick_us = m6_can_now_us();
  return true;
}

/* A passive site has neither a clamp nor simulated clamp signals. sample()
 * independently checks its calibrated limits on each observation. */
static bool ready(const m6_commissioning *p, const m6_site_inputs *v) {
  return p->retention == M6_PASSIVE_RETENTION ? !v->restrained : v->restrained;
}

static bool sample(m6_session *s, const m6_commissioning *p, m6_site_inputs *v,
                   m6_cycle_input *in, bool active) {
  *v = (m6_site_inputs){0};
  if (!s->site.read(s->site.context, v))
    return false;
  uint64_t now = m6_can_now_us();
  if (v->sampled_us <= s->sample_us || v->sampled_us > now ||
      now - v->sampled_us >= PERIOD || now >= s->deadline_us ||
      (v->power_inhibited && v->power_confirmed) ||
      !m6_retention_valid(p, v->support_ok) ||
      (p->retention == M6_PASSIVE_RETENTION &&
       (v->restrained || !v->tcp_clear || !v->cell_ok)) ||
      v->epoch != p->epoch || v->tool_revision != p->tool_revision ||
      v->zone_revision != p->zone_revision)
    return false;
  s->sample_us = v->sampled_us;
  if (active && (!v->cell_ok || !v->consent || now >= s->permit_until_us ||
                 now >= v->permit_until_us ||
                 !allowed(s, p->epoch, p->tool_revision, p->zone_revision)))
    return false;
  if (active && s->service_axis &&
      (!v->tcp_clear || v->group_permitted ||
       v->permitted_axis != s->service_axis))
    return false;
  if (active && s->joint_group &&
      (!v->tcp_clear || !v->group_permitted || v->permitted_axis))
    return false;
  *in = (m6_cycle_input){.epoch = v->epoch,
                         .tool_revision = v->tool_revision,
                         .zone_revision = v->zone_revision,
                         .support_ok = v->support_ok,
                         .cell_ok = v->cell_ok,
                         .consent = v->consent,
                         .permit_until_us =
                             earlier(v->permit_until_us, s->deadline_us),
                         .now_us = now};
  return true;
}

bool m6_session_begin(m6_session *s, const m6_session_ops *site,
                      const m6_commissioning *p, const kin_model_t *model,
                      const m6_move *move, uint64_t end) {
  if (!s || s->phase != M6_SESSION_LOCKED)
    return false;
  s->phase = M6_SESSION_UNCONFIRMED;
  s->fault = M6_SESSION_INPUT;
  s->begin_stage = 1;
  if (!site || !site->read || !site->permitted || !site->take_power || !move ||
      !site->withdraw_power || !site->feedforward || !site->stop_all || !p ||
      !model || !p->epoch || !p->tool_revision || !p->zone_revision ||
      !site->observation_lead_us || site->observation_lead_us >= PERIOD ||
      site->stop_window_us <= PERIOD * (1 + 2ULL * p->limits.stable_cycles)) {
    s->begin_stage = 2;
    return false;
  }
  if (p->retention == M6_PASSIVE_RETENTION) {
    if (site->release_restraint || site->request_restraint ||
        site->stop_window_us <= (uint64_t)p->passive.observe_us + 2 * PERIOD) {
      s->begin_stage = 3;
      return false;
    }
  } else if (p->retention != M6_EXTERNAL_RESTRAINT ||
             (move->kind != M6_HOLD &&
              (!site->release_restraint || !site->request_restraint))) {
    s->begin_stage = 4;
    return false;
  }
  s->site = *site;
  // Keep caller storage out of the site and CAN callbacks during alignment.
  const m6_move request = *move;
  s->service_axis = m6_service_axis(&request);
  s->joint_group = request.kind == M6_MOVEJ || request.kind == M6_WRIST_FIRST;
  if (request.kind == M6_AXIS_STEP && !s->service_axis) {
    s->begin_stage = 5;
    return false;
  }
  s->deadline_us = s->permit_until_us = end;
  m6_site_inputs v;
  m6_cycle_input in;
  if (!sample(s, p, &v, &in, true)) {
    s->begin_stage = 60;
    return false;
  }
  if (!v.power_inhibited || !ready(p, &v) || v.arm || v.start) {
    s->begin_stage = 61 + (v.arm ? 1U : 0U) + (v.start ? 2U : 0U);
    return false;
  }
  s->permit_until_us = in.permit_until_us;
  const m6_site hooks = {s, allowed, emergency};
  s->fault = M6_SESSION_ALIGNMENT;
  if (!m6_can_align(&s->group, p, model, &request, &in, &hooks,
                    s->permit_until_us)) {
    s->begin_stage = 7;
    return false;
  }
  s->phase = M6_SESSION_ALIGNED;
  s->fault = M6_SESSION_OK;
  s->begin_stage = 0;
  s->last_tick_us = m6_can_now_us();
  return true;
}

static void observe(m6_session *s) {
  const m6_commissioning *p = &s->group.calibration;
  m6_site_inputs v;
  m6_cycle_input in;
  if (!sample(s, &s->group.calibration, &v, &in, false))
    goto failed;
  if (s->phase == M6_SESSION_INHIBITING) {
    // Do not query when waiting for the drives' communications watchdog.
    if (!v.power_inhibited)
      return;
    if (!ready(p, &v) ||
        !m6_stop_begin(&s->stop, &s->group, in.now_us, s->deadline_us))
      goto failed;
    s->phase = M6_SESSION_OBSERVING;
    s->next_observation_us =
        s->stop.last_us + PERIOD - s->site.observation_lead_us;
    return;
  }
  if (!v.power_inhibited || !ready(p, &v) || in.now_us < s->stop.last_us ||
      in.now_us - s->stop.last_us >= PERIOD + 500)
    goto failed;
  if (m6_can_stop_observe(&s->stop, &s->group, &in, v.power_inhibited,
                          v.restrained)) {
    if (s->stop.state != M6_STOP_CONFIRMED || s->stop.disabled_mask != 0x3f)
      goto failed;
    s->phase = M6_SESSION_STOPPED;
  } else if (s->stop.state != M6_STOP_WAIT &&
             s->stop.state != M6_STOP_SUPPORTED)
    goto failed;
  else
    s->next_observation_us =
        s->stop.last_us + PERIOD - s->site.observation_lead_us;
  return;
failed:
  stopping(s, M6_SESSION_STOP);
  s->phase = M6_SESSION_UNCONFIRMED;
}

static enum m6_session_fault active(m6_session *s, uint64_t now) {
  if (now <= s->last_tick_us || now - s->last_tick_us < PERIOD - 500 ||
      now - s->last_tick_us > PERIOD + 500 || now >= s->deadline_us ||
      now >= s->permit_until_us)
    return M6_SESSION_DEADLINE;
  s->last_tick_us = now;
  m6_site_inputs v;
  m6_cycle_input in;
  const m6_commissioning *p = &s->group.calibration;
  if (!sample(s, p, &v, &in, true))
    return M6_SESSION_INPUT;
  bool arm = v.arm && !s->arm, start = v.start && !s->start;
  s->arm = v.arm;
  s->start = v.start;
  void *ctx = s->site.context;
  uint64_t lease = earlier(s->permit_until_us, in.permit_until_us);
  if (now > UINT64_MAX - PERIOD)
    return M6_SESSION_DEADLINE;
  // The same 5 ms budget includes transitions and feedforward evaluation.
  uint64_t bound = earlier(lease, now + PERIOD);
  // Include the scan, final handoff and power withdrawal in the limit.
  // A fresh permit must never move the deadline forward.
  if (s->group.motion.motion_deadline_us)
    bound = earlier(bound, s->group.motion.motion_deadline_us);
  s->permit_until_us = bound;
  if (s->phase == M6_SESSION_ALIGNED) {
    if (!v.power_inhibited || !ready(p, &v) || v.start)
      return M6_SESSION_INPUT;
    if (m6_can_now_us() >= bound)
      return M6_SESSION_DEADLINE;
    if (!arm) {
      s->permit_until_us = lease;
      return M6_SESSION_OK;
    }
    if (s->group.motion.hold_only &&
        s->deadline_us - now <= (s->group.motion.steps + 2ULL) * PERIOD)
      return M6_SESSION_DEADLINE;
    // Reserve this slot for the external transition and the next for hold.
    if (lease - now <= 2 * PERIOD ||
        !allowed(s, p->epoch, p->tool_revision, p->zone_revision) ||
        !s->site.take_power(ctx, &s->group, bound) ||
        !sample(s, p, &v, &in, true) || !v.power_confirmed || !ready(p, &v) ||
        v.start)
      return M6_SESSION_TRANSITION;
    s->permit_until_us = earlier(lease, in.permit_until_us);
    if (s->permit_until_us - now <= 2 * PERIOD)
      return M6_SESSION_DEADLINE;
    s->phase = M6_SESSION_POWERED;
    return M6_SESSION_OK;
  }
  bool passive = p->retention == M6_PASSIVE_RETENTION;
  if (!v.power_confirmed || arm ||
      (s->group.motion.hold_only && (v.start || !ready(p, &v))))
    return M6_SESSION_INPUT;
  if (s->phase == M6_SESSION_POWERED) {
    if (v.start)
      return M6_SESSION_INPUT;
    s->phase = M6_SESSION_HOLD;
  } else if (s->phase == M6_SESSION_RESTRAINED ||
             s->phase == M6_SESSION_SETTLED) {
    if ((s->phase == M6_SESSION_SETTLED) != passive || !ready(p, &v) || start ||
        !allowed(s, p->epoch, p->tool_revision, p->zone_revision) ||
        !s->site.withdraw_power(ctx, bound) || m6_can_now_us() >= bound)
      return M6_SESSION_TRANSITION;
    stopping(s, M6_SESSION_OK);
    return M6_SESSION_OK;
  }
  if (s->phase == M6_SESSION_HOLD && !ready(p, &v))
    return M6_SESSION_INPUT;
  if (start && (s->phase != M6_SESSION_HOLD || v.arm ||
                s->group.motion.stable < p->limits.stable_cycles))
    return M6_SESSION_TRANSITION;
  bool held_start = s->service_axis || s->joint_group;
  // A delayed local start must leave time for the entire trajectory, the
  // stability window, a handoff observation and the withdrawal slot.
  if (start && held_start &&
      s->deadline_us - now <=
          (s->group.motion.steps + 3ULL + p->limits.stable_cycles) * PERIOD)
    return M6_SESSION_DEADLINE;
  if (s->phase == M6_SESSION_MOVING &&
      (v.restrained || (held_start && !v.start)))
    return M6_SESSION_INPUT;
  // Pass the original tick boundary into every blocking wait. Checking
  // allowed() only between exchanges cannot bound an in-flight transaction.
  in.cycle_deadline_us = bound;
  float ff[6] = {NAN, NAN, NAN, NAN, NAN, NAN};
  if (!s->site.feedforward(ctx, &s->group, ff) ||
      !allowed(s, p->epoch, p->tool_revision, p->zone_revision) ||
      !m6_can_cycle(&s->group, &in, start, ff, &s->last) ||
      s->last.reason != M6_BUS_OK || s->last.confirmed_mask != 0x3f ||
      s->last.attempted_mask != 0x3f || s->last.stop_requested ||
      s->stop_requested)
    return M6_SESSION_CYCLE;
  if (m6_can_now_us() >= earlier(bound, in.permit_until_us))
    return M6_SESSION_DEADLINE;
  uint64_t cycle_permit = in.permit_until_us;
  if (s->group.motion.hold_only) {
    // No transition to MOVING or release request during a hold test.
    if (s->phase != M6_SESSION_HOLD || !sample(s, p, &v, &in, true) ||
        !ready(p, &v) || !v.power_confirmed || v.start)
      return M6_SESSION_TRANSITION;
    if (s->group.motion.phase == LIFT_AT_TARGET)
      s->phase = passive ? M6_SESSION_SETTLED : M6_SESSION_RESTRAINED;
    else if (s->group.motion.phase != LIFT_HOLD)
      return M6_SESSION_TRANSITION;
  } else if (start) {
    // On the start edge lift_cycle still holds the initial point. Only
    // release after checking fresh feedback and all six replies.
    if (s->group.motion.phase != LIFT_TRACK || s->group.motion.ticks ||
        !sample(s, p, &v, &in, true) || !v.power_confirmed || !ready(p, &v) ||
        !v.start || v.arm ||
        (!passive &&
         !s->site.release_restraint(ctx, earlier(bound, in.permit_until_us))) ||
        !sample(s, p, &v, &in, true) || !v.power_confirmed || v.restrained ||
        (held_start && !v.start))
      return M6_SESSION_TRANSITION;
    s->phase = M6_SESSION_MOVING;
  }
  if (s->phase == M6_SESSION_MOVING &&
      s->group.motion.phase == LIFT_AT_TARGET) {
    if (!allowed(s, p->epoch, p->tool_revision, p->zone_revision) ||
        (!s->hold_after_target && !passive &&
         !s->site.request_restraint(ctx, earlier(bound, in.permit_until_us))))
      return M6_SESSION_TRANSITION;
    if (s->hold_after_target) {
      /* The trajectory is complete. Clear its one-shot deadline and keep the
       * session's MIT cycle alive until desk-release or desk-stop. */
      s->group.motion.motion_deadline_us = 0;
    }
    s->phase = M6_SESSION_HANDOFF;
  } else if (s->phase == M6_SESSION_HANDOFF && ready(p, &v) &&
             !s->hold_after_target) {
    // Require a second, fresh on-site confirmation after the holding cycle.
    if (!sample(s, p, &v, &in, true) || !ready(p, &v) || !v.power_confirmed)
      return M6_SESSION_TRANSITION;
    s->phase = passive ? M6_SESSION_SETTLED : M6_SESSION_RESTRAINED;
  } else if (s->phase == M6_SESSION_HANDOFF && s->hold_after_target &&
             !v.start) {
    /* desk-release is the planned handback from an indefinite hold. Keep the
     * final target frame above, then withdraw power in this bounded slot. */
    if (!ready(p, &v) || !allowed(s, p->epoch, p->tool_revision,
                                 p->zone_revision) ||
        !s->site.withdraw_power(ctx, bound))
      return M6_SESSION_TRANSITION;
    stopping(s, M6_SESSION_OK);
    return M6_SESSION_OK;
  }
  if (m6_can_now_us() >= earlier(bound, in.permit_until_us))
    return M6_SESSION_DEADLINE;
  s->permit_until_us = earlier(cycle_permit, in.permit_until_us);
  return M6_SESSION_OK;
}

enum m6_session_phase m6_session_tick(m6_session *s) {
  if (!s)
    return M6_SESSION_UNCONFIRMED;
  if (s->phase == M6_SESSION_INHIBITING || s->phase == M6_SESSION_OBSERVING)
    observe(s);
  else if (s->phase > M6_SESSION_LOCKED && s->phase < M6_SESSION_INHIBITING) {
    uint64_t now = m6_can_now_us();
    uint64_t end = s->group.motion.motion_deadline_us;
    enum m6_session_fault fault =
        end && now >= end ? M6_SESSION_MOVE_TIMEOUT : active(s, now);
    if (end && s->phase < M6_SESSION_INHIBITING && m6_can_now_us() >= end)
      fault = M6_SESSION_MOVE_TIMEOUT;
    if (fault)
      stopping(s, fault);
  }
  return s->phase;
}
