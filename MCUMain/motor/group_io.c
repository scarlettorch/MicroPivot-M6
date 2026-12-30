/* SPDX-License-Identifier: Apache-2.0 */
#include "group_io.h"
#include "../core/lift_audit.h"
#include <math.h>

static bool fail(m6_group *g, const m6_group_io *io, m6_group_result *r,
                 enum m6_bus_fault reason, unsigned axis) {
  if (g)
    m6_abort_move(&g->motion);
  if (r) {
    r->reason = reason;
    r->axis = axis;
    r->stop_requested = io && io->stop_all;
  }
  if (io && io->stop_all)
    io->stop_all(io->context);
  return false;
}

static enum m6_bus_fault guard(const m6_group_io *io,
                               const m6_commissioning *cfg, uint64_t *last,
                               uint64_t deadline) {
  if (!io->permitted(io->context, cfg->epoch, cfg->tool_revision,
                     cfg->zone_revision))
    return M6_BUS_GUARD;
  uint64_t now = io->now_us(io->context);
  if (now < *last || now >= deadline)
    return M6_BUS_DEADLINE;
  *last = now;
  return M6_BUS_OK;
}

bool m6_group_exchange(m6_group *g, const m6_cycle_input *in, bool start,
                       const float ff[6], const m6_group_io *io,
                       m6_group_result *r) {
  if (r)
    *r = (m6_group_result){0};
  if (!g || !in || !io || !io->now_us || !io->permitted || !io->exchange ||
      !io->stop_all || !r)
    return fail(g, io, r, M6_BUS_INTERFACE, 0);
  uint64_t end = in->cycle_deadline_us;
  if (end <= in->now_us || end - in->now_us > M6_LIFT_PERIOD_MS * 1000U)
    return fail(g, io, r, M6_BUS_DEADLINE, 0);
  // Snapshot the previous permit before lift_cycle installs the next one.
  uint64_t previous =
      g->motion.last_us ? g->motion.permit_until_us : g->prepare_deadline_us;
  if (previous && previous < end)
    end = previous;
  if (in->permit_until_us < end)
    end = in->permit_until_us;
  // Keep the deadline through the final six replies, even when this tick
  // changes SETTLE to AT_TARGET. A separate post-arrival hold is not a move.
  if ((g->motion.phase == LIFT_TRACK || g->motion.phase == LIFT_SETTLE) &&
      g->motion.motion_deadline_us < end)
    end = g->motion.motion_deadline_us;
  struct m6_dm_frame frames[6] = {0};
  if (!m6_group_tick(g, in, start, ff, frames))
    return fail(g, io, r, M6_BUS_CONTROLLER, g->motion.axis);
  const m6_commissioning *cfg = &g->calibration;
  // POS_VEL lets the drive generate the trajectory: endpoints are judged by
  // feedback, while the pre-start hold stays position-checked. MIT retains
  // its strict per-cycle reference tracking.
  bool posvel = m6_commissioning_mode(cfg) == DM_POSITION;
  bool handoff = posvel ? g->motion.phase == LIFT_AT_TARGET
                        : (start || g->motion.phase == LIFT_AT_TARGET);
  uint64_t last = in->now_us;
  for (unsigned i = 0; i < 6; i++) {
    // Recheck age when the bus reaches each drive.
    uint64_t deadline = in->joint[i].received_us + M6_LIFT_PERIOD_MS * 1000U;
    if (deadline > end)
      deadline = end;
    enum m6_bus_fault error = guard(io, cfg, &last, deadline);
    if (error != M6_BUS_OK)
      return fail(g, io, r, error, i + 1);
    struct m6_dm_frame rx = {0};
    r->attempted_mask |= 1U << i;
    if (!io->exchange(io->context, &frames[i], &rx, deadline))
      return fail(g, io, r, M6_BUS_EXCHANGE, i + 1);
    error = guard(io, cfg, &last, deadline);
    if (error != M6_BUS_OK)
      return fail(g, io, r, error, i + 1);
    const struct m6_dm_axis *axis = &in->joint[i].axis;
    struct m6_dm_sample *s = &r->replies[i];
    if (m6_dm_feedback(axis, &rx, s) || s->motor.state != 1 ||
        s->motor.motor_temperature >= cfg->max_temperature_c[i] ||
        s->motor.mos_temperature >= cfg->max_temperature_c[i] ||
        !(fabsf(s->velocity_rad_s) <= cfg->limits.speed_rad_s[i]) ||
        !(fabsf(s->effort_nm) < cfg->limits.effort_nm[i]) ||
        !(fabsf(s->motor.position) < axis->mapping.position))
      return fail(g, io, r, M6_BUS_FEEDBACK, i + 1);
    // POS_VEL controls PM through the drive's internal position loop, while
    // XOUT is the independent output-shaft encoder. The two legitimately
    // differ by gear backlash at the hold transition, so endpoint and hold
    // checks for POS_VEL must use XOUT. PM/XOUT consistency is still bounded
    // by encoder_disagreement_rad in m6_group_tick().
    float measured = posvel
                         ? in->joint[i].output_rad
                         : g->motion.path.q[0][i] +
                               axis->sign * (s->motor.position - g->pm0[i]);
    float position_error = fabsf(measured - g->motion.target_rad[i]);
    // posvel_output() has already required stable_cycles inside the
    // applicable arrival window before entering LIFT_AT_TARGET. After that,
    // use the tracking envelope so normal backlash settling does not cause a
    // false stop while holding.
    float end_error = posvel ? cfg->limits.tracking_rad[i]
                             : cfg->limits.settle_rad[i];
    float end_speed = posvel ? cfg->posvel_still_rad_s[i]
                             : cfg->limits.still_rad_s[i];
    float speed = posvel ? fminf(g->posvel_qvel[i], fabsf(s->velocity_rad_s))
                         : fabsf(s->velocity_rad_s);
    if ((!(posvel && g->motion.phase == LIFT_TRACK) &&
         !(position_error <= cfg->limits.tracking_rad[i])) ||
        (handoff && !(position_error <= end_error && speed <= end_speed)))
      return fail(g, io, r, M6_BUS_FEEDBACK, i + 1);
    r->received_us[i] = last;
    r->confirmed_mask |= 1U << i;
  }
  return true;
}
