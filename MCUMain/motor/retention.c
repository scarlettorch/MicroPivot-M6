/* SPDX-License-Identifier: Apache-2.0 */
#include "retention.h"
#include "../core/lift_audit.h"
#include "../model/m6_geometry.h"
#include <math.h>

bool m6_stop_begin(m6_stop_check *s, const m6_group *g, uint64_t now,
                   uint64_t deadline) {
  if (!s || !g || s->state != M6_STOP_UNKNOWN || !now || now >= deadline ||
      g->motion.phase != LIFT_STOP_REQUIRED || now < g->motion.last_us ||
      !g->calibration.epoch || !g->calibration.limits.stable_cycles)
    return false;
  const m6_commissioning *p = &g->calibration;
  if (p->retention != M6_EXTERNAL_RESTRAINT &&
      (!m6_retention_valid(p, false) || !g->motion.last_us ||
       deadline - now <= p->passive.observe_us))
    return false;
  *s = (m6_stop_check){.began_us = now,
                       .last_us = now,
                       .deadline_us = deadline,
                       .epoch = g->calibration.epoch,
                       .retention = p->retention,
                       .state = M6_STOP_WAIT};
  for (int i = 0; i < 6; ++i)
    s->anchor_rad[i] = g->last_output_rad[i];
  return true;
}

static bool unconfirmed(m6_stop_check *s) {
  s->state = M6_STOP_UNCONFIRMED;
  return false;
}

bool m6_stop_observe(m6_stop_check *s, const m6_group *g,
                     const m6_cycle_input *in, bool restraint_confirmed) {
  if (!s || (s->state != M6_STOP_WAIT && s->state != M6_STOP_SUPPORTED))
    return false;
#define STOP_OBSERVE_PERIOD_US (M6_LIFT_PERIOD_MS * 1000U)
  static const float limit_deg[] = M6_LIMIT_DEG;
  if (!in || !g || s->epoch != g->calibration.epoch || in->epoch != s->epoch ||
      in->tool_revision != g->calibration.tool_revision ||
      in->zone_revision != g->calibration.zone_revision ||
      g->motion.phase != LIFT_STOP_REQUIRED || in->now_us >= s->deadline_us ||
      in->now_us <= s->last_us ||
      in->now_us - s->last_us >
          STOP_OBSERVE_PERIOD_US + M6_STOP_OBSERVE_JITTER_US ||
      in->now_us - s->last_us <
          STOP_OBSERVE_PERIOD_US - M6_STOP_OBSERVE_JITTER_US)
    return unconfirmed(s);
  const m6_commissioning *p = &g->calibration;
  const lift_limits *l = &p->limits;
  bool passive = s->retention == M6_PASSIVE_RETENTION;
  if (p->retention != s->retention ||
      (passive && (restraint_confirmed || !in->cell_ok ||
                   !m6_retention_valid(p, in->support_ok))))
    return unconfirmed(s);
  bool stable = restraint_confirmed && in->support_ok;
  bool first = s->state == M6_STOP_WAIT && !s->stable_cycles;
  for (unsigned i = 0; i < 6; i++) {
    const m6_axis_input *a = &in->joint[i];
    const struct dm_feedback *m = &a->sample.motor;
    if (a->axis.id != i + 1 || a->axis.master ||
        a->axis.sign != m6_dm_reference[i].sign ||
        a->axis.mode != m6_commissioning_mode(&g->calibration) ||
        a->axis.timeout_ticks != 2000 || a->ratio != (i < 3 ? 40 : 10) ||
        a->axis.mapping.position != 12.5f ||
        a->axis.mapping.velocity != (i < 3 ? 10 : 30) ||
        a->axis.mapping.torque != (i < 3 ? 28 : 10) || m->state > 1 ||
        a->received_us <= s->last_us || a->received_us > in->now_us ||
        in->now_us - a->received_us >= M6_LIFT_PERIOD_MS * 1000U ||
        !(fabsf(m->velocity) < a->axis.mapping.velocity) ||
        !(fabsf(m->torque) < a->axis.mapping.torque) ||
        !(fabsf(m->position) < a->axis.mapping.position) ||
        !(fabsf(a->output_rad) <= limit_deg[i] * RAD_PER_DEG) ||
        !(fabsf(a->axis.sign * (m->position - g->pm0[i]) -
                (a->output_rad - g->motion.path.q[0][i])) <=
          g->calibration.encoder_disagreement_rad[i]))
      return unconfirmed(s);
    if (!m->state)
      s->disabled_mask |= 1U << i;
    else if (s->disabled_mask & (1U << i))
      return unconfirmed(s); // Unexpected re-enable after stop.
    // Check total excursion across BOTH windows, including the transition.
    s->min_rad[i] = first ? a->output_rad : fminf(s->min_rad[i], a->output_rad);
    s->max_rad[i] = first ? a->output_rad : fmaxf(s->max_rad[i], a->output_rad);
    if (fabsf(m->velocity) > l->still_rad_s[i] ||
        s->max_rad[i] - s->min_rad[i] > l->settle_rad[i])
      stable = false;
    if (passive) {
      float drift = p->passive.max_drift_rad[i];
      // Reject initial displacement during inhibition as well as gradual
      // drift or reversals. No moving window reset after a bad sample.
      if (m->state || m->mos_temperature >= p->max_temperature_c[i] ||
          m->motor_temperature >= p->max_temperature_c[i] ||
          !(fabsf(m->torque) < l->effort_nm[i]) ||
          !(fabsf(m->velocity) <= l->still_rad_s[i]) ||
          !(a->output_rad >= p->passive.min_rad[i] &&
            a->output_rad <= p->passive.max_rad[i]) ||
          !(fabsf(a->output_rad - s->anchor_rad[i]) <= drift) ||
          !(s->max_rad[i] - s->min_rad[i] <= drift))
        return unconfirmed(s);
    }
  }
  if (passive) {
    // Do not publish M6_STOP_SUPPORTED in this mode. Observe for the
    // commissioned duration AND at least the two normal stability windows.
    s->last_us = in->now_us;
    ++s->stable_cycles;
    if (in->now_us - s->began_us < p->passive.observe_us ||
        s->stable_cycles < 2ULL * l->stable_cycles)
      return false;
    s->state = M6_STOP_CONFIRMED;
    return true;
  }
  if (s->state == M6_STOP_SUPPORTED && !stable)
    return unconfirmed(s);
  if (stable && (s->state == M6_STOP_WAIT || s->disabled_mask == 0x3f)) {
    if (s->stable_cycles < l->stable_cycles)
      ++s->stable_cycles;
  } else
    s->stable_cycles = 0;
  s->last_us = in->now_us;
  if (s->stable_cycles == l->stable_cycles) {
    if (s->state == M6_STOP_WAIT) {
      s->state = M6_STOP_SUPPORTED;
      s->stable_cycles = 0;
    } else {
      s->state = M6_STOP_CONFIRMED;
      return true;
    }
  }
  return false;
}
