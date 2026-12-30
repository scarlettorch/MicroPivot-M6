/* SPDX-License-Identifier: Apache-2.0 */
#include "joint_worker.h"
#include "../firmware/src/h723_can.h"

#define PERIOD_US (1000U * M6_LIFT_PERIOD_MS)

static bool canonical(const m6_move *request, m6_move *out) {
  if (request->kind == M6_WRIST_FIRST)
    return m6_wrist_first_target(out, request->goal, request->duration_ms);
  if (request->kind == M6_MOVEJ)
    return m6_joint_target(out, request->goal, request->duration_ms);
  if (request->kind == M6_HOLD && request->duration_ms == M6_HOLD_MS) {
    for (unsigned i = 0; i < 6; ++i)
      if (request->goal[i] != 0)
        return false;
    *out = *request;
    return true;
  }
  unsigned axis = m6_service_axis(request);
  return axis && m6_joint_step(out, axis, request->goal[axis - 1] > 0 ? 1 : -1);
}

bool m6_joint_run(m6_session *s, const m6_joint_job *job,
                  void (*wait_until)(uint64_t)) {
  if (!s || s->phase != M6_SESSION_LOCKED)
    return false;
  m6_move request;
  uint64_t now = m6_can_now_us();
  if (!job || !wait_until || !canonical(&job->move, &request) ||
      job->deadline_us <= now ||
      job->deadline_us - now <= (uint64_t)request.duration_ms * 1000 ||
      !job->site.read || !job->site.permitted || !job->site.stop_all ||
      !job->site.take_power || !job->site.withdraw_power ||
      !job->site.feedforward || !m6_can_start()) {
    s->phase = M6_SESSION_UNCONFIRMED;
    s->fault = M6_SESSION_INPUT;
    return false;
  }
  if (!m6_session_begin(s, &job->site, &job->calibration, &job->model, &request,
                        job->deadline_us))
    return false;
  s->hold_after_target = job->hold_after_target;
  /* Schedule in absolute time. Never hide an overrun by moving the origin
   * or replaying queued ticks. The session checks jitter and permit expiry. */
  uint64_t due = s->last_tick_us;
  while (s->phase < M6_SESSION_STOPPED) {
    if (s->phase == M6_SESSION_OBSERVING)
      due = s->next_observation_us;
    else if (s->phase == M6_SESSION_INHIBITING)
      due = m6_can_now_us() + PERIOD_US;
    else
      due += PERIOD_US;
    wait_until(due);
    if (s->phase < M6_SESSION_INHIBITING && job->cancel_requested &&
        job->cancel_requested()) {
      m6_session_abort(s);
      continue;
    }
    m6_session_tick(s);
  }
  return s->phase == M6_SESSION_STOPPED && s->fault == M6_SESSION_OK &&
         s->stop.disabled_mask == 0x3f && !s->stop_requested;
}
