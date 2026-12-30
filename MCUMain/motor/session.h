/* SPDX-License-Identifier: Apache-2.0 */
#ifndef M6_SESSION_H
#define M6_SESSION_H

#include "group_io.h"
#include "retention.h"

/* One zero-initialized, static-lifetime object per boot, exclusively owned
 * by the H723 worker. No rearm, automatic restart or background actions.
 * The independent stop circuit must also cover a stalled worker. */
enum m6_session_phase {
  M6_SESSION_LOCKED,
  M6_SESSION_ALIGNED,
  M6_SESSION_POWERED,
  M6_SESSION_HOLD,
  M6_SESSION_MOVING,
  M6_SESSION_HANDOFF,
  M6_SESSION_RESTRAINED,
  M6_SESSION_SETTLED, /* Passive mode only. No fixture confirmation. */
  M6_SESSION_INHIBITING,
  M6_SESSION_OBSERVING,
  M6_SESSION_STOPPED,
  M6_SESSION_UNCONFIRMED
};

enum m6_session_fault {
  M6_SESSION_OK,
  M6_SESSION_INPUT,
  M6_SESSION_DEADLINE,
  M6_SESSION_ALIGNMENT,
  M6_SESSION_TRANSITION,
  M6_SESSION_CYCLE,
  M6_SESSION_STOP,
  M6_SESSION_MOVE_TIMEOUT
};

typedef struct {
  uint64_t sampled_us, permit_until_us;
  uint32_t epoch, tool_revision, zone_revision;
  bool consent, cell_ok,
      support_ok; /* support_ok and restrained are fixture-only. */
  bool power_inhibited, power_confirmed;
  bool restrained; /* independent, load-bearing restraint feedback */
  bool arm, start; /* separate local operator controls; sampled as edges */
  /* Independent site evidence. Joint selection and group authorization are
   * mutually exclusive. Neither can be inferred from a target or TCP height. */
  unsigned permitted_axis;
  bool tcp_clear, group_permitted;
} m6_site_inputs;

typedef struct {
  void *context;
  /* All callbacks must be bounded, nonblocking and non-reentrant. Timestamps
   * use m6_can_now_us(). Read returns fresh independent site feedback. */
  bool (*read)(void *, m6_site_inputs *);
  bool (*permitted)(void *, uint32_t epoch, uint32_t tool, uint32_t zone);
  /* Only a supervised transition within the commissioned retention policy.
   * Check the aligned drives and their watchdogs again. Reject a reset
   * or changed pose. Never return
   * true on a partial transition. Power is checked independently on return.
   * This transition has its own 5 ms slot, separate from the first control
   * exchange. The site owns retention and suppression of stale setpoints
   * throughout the transition and until the first fresh hold is accepted. */
  bool (*take_power)(void *, const m6_group *, uint64_t deadline_us);
  /* Supply installation-validated feedforward for this cycle, including
   * hold and load transfer. No fallback gains or torque estimates. */
  bool (*feedforward)(void *, const m6_group *, float nm[6]);
  /* External fixture only. Both callbacks must be absent in passive mode.
   * In-cycle callbacks share the remaining budget with CAN, never perform
   * extra bus transactions. Release must be positively confirmed on return.
   * Request starts transfer; the worker keeps holding until confirmation. */
  bool (*release_restraint)(void *, uint64_t deadline_us);
  bool (*request_restraint)(void *, uint64_t deadline_us);
  /* A distinct 5 ms slot after verifying the applicable retention policy. */
  bool (*withdraw_power)(void *, uint64_t deadline_us);
  bool (*stop_all)(void *); /* independent emergency stop and retention */
  /* Measured lead from the worker wakeup until the final stopped-axis
   * feedback. The first observation must FINISH 5 ms after inhibition. */
  uint32_t observation_lead_us;
  uint32_t stop_window_us; /* measured budget for inhibition + observation */
} m6_session_ops;

typedef struct {
  enum m6_session_phase phase;
  enum m6_session_fault fault;
  m6_group group;
  m6_group_result last;
  m6_stop_check stop;
  m6_session_ops site;
  uint64_t sample_us, last_tick_us, deadline_us, permit_until_us;
  uint64_t next_observation_us;
  bool arm, start, stop_requested, stop_accepted;
  bool hold_after_target;
  unsigned service_axis;
  unsigned begin_stage; /* last failed precondition in m6_session_begin */
  bool joint_group;
} m6_session;

/* Call after m6_can_start(). Alignment only reads the drives. The deadline
 * is an absolute, non-renewable upper bound on the complete active session.
 * Until the first successful hold, input updates may only shorten the
 * preparation permit. Thereafter only unexpired live permits may renew. */
bool m6_session_begin(m6_session *s, const m6_session_ops *site,
                      const m6_commissioning *profile, const kin_model_t *model,
                      const m6_move *move, uint64_t deadline_us);
/* Call every 5 ms from the same worker. In OBSERVING, schedule the next
 * tick at next_observation_us to account for the CAN scan time. A failed
 * session can reach STOPPED with its original fault latched. Confirmation
 * describes the last observation only. Never use a phase as a power permit. */
enum m6_session_phase m6_session_tick(m6_session *s);
void m6_session_abort(m6_session *s);
/* POS_VEL continuous hold: replace the target while powered and holding.
 * The next tick sees start as a fresh edge and sends the new final target. */
bool m6_session_retarget_posvel(m6_session *s, const m6_move *move);

#endif
