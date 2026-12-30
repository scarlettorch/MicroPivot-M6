/* SPDX-License-Identifier: Apache-2.0 */
#ifndef M6_JOINT_WORKER_H
#define M6_JOINT_WORKER_H

#include "../core/joint_program.h"
#include "session.h"

/* The local installation owns the request, model, profile and absolute
 * deadline. It must review the exact move before granting either mode. */
typedef struct {
  m6_move move;
  m6_commissioning calibration;
  kin_model_t model;
  m6_session_ops site;
  uint64_t deadline_us;
  /* Keep the MIT loop active after reaching the target until explicit release. */
  bool hold_after_target;
  /* Optional additional cancellation only. Cannot provide site consent. */
  bool (*cancel_requested)(void);
} m6_joint_job;

/* One call per boot on the exclusive CAN worker. wait_until uses the same
 * monotonic clock as CAN. The worker alone owns session memory until return.
 * Success requires a fault-free handoff AND six confirmed disabled drives. */
bool m6_joint_run(m6_session *session, const m6_joint_job *job,
                  void (*wait_until)(uint64_t due_us));
#endif
