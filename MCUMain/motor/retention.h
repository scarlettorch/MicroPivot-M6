/* SPDX-License-Identifier: Apache-2.0 */
#ifndef M6_RETENTION_H
#define M6_RETENTION_H

#include "six_axis.h"

/* Stop observations are independent of the transport's stop request.
 * Never infer that a stopped or retained arm is torque-free, or vice versa.
 * Passive observations require confirmed inhibition and all drives off
 * from the first scan. No encoder observation certifies a mechanical brake. */
typedef struct {
  uint64_t began_us, last_us, deadline_us;
  uint32_t epoch, stable_cycles;
  enum m6_retention_mode retention;
  float anchor_rad[6];
  float min_rad[6], max_rad[6];
  uint8_t disabled_mask;
  enum {
    M6_STOP_UNKNOWN,
    M6_STOP_WAIT,
    M6_STOP_SUPPORTED,
    M6_STOP_CONFIRMED,
    M6_STOP_UNCONFIRMED
  } state;
} m6_stop_check;

/* Zero-initialize before begin. CONFIRMED describes the final observation
 * only. It is neither permission to restart nor continuous monitoring. */
bool m6_stop_begin(m6_stop_check *s, const m6_group *g, uint64_t now_us,
                   uint64_t deadline_us);
bool m6_stop_observe(m6_stop_check *s, const m6_group *g,
                     const m6_cycle_input *in, bool restraint_confirmed);
#endif
