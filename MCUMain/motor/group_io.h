/* SPDX-License-Identifier: Apache-2.0 */
#ifndef M6_GROUP_IO_H
#define M6_GROUP_IO_H

#include "six_axis.h"

enum m6_bus_fault {
  M6_BUS_OK,
  M6_BUS_INTERFACE,
  M6_BUS_GUARD,
  M6_BUS_CONTROLLER,
  M6_BUS_DEADLINE,
  M6_BUS_EXCHANGE,
  M6_BUS_FEEDBACK
};

typedef struct {
  void *context;
  uint64_t (*now_us)(void *context);
  bool (*permitted)(void *context, uint32_t epoch, uint32_t tool,
                    uint32_t zone);
  /* Exactly one request/response, including the TX acknowledgment. */
  bool (*exchange)(void *context, const struct m6_dm_frame *tx,
                   struct m6_dm_frame *rx, uint64_t deadline_us);
  /* Board-specific safe stop and mechanical retention. Must cover the
   * uncertain last transmission as well as all confirmed drives. */
  void (*stop_all)(void *context);
} m6_group_io;

typedef struct {
  enum m6_bus_fault reason;
  unsigned axis;
  unsigned attempted_mask, confirmed_mask;
  bool stop_requested;
  struct m6_dm_sample replies[6];
  uint64_t received_us[6];
} m6_group_result;

/* A single control cycle, no automatic enable or retry. An exchange failure
 * may mean partial physical output even when the entire group was encoded.
 * No result proves standstill. Fresh feedback is required in the next cycle. */
bool m6_group_exchange(m6_group *group, const m6_cycle_input *in, bool start,
                       const float ff[6], const m6_group_io *io,
                       m6_group_result *result);
#endif
