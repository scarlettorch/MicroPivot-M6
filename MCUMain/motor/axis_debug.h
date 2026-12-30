/* SPDX-License-Identifier: Apache-2.0 */
#ifndef M6_AXIS_DEBUG_H
#define M6_AXIS_DEBUG_H

#include <stdint.h>

/* Portable one-axis reference generator. It has no motor transport, gains
 * or authority to enable a drive. Times are from a monotonic clock in us. */
enum m6_debug_mode { M6_DISABLED, M6_HOLDING, M6_JOGGING };
enum m6_debug_event { M6_DBG_HOLD, M6_DBG_JOG, M6_DBG_STOP, M6_DBG_DISABLE, M6_DBG_REFRESH };
enum m6_debug_reason {
    M6_DBG_NONE, M6_DBG_TRAVEL, M6_DBG_LIMIT, M6_DBG_EXPIRED, M6_DBG_OFF, M6_DBG_FEEDBACK
};
enum m6_debug_error {
    M6_DBG_OK, M6_DBG_INVALID, M6_DBG_STALE, M6_DBG_BUSY, M6_DBG_NEED_HOLD, M6_DBG_BAD_SAMPLE
};

struct m6_debug {
    uint64_t last_us, expires_us, jog_us;
    uint32_t revision, axis, mode, reason;
    float start_deg, target_deg;
    int32_t direction;
};

void m6_debug_init(struct m6_debug *s, uint32_t revision);
void m6_debug_tick(struct m6_debug *s, uint64_t now_us, const float q_deg[6]);
int m6_debug_event(struct m6_debug *s, uint64_t now_us, const float q_deg[6],
                   uint32_t revision, uint32_t axis, uint32_t event, int direction);

#endif
