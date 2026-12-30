/* SPDX-License-Identifier: Apache-2.0 */
#include "axis_debug.h"
#include "../model/m6_geometry.h"
#include <math.h>
#include <stdbool.h>
#include <stddef.h>

/* Simulation policy. Not a hardware command watchdog or a stop guarantee. */
#define LEASE_US 800000U
#define JOG_DEG 2.0f
#define SPEED_DEG_S 1.0f
static const float limit[6] = M6_LIMIT_DEG;

void m6_debug_init(struct m6_debug *s, uint32_t revision)
{
    *s = (struct m6_debug){.revision = revision};
}

static void drop(struct m6_debug *s, uint32_t reason)
{
    m6_debug_init(s, s->revision + 1U);
    s->reason = reason;
}

static bool sample(const float q[6])
{
    if (!q) return false;
    for (int i = 0; i < 6; i++) {
        if (!isfinite(q[i]) || fabsf(q[i]) > limit[i]) return false;
    }
    return true;
}

static void hold(struct m6_debug *s, float position, uint32_t reason)
{
    s->mode = M6_HOLDING;
    s->target_deg = position;
    s->direction = 0;
    s->reason = reason;
    s->revision++;
}

void m6_debug_tick(struct m6_debug *s, uint64_t now, const float q[6])
{
    if (!s || s->mode == M6_DISABLED) return;
    if (now < s->last_us || now >= s->expires_us) {
        drop(s, M6_DBG_EXPIRED);
        return;
    }
    if (!sample(q) || s->axis < 1 || s->axis > 6 ||
        fabsf(q[s->axis - 1] - s->target_deg) > 0.5f) {
        drop(s, M6_DBG_FEEDBACK);
        return;
    }
    s->last_us = now;
    if (s->mode != M6_JOGGING) return;
    float stop = limit[s->axis - 1];
    float room = stop - s->direction * s->start_deg;
    float distance = (float)(now - s->jog_us) * (SPEED_DEG_S / 1000000.0f);
    s->target_deg = s->start_deg + s->direction * fminf(distance, JOG_DEG);
    if (room <= JOG_DEG && distance >= room) {
        hold(s, s->direction * stop, M6_DBG_LIMIT);
    } else if (distance >= JOG_DEG) {
        hold(s, s->target_deg, M6_DBG_TRAVEL);
    }
}

int m6_debug_event(struct m6_debug *s, uint64_t now, const float q[6],
                   uint32_t revision, uint32_t axis, uint32_t event, int direction)
{
    if (!s) return M6_DBG_INVALID;
    m6_debug_tick(s, now, q);
    if (axis < 1 || axis > 6 || event > M6_DBG_REFRESH ||
        (event == M6_DBG_JOG ? (direction != -1 && direction != 1) : direction != 0))
        return M6_DBG_INVALID;
    /* An automatic jog-to-hold transition may race a release. Accept the
     * preceding revision only for disabling that same motor, never for
     * rearming or renewing it, and never across a new hold session. */
    bool release = event == M6_DBG_DISABLE && s->mode == M6_HOLDING &&
                   (s->reason == M6_DBG_TRAVEL || s->reason == M6_DBG_LIMIT) &&
                   s->axis == axis && revision + 1U == s->revision;
    if (revision != s->revision && !release) return M6_DBG_STALE;
    if (s->axis && axis != s->axis) return M6_DBG_BUSY;
    if (event == M6_DBG_DISABLE) {
        if (s->mode != M6_DISABLED) drop(s, M6_DBG_OFF);
        return M6_DBG_OK;
    }
    if (!sample(q) || now > UINT64_MAX - LEASE_US) return M6_DBG_BAD_SAMPLE;
    if (event == M6_DBG_HOLD) {
        if (s->mode != M6_DISABLED) return M6_DBG_BUSY;
        s->axis = axis;
        hold(s, q[axis - 1], M6_DBG_NONE);
    } else {
        if (s->mode == M6_DISABLED) return M6_DBG_NEED_HOLD;
        if (event == M6_DBG_JOG) {
            if (s->mode != M6_HOLDING) return M6_DBG_BUSY;
            s->mode = M6_JOGGING;
            s->start_deg = s->target_deg;
            s->jog_us = now;
            s->direction = direction;
            s->reason = M6_DBG_NONE;
            s->revision++;
        } else if (event == M6_DBG_STOP && s->mode == M6_JOGGING) {
            hold(s, q[axis - 1], M6_DBG_NONE);
        }
    }
    s->last_us = now;
    s->expires_us = now + LEASE_US;
    return M6_DBG_OK;
}
