/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include "lift_codes.h"
#define M6_DESK_DONE_PM_DEG 0.15f
#define M6_DESK_J4_DEG 2.2f
#define M6_DESK_START_EXTRA_DEG 1.0f
#define M6_DESK_INSET_DEG 1.0f

/* These limits feed both the POS_VEL drive configuration and USB preflight.
 * Keep the order of additions identical to m6_group_plan. */
static const float desk_tracking[6] = {.04f, .04f, .04f, .12f, .12f, .08f};
static const float desk_settle[6] = {.03f, .03f, .03f, .04f, .10f, .04f};
static inline float desk_envelope(unsigned i)
{
	return desk_tracking[i] + M6_LIFT_ROUNDING_RAD + desk_settle[i];
}

static inline float desk_target_pad_deg(unsigned i, bool configured)
{
	return configured ? 0.f : M6_DESK_INSET_DEG + desk_envelope(i) / RAD_PER_DEG;
}
