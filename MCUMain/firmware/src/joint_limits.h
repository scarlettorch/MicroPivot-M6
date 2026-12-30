/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include "joint_config.h"
#include "motion.h"

/* Shell diagnostics and the standalone jog image use the same signed,
 * non-wrapping Flash bounds as the native controller. All inputs in radians. */
static inline bool m6_config_inside(unsigned axis, float q, float pad)
{
	float lo, hi;
	return pad >= 0 && m6_joint_config_limit(axis, &lo, &hi) &&
	       q - pad >= lo && q + pad <= hi;
}

static inline bool m6_config_pose_inside(const float q[6], float pad)
{
	for (unsigned i = 0; i < 6; ++i) {
		if (!m6_config_inside(i, q[i], pad)) return false;
	}
	return true;
}

static inline bool m6_config_path_inside(const m6_path *path, const float pad[6])
{
	if (!path || !path->n || path->n > M6_SEGMENTS) return false;
	for (unsigned i = 0; i < 6; ++i) {
		float lo, hi;
		if (!m6_joint_config_limit(i, &lo, &hi) || !(pad[i] >= 0)) return false;
		for (unsigned k = 0; k <= path->n; ++k) {
			if (!(path->q[k][i] - pad[i] >= lo && path->q[k][i] + pad[i] <= hi))
				return false;
		}
	}
	return true;
}
