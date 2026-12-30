/* SPDX-License-Identifier: Apache-2.0 */
/* Closed-loop replay through the same C controller used on the MCU. */
#include "dm.h"
#include "../core/m6.h"

#include <assert.h>
#include <math.h>
#include <string.h>

int main(void)
{
	struct m6_dm_axis axes[M6_DM_AXES];
	struct m6_dm_frame frames[M6_DM_AXES];
	float q[6], effort[6], target[6], speed[6];
	memcpy(axes, m6_dm_reference, sizeof(axes));
	m6_init();
	for (int i = 0; i < M6_DM_AXES; ++i) {
		/* Replay six enabled, stationary motors with zero position
		 * and 1 Nm in drive coordinates. No current sensor. */
		axes[i].mapping = (struct dm_limits){12.5f, 10, 3};
		axes[i].mode = DM_POSITION;
		axes[i].timeout_ticks = 4000;
		axes[i].zero_pm = 12.5f / 65535.0f;
		axes[i].speed_cap = 0.5f;
		speed[i] = 0.35f;
		struct m6_dm_frame feedback = {
			.len = 8, .data = {0x11 + i, 0x80, 0, 0x80, 0x0a, 0xaa, 25, 26}
		};
		struct m6_dm_sample sample;
		assert(m6_dm_feedback(&axes[i], &feedback, &sample) == 0);
		assert(sample.motor.state == 1 && isfinite(sample.q_rad));
		assert(fabsf(sample.q_rad) < 1e-6f && isnan(sample.estimated_a));
		q[i] = sample.q_rad;
		effort[i] = sample.effort_nm;
	}
	m6_step(0.005f, q, effort, NULL, target);
	char out[768];
	const char *state[] = {"state"};
	assert(m6_command(1, state, out, sizeof(out)) == 0);
	assert(strstr(out, "\"current_a\":null"));
	assert(strstr(out, "\"effort_nm\":[1.00000,1.00000,1.00000,1.00000,-1.00000,1.00000]"));

	const char *move[] = {"movej", "0", "0", "0", "0", "5", "0"};
	assert(m6_command(7, move, out, sizeof(out)) == 0);
	for (int i = 0; i < 30; ++i) {
		m6_step(0.005f, q, effort, NULL, target);
		assert(m6_dm_positions(axes, target, speed, frames) == 0);
	}
	assert(target[4] > 0 && frames[4].id == 0x105);
	assert(frames[4].data[3] & 0x80); /* J5 target reversed on wire */
	return 0;
}
