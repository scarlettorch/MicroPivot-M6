/* SPDX-License-Identifier: Apache-2.0 */
#include "dm.h"

#include <assert.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* Synthetic values for replay only. */
static struct m6_dm_axis axes[M6_DM_AXES];

static void test_queries(void)
{
	struct m6_dm_axis *axis = &axes[0];
	struct m6_dm_frame request;
	assert(m6_dm_query(axis, M6_DM_STATUS, &request) == 0);
	assert(request.id == 0x7ff && request.len == 4);
	assert(memcmp(request.data, (uint8_t[]){1, 0, 0xcc, 0}, 4) == 0);
	assert(m6_dm_query(axis, M6_DM_PMAX, &request) == 0);
	assert(memcmp(request.data, (uint8_t[]){1, 0, 0x33, 0x15}, 4) == 0);
	assert(m6_dm_query(axis, (enum m6_dm_reg)0x02, &request) == -EINVAL);

	uint32_t raw = 0;
	struct m6_dm_frame reply = {.len = 8, .data = {1, 0, 0x33, 0x15, 0, 0, 0x48, 0x41}};
	assert(m6_dm_read_reply(axis, M6_DM_PMAX, &reply, &raw) == 0);
	assert(dm_bits_float(raw) == 12.5f);
	assert(m6_dm_read_reply(axis, M6_DM_TMAX, &reply, &raw) == -ENOMSG);
	assert(m6_dm_read_reply(&axes[1], M6_DM_PMAX, &reply, &raw) == -ENOMSG);
	reply.data[6] = 0xc0;
	reply.data[7] = 0x7f;
	assert(m6_dm_read_reply(axis, M6_DM_PMAX, &reply, &raw) == -EBADMSG);
	assert(dm_bits_float(raw) == 12.5f);
	reply.data[3] = M6_DM_ESC;
	assert(m6_dm_read_reply(axis, M6_DM_ESC, &reply, &raw) == -EBADMSG);
	struct m6_dm_sample sample;
	assert(m6_dm_feedback(axis, &reply, &sample) == -ENOMSG);
}

static void test_feedback(void)
{
	struct m6_dm_axis axis = axes[4];
	struct m6_dm_frame reply = {
		.len = 8, .data = {0x15, 0x80, 0x00, 0x00, 0x0f, 0xff, 42, 39}
	};
	struct m6_dm_sample sample;
	assert(m6_dm_feedback(&axis, &reply, &sample) == 0);
	assert(sample.motor.state == 1 && sample.motor.mos_temperature == 42);
	assert(sample.motor.motor_temperature == 39);
	assert(fabsf(sample.q_rad - 0.25f) < 0.0002f);
	assert(sample.velocity_rad_s == 10 && sample.effort_nm == -8);
	assert(isnan(sample.estimated_a));
	axis.kt = 2;
	reply.data[0] = 0xa5;
	reply.data[1] = reply.data[2] = 0xff;
	assert(m6_dm_feedback(&axis, &reply, &sample) == 0);
	assert(sample.motor.state == 0x0a && isnan(sample.q_rad));
	assert(sample.estimated_a == -4);
	reply.data[1] = 0;
	reply.data[2] = 0x33;
	assert(m6_dm_feedback(&axis, &reply, &sample) == 0);
	reply.data[0] = 5;
	assert(m6_dm_feedback(&axis, &reply, &sample) == -ENOMSG);
	reply.data[2] = 0x44;
	axis.zero_pm = NAN;
	assert(m6_dm_feedback(&axis, &reply, &sample) == 0);
	assert(isnan(sample.q_rad) && sample.motor.state == 0);
	reply.len = 4;
	assert(m6_dm_feedback(&axis, &reply, &sample) == -ENOMSG);
	reply.len = 8;
	reply.id = 1;
	assert(m6_dm_feedback(&axis, &reply, &sample) == -ENOMSG);
	reply.id = 0;
	reply.flags = 1;
	assert(m6_dm_feedback(&axis, &reply, &sample) == -ENOMSG);
	reply.flags = 0;
	assert(m6_dm_feedback(&axes[0], &reply, &sample) == -ENOMSG);
	axis.mapping.torque = 0;
	assert(m6_dm_feedback(&axis, &reply, &sample) < 0);
}

static void test_positions(void)
{
	float q[6] = {0, 0, 0, 0, 0.75f, 0};
	float speed[6] = {1, 1, 1, 1, 1, 1};
	struct m6_dm_frame frames[6];
	assert(m6_dm_positions(m6_dm_reference, q, speed, frames) == -EACCES);
	assert(m6_dm_positions(axes, q, speed, frames) == 0);
	for (int i = 0; i < 6; i++) {
		assert(frames[i].id == (0x101u + i) && frames[i].len == 8 && !frames[i].flags);
	}
	/* J5 motor target = 0.25 - 0.75 = -0.5 rad, speed limit = 1 rad/s. */
	assert(memcmp(frames[4].data, (uint8_t[]){0, 0, 0, 0xbf, 0, 0, 0x80, 0x3f}, 8) == 0);

	struct m6_dm_frame saved[6];
	memcpy(saved, frames, sizeof(saved));
	q[0] = 0.1f;
	q[5] = 3.2f;
	assert(m6_dm_positions(axes, q, speed, frames) == -ERANGE);
	assert(memcmp(saved, frames, sizeof(saved)) == 0);
	q[5] = NAN;
	assert(m6_dm_positions(axes, q, speed, frames) == -ERANGE);
	q[5] = 0;
	speed[5] = 1.01f;
	assert(m6_dm_positions(axes, q, speed, frames) == -ERANGE);
	speed[5] = 0;
	assert(m6_dm_positions(axes, q, speed, frames) == -ERANGE);
	speed[5] = 1;
	axes[5].mode = DM_MIT;
	assert(m6_dm_positions(axes, q, speed, frames) == -EACCES);
	axes[5].mode = DM_POSITION;
	axes[5].timeout_ticks = 0;
	assert(m6_dm_positions(axes, q, speed, frames) == -EACCES);
	axes[5].timeout_ticks = 200;
	axes[5].master = 0x101;
	assert(m6_dm_positions(axes, q, speed, frames) == -EINVAL);
	axes[5].master = 0;
	axes[5].id = 4;
	assert(m6_dm_positions(axes, q, speed, frames) == -EINVAL);
	axes[5].id = 16;
	assert(m6_dm_positions(axes, q, speed, frames) == -EINVAL);
}

int main(void)
{
	memcpy(axes, m6_dm_reference, sizeof(axes));
	for (int i = 0; i < 6; ++i) {
		axes[i].mapping = (struct dm_limits){12.5f, 10, 8};
		axes[i].mode = DM_POSITION;
		axes[i].timeout_ticks = 200;
		axes[i].speed_cap = 1;
		axes[i].zero_pm = 0.25f;
	}
	test_queries();
	test_feedback();
	test_positions();
	puts("Damiao frame replay passed");
	return 0;
}
