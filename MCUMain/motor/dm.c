/* SPDX-License-Identifier: Apache-2.0 */
#include "dm.h"

#include <errno.h>
#include <float.h>
#include <math.h>
#include <string.h>

#include "../model/m6_geometry.h"

_Static_assert(sizeof(float) == 4 && FLT_RADIX == 2 && FLT_MANT_DIG == 24 &&
	       FLT_MAX_EXP == 128, "Damiao requires IEEE 754 binary32");

const struct m6_dm_axis m6_dm_reference[M6_DM_AXES] = {
	{.id = 1, .sign = 1, .zero_pm = NAN},
	{.id = 2, .sign = 1, .zero_pm = NAN},
	{.id = 3, .sign = 1, .zero_pm = NAN},
	{.id = 4, .sign = 1, .zero_pm = NAN},
	{.id = 5, .sign = -1, .zero_pm = NAN},
	{.id = 6, .sign = 1, .zero_pm = NAN},
};

static bool valid_axis(const struct m6_dm_axis *axis)
{
	return axis && axis->id >= 1 && axis->id <= 15 && axis->master < 0x7ff &&
	       (axis->sign == 1 || axis->sign == -1);
}

static bool valid_reg(enum m6_dm_reg reg)
{
	return (reg >= M6_DM_ACCEL && reg <= M6_DM_MODE) ||
	       (reg >= M6_DM_RATIO && reg <= M6_DM_VL_C1) ||
	       reg == M6_DM_PM || reg == M6_DM_XOUT;
}

int m6_dm_query(const struct m6_dm_axis *axis, enum m6_dm_reg reg,
		struct m6_dm_frame *request)
{
	if (!valid_axis(axis) || !request || (!valid_reg(reg) && reg != M6_DM_STATUS)) {
		return -EINVAL;
	}
	bool status = reg == M6_DM_STATUS;
	*request = (struct m6_dm_frame){
		.id = 0x7ff, .len = 4,
		.data = {axis->id, 0, status ? 0xcc : 0x33, status ? 0 : (uint8_t)reg},
	};
	return 0;
}

static bool is_reply(const struct m6_dm_axis *axis, const struct m6_dm_frame *frame)
{
	return frame->id == axis->master && !frame->flags && frame->len == 8;
}

int m6_dm_read_reply(const struct m6_dm_axis *axis, enum m6_dm_reg reg,
		     const struct m6_dm_frame *reply, uint32_t *value)
{
	if (!valid_axis(axis) || !valid_reg(reg) || !reply || !value) {
		return -EINVAL;
	}
	const uint8_t *p = reply->data;
	if (!is_reply(axis, reply) || p[0] != axis->id || p[1] || p[2] != 0x33 || p[3] != reg) {
		return -ENOMSG;
	}
	uint32_t raw = p[4] | (uint32_t)p[5] << 8 | (uint32_t)p[6] << 16 | (uint32_t)p[7] << 24;
	if ((reg == M6_DM_ESC && raw != axis->id) || (reg == M6_DM_MASTER && raw != axis->master)) {
		return -EBADMSG;
	}
	if (reg >= M6_DM_RATIO ||
	    (reg >= M6_DM_ACCEL && reg <= M6_DM_SPEED_LIMIT)) {
		float f = dm_bits_float(raw);
		bool positive =
			reg == M6_DM_ACCEL || reg == M6_DM_SPEED_LIMIT ||
			(reg >= M6_DM_RATIO && reg <= M6_DM_TMAX) ||
			reg == M6_DM_I_BW || (reg >= M6_DM_GREF && reg <= M6_DM_VL_C1);
		bool nonnegative =
			reg >= M6_DM_KP_ASR && reg <= M6_DM_KI_APR;
		if (!isfinite(f) || (reg == M6_DM_DECEL && f >= 0) ||
		    (positive && f <= 0) || (nonnegative && f < 0)) {
			return -EBADMSG;
		}
	}
	*value = raw;
	return 0;
}

int m6_dm_write_frame(const struct m6_dm_axis *axis, enum m6_dm_reg reg,
		      uint32_t raw, struct m6_dm_frame *frame)
{
	if (!valid_axis(axis) || !frame || !valid_reg(reg) ||
	    !(reg <= M6_DM_MODE || (reg >= M6_DM_RATIO && reg <= M6_DM_VL_C1))) {
		return -EINVAL;
	}
	*frame = (struct m6_dm_frame){
		.id = 0x7ff, .len = 8,
		.data = {axis->id, 0, 0x55, (uint8_t)reg,
			 (uint8_t)raw, (uint8_t)(raw >> 8),
			 (uint8_t)(raw >> 16), (uint8_t)(raw >> 24)},
	};
	return 0;
}

int m6_dm_write_reply(const struct m6_dm_axis *axis, enum m6_dm_reg reg,
		      uint32_t raw, const struct m6_dm_frame *reply)
{
	if (!valid_axis(axis) || !reply || !valid_reg(reg) ||
	    !(reg <= M6_DM_MODE || (reg >= M6_DM_RATIO && reg <= M6_DM_TMAX))) {
		return -EINVAL;
	}
	const uint8_t expected[8] = {
		axis->id, 0, 0x55, (uint8_t)reg, (uint8_t)raw,
		(uint8_t)(raw >> 8), (uint8_t)(raw >> 16), (uint8_t)(raw >> 24),
	};
	return is_reply(axis, reply) && !memcmp(reply->data, expected, 8)
		       ? 0 : -ENOMSG;
}

int m6_dm_feedback(const struct m6_dm_axis *axis, const struct m6_dm_frame *reply,
		   struct m6_dm_sample *sample)
{
	if (!valid_axis(axis) || !reply || !sample) {
		return -EINVAL;
	}
	const uint8_t *p = reply->data;
	/* Delayed register replies share the master ID and may look disabled. */
	if (!is_reply(axis, reply) || (p[0] & 15) != axis->id ||
	    (p[0] == axis->id && !p[1] && (p[2] == 0x33 || p[2] == 0x55 || p[2] == 0xaa))) {
		return -ENOMSG;
	}
	struct dm_feedback fb;
	int ret = dm_unpack_feedback(p, reply->len, axis->id, &axis->mapping, &fb);
	if (ret) {
		return ret;
	}
	if (!isfinite(fb.position) || !isfinite(fb.velocity) || !isfinite(fb.torque)) {
		return -ERANGE;
	}
	float q = axis->sign * (fb.position - axis->zero_pm);
	float effort = axis->sign * fb.torque;
	float estimate = axis->kt > 0 && isfinite(axis->kt) ? effort / axis->kt : NAN;
	*sample = (struct m6_dm_sample){
		.motor = fb,
		.q_rad = isfinite(q) && fabsf(fb.position) < axis->mapping.position ? q : NAN,
		.velocity_rad_s = axis->sign * fb.velocity,
		.effort_nm = effort,
		.estimated_a = isfinite(estimate) ? estimate : NAN,
	};
	return 0;
}

int m6_dm_positions(const struct m6_dm_axis axes[M6_DM_AXES],
		    const float q_rad[M6_DM_AXES], const float speed_rad_s[M6_DM_AXES],
		    struct m6_dm_frame frames[M6_DM_AXES])
{
	static const float limit_deg[M6_DM_AXES] = M6_LIMIT_DEG;
	struct m6_dm_frame pending[M6_DM_AXES] = {0};
	uint32_t ids = 0;

	if (!axes || !q_rad || !speed_rad_s || !frames) {
		return -EINVAL;
	}
	for (size_t i = 0; i < M6_DM_AXES; ++i) {
		const struct m6_dm_axis *axis = &axes[i];
		if (!valid_axis(axis) || (ids & (1u << axis->id))) {
			return -EINVAL;
		}
		ids |= 1u << axis->id;
		if (axis->mode != DM_POSITION || !axis->timeout_ticks ||
		    !isfinite(axis->zero_pm) || !isfinite(axis->speed_cap) || axis->speed_cap <= 0) {
			return -EACCES;
		}
		struct dm_setpoint sp = {
			.position = axis->zero_pm + axis->sign * q_rad[i],
			.velocity = speed_rad_s[i],
		};
		if (fabsf(q_rad[i]) > limit_deg[i] * (3.141592653589793f / 180.0f) ||
		    speed_rad_s[i] > axis->speed_cap ||
		    fabsf(sp.position) >= axis->mapping.position) {
			return -ERANGE;
		}
		int len = dm_pack_setpoint(DM_POSITION, &axis->mapping, &sp, pending[i].data);
		if (len < 0) {
			return len;
		}
		pending[i].id = dm_control_id(axis->id, DM_POSITION);
		pending[i].len = (uint8_t)len;
		/* A feedback frame must not also address a position controller. */
		for (size_t j = 0; j < M6_DM_AXES; ++j) {
			if (axes[j].master == pending[i].id) {
				return -EINVAL;
			}
		}
	}
	memcpy(frames, pending, sizeof(pending));
	return 0;
}
