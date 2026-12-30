/* SPDX-License-Identifier: Apache-2.0 */
#ifndef M6_DM_H
#define M6_DM_H

#include "damiao_protocol.h"

#define M6_DM_AXES 6

/* Standard CAN data frames only. Pass through nonzero flags to reject
 * extended, remote and FD frames in this classic CAN profile. */
struct m6_dm_frame {
	uint32_t id;
	uint8_t flags, len, data[8];
};

enum m6_dm_reg {
	M6_DM_STATUS = -1, /* SDK refresh request, not a register */
	M6_DM_ACCEL = 0x04,
	M6_DM_DECEL = 0x05,
	M6_DM_SPEED_LIMIT = 0x06,
	M6_DM_MASTER = 0x07,
	M6_DM_ESC = 0x08,
	M6_DM_TIMEOUT = 0x09,
	M6_DM_MODE = 0x0a,
	M6_DM_RATIO = 0x14,
	M6_DM_PMAX = 0x15,
	M6_DM_VMAX = 0x16,
	M6_DM_TMAX = 0x17,
	M6_DM_I_BW = 0x18,
	M6_DM_KP_ASR = 0x19,
	M6_DM_KI_ASR = 0x1a,
	M6_DM_KP_APR = 0x1b,
	M6_DM_KI_APR = 0x1c,
	M6_DM_GREF = 0x1e,
	M6_DM_DETA = 0x1f,
	M6_DM_V_BW = 0x20,
	M6_DM_IQ_C1 = 0x21,
	M6_DM_VL_C1 = 0x22,
	M6_DM_PM = 0x50,
	M6_DM_XOUT = 0x51,
};

struct m6_dm_axis {
	uint8_t id;
	uint16_t master;
	int8_t sign;
	float zero_pm;  /* controller pm at joint zero, NAN until calibrated */
	float kt;       /* calibrated output Nm/A, zero if unavailable */
	float speed_cap; /* verified joint speed limit, rad/s */
	struct dm_limits mapping; /* read back P/V/T MAX, not ratings */
	uint32_t mode, timeout_ticks;
};

struct m6_dm_sample {
	struct dm_feedback motor; /* raw drive coordinates, temperature, fault */
	float q_rad;              /* NAN if uncalibrated or position saturated */
	float velocity_rad_s;
	float effort_nm;
	float estimated_a;        /* NAN if kt unavailable */
};

/* IDs, signs and master from the reference build. Uncalibrated. */
extern const struct m6_dm_axis m6_dm_reference[M6_DM_AXES];

int m6_dm_query(const struct m6_dm_axis *axis, enum m6_dm_reg reg,
		struct m6_dm_frame *request);
/* Return raw register bits. Use dm_bits_float() for RID 0x14 and up. */
int m6_dm_read_reply(const struct m6_dm_axis *axis, enum m6_dm_reg reg,
		     const struct m6_dm_frame *reply, uint32_t *value);
/* Parameter write frame (0x55), RAM only. Saving to flash is separate. */
int m6_dm_write_frame(const struct m6_dm_axis *axis, enum m6_dm_reg reg,
		      uint32_t raw, struct m6_dm_frame *frame);
int m6_dm_write_reply(const struct m6_dm_axis *axis, enum m6_dm_reg reg,
		      uint32_t raw, const struct m6_dm_frame *reply);
int m6_dm_feedback(const struct m6_dm_axis *axis, const struct m6_dm_frame *reply,
		   struct m6_dm_sample *sample);
/* Pure offline encoder. All six frames or no change to frames on error. */
int m6_dm_positions(const struct m6_dm_axis axes[M6_DM_AXES],
		    const float q_rad[M6_DM_AXES], const float speed_rad_s[M6_DM_AXES],
		    struct m6_dm_frame frames[M6_DM_AXES]);
#endif
