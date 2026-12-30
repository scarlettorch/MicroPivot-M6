/* SPDX-License-Identifier: Apache-2.0 */
#ifndef M6_ARM_CAN_H
#define M6_ARM_CAN_H

#include "dm.h"
#include "motion.h"

struct reading {
	struct m6_dm_axis axis;
	struct m6_dm_sample sample;
	float ratio, pm, xout, q;
	bool ready;
};

extern struct reading axes[6];
extern kin_model_t model;
extern int bus_error;
int request(struct reading *a, enum m6_dm_reg reg, uint32_t *value);
int read_output_angle(struct reading *a);
int read_axis(struct reading *a, bool full, int *failed);
#if defined(M6_TIMEOUT_SETUP) || defined(M6_COMMISSION) || defined(M6_JOG)
int write_timeout(int i);
#endif
#ifdef M6_J2_FIXTURE
bool j2_permitted(void);
extern int64_t cycle_end;
enum j2_output {
	J2_ENABLE,
	J2_TRACK,
	J2_DISABLE
};
int j2_output(enum j2_output output, float pm, float delta);
#endif
#endif
