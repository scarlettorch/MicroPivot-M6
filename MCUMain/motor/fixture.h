/* SPDX-License-Identifier: Apache-2.0 */
#ifndef M6_FIXTURE_H
#define M6_FIXTURE_H

#include "dm.h"

#define FIXTURE_DURATION_MS 800
#define FIXTURE_LEASE_MS    60
#define FIXTURE_READY_MS    10000
#define FIXTURE_RAD         0.017453292519943295f
#define FIXTURE_PEAK        (0.15f * FIXTURE_RAD)

/* Fixture only, other five joints physically restrained, shoulder unloaded.
 * The firmware never uses the host clock to check either deadline. */
struct fixture_permit {
	uint32_t token, seq;
	int64_t deadline;
};

bool fixture_hold(struct fixture_permit *p, uint32_t token, uint32_t seq, int64_t now);
bool fixture_mapping(const struct m6_dm_axis *a, unsigned index);
bool fixture_sample(const struct m6_dm_sample *s, unsigned index, bool active, float q, float q0,
		    float pm);
float fixture_delta(unsigned elapsed_ms);
bool fixture_pack(const struct m6_dm_axis *axis, float pm, float delta, uint8_t data[8]);

#endif
