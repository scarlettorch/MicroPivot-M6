/* SPDX-License-Identifier: Apache-2.0 */
#ifndef M6_WRIST_GUARD_H
#define M6_WRIST_GUARD_H
#include "dm.h"

#define WRIST_RAD      0.017453292519943295f
#define WRIST_J6       5
#define WRIST_HOLD_MS  300U
#define WRIST_JOG_MS   800U
#define WRIST_LEASE_US 60000U
#define WRIST_MAX_DEG  0.15f
#ifdef M6_WRIST_RESPONSE
#define WRIST_ENCODING "nearest-p-pd24-v1"
#else
#define WRIST_ENCODING "nearest-p-v1"
#endif

struct wrist_lease {
	uint32_t token, seq;
	uint64_t due_us;
};
bool wrist_renew(struct wrist_lease *p, const char *args, uint64_t now);
bool wrist_ok(const struct m6_dm_axis *a, unsigned i, const struct m6_dm_sample *s, bool powered,
	      float q, float q0, float pm0);
bool wrist_pack(const struct m6_dm_axis *a, float pm, bool jog, unsigned elapsed_ms,
		uint8_t data[8]);
bool wrist_pack_centered(const struct m6_dm_axis *a, float pm, bool jog, unsigned elapsed_ms,
			 uint8_t data[8]);
#ifdef M6_WRIST_RESPONSE
bool wrist_target_ok(const uint8_t data[8], const struct dm_feedback *motor);
#endif
#endif
