/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#define M6_PAYLOAD         1024
#define M6_LEASE_MS        2000
#define M6_CONTROL_COMMAND 0x4d36

struct control_sample {
	uint64_t at;
	float q[6], target[6], velocity[6], effort[6], pm[6], ratio[6], pvt[6][3];
	unsigned drive[6], id[6], master[6], mode[6], timeout[6], mos[6], motor[6];
	int sign[6], aux, phase;
	bool enabled, holding, inhibited, aux_latched;
	const char *fault, *stop_state;
	/* On a failed monitor read only. No telemetry is valid in that case. */
	const char *scan_error;
	unsigned scan_axis;
	unsigned watchdog, quiet_ms, run_seq;
};

enum control_result {
	JOB_QUEUED,
	JOB_RUNNING,
	JOB_DONE,
	JOB_FAILED,
	JOB_CANCELLED
};
bool control_read(struct control_sample *out);
bool control_submit(const float goal[6], uint32_t ms, bool next);
struct control_failure {
	unsigned limit_axis;
	float measured_deg;
};
enum control_result control_job(struct control_failure *failure);
void control_renew(void);
void control_stop(bool lock);
bool control_disable(void);
bool control_clear(void);
void m6_protocol_disconnected(void);
void control_disconnect(void);
/* Sole caller is the USB protocol thread. Zero means no valid reply identity. */
size_t control_dispatch(uint32_t peer, uint64_t now, const char *json, char out[M6_PAYLOAD]);
