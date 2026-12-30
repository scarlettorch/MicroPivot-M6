/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

/* Additional veto only. Neither contact state establishes power removal. */
void m6_aux_init(void);
int m6_aux_level(void); /* 0 = closed, 1 = open, negative = input error */
bool m6_aux_stopped(void);
unsigned m6_aux_events(void);
bool m6_aux_ack(unsigned events);

/* Diagnostic counters since boot. Never used for a motion decision. */
struct m6_aux_stats {
	unsigned interrupts, high, low, read_error;
	uint64_t last_us;
};
struct m6_aux_stats m6_aux_diagnostics(void);
