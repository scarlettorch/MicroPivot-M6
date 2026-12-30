/* SPDX-License-Identifier: Apache-2.0 */
#ifndef WRIST_H
#define WRIST_H
#include "wrist_guard.h"
#include "tool.h"
struct shell;
enum wrist_action {
	WRIST_OFF,
	WRIST_PRIME,
	WRIST_ON,
	WRIST_TARGET
};
int wrist_output(enum wrist_action action, float pm, bool jog, unsigned ms, uint64_t deadline);
/* Private to the sole trial worker while active. Zero for diagnostics. */
extern uint64_t wrist_cycle_end;
/* Written by the CAN transport on a successful target exchange. */
extern uint16_t wrist_target_code;
uint64_t wrist_now(void);
bool wrist_allowed(void);
bool wrist_inhibited(void);
const char *wrist_phase(void);
int wrist_command(const struct shell *sh, const char *s, bool locked, const m6_tool *tool);
#endif
