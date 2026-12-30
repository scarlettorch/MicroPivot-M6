/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include "jog.h"
uint64_t trial_now(void);
bool trial_allowed(void);
bool jog_inhibited(void);
extern uint64_t trial_cycle_end;
const char *jog_output(unsigned i, enum jog_action action, const struct jog_plan *plan,
		       unsigned ms, uint64_t deadline, struct jog_effort *rejected);
