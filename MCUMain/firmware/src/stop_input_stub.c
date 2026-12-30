/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Default joint-program build has no auxiliary stop GPIO.  Keep the small
 * compatibility surface so the motion application and protocol stay focused
 * on encoder/CAN feedback.  A build that needs the H1.7/PE2 input enables
 * M6_AUX_INPUT and links stop_input.c instead.
 */
#include "stop_input.h"

static struct m6_aux_stats stats;

void m6_aux_init(void) {}

int m6_aux_level(void)
{
	return 0;
}

bool m6_aux_stopped(void)
{
	return false;
}

unsigned m6_aux_events(void)
{
	return 0;
}

bool m6_aux_ack(unsigned events)
{
	return events == 0;
}

struct m6_aux_stats m6_aux_diagnostics(void)
{
	return stats;
}
