/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include "workcell.h"

/* Fixed station for this board. Always report the revision, so a host
 * with a different installation can discard the result. Coordinates in mm. */
#define TRIP_REVISION "3eca5275db8349f69c56a0863d9ad514"
static const m6_workcell trip_cell = {
	.bounds = {{-400, -400, 0}, {400, 400, 500}},
	.keepouts = {{{-431, -431, 0}, {-267, 318, 500}}},
	.count = 1,
	.margin_mm = 5,
};
