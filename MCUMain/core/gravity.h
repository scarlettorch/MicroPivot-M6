/* SPDX-License-Identifier: Apache-2.0 */
#ifndef M6_GRAVITY_H
#define M6_GRAVITY_H
#include <stdbool.h>

/* Static model, vertical base Z, bare coupler, no external support or payload.
 * q is in radians, Nm use the model joint directions. Do not use the model
 * estimate as a calibrated feed-forward command or a contact measurement. */
bool m6_gravity_bare(const float q_rad[6], float out_nm[6]);

#endif
