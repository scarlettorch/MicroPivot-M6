/* SPDX-License-Identifier: Apache-2.0 */
/* Shared disabled-drive check. The owning USB application provides locked(). */
#pragma once
static int timeout_check(int i, uint32_t *ticks)
{
	struct reading *a = &axes[i];
	int reg;
	int rc = read_axis(a, true, &reg);
	if (rc) {
		return rc;
	}
	if (!locked() || !a->ready || a->axis.id != i + 1 || a->axis.master != 0 ||
	    a->axis.mode != DM_MIT || a->axis.sign != (i == 4 ? -1 : 1) ||
	    a->axis.mapping.position != 12.5f || a->axis.mapping.velocity != (i < 3 ? 10 : 30) ||
	    a->axis.mapping.torque != (i < 3 ? 28 : 10) ||
	    !(fabsf(a->pm) < a->axis.mapping.position) || !isfinite(a->q) ||
	    !(fabsf(a->sample.motor.position - a->pm) <= 0.15f * RAD_PER_DEG) ||
	    a->sample.motor.motor_temperature >= 55 || a->sample.motor.mos_temperature >= 55 ||
	    a->ratio != (i < 3 ? 40.0f : 10.0f) || a->sample.motor.state != 0 ||
	    !isfinite(a->sample.velocity_rad_s) || fabsf(a->sample.velocity_rad_s) > 0.05f) {
		return -EPERM;
	}
	*ticks = a->axis.timeout_ticks;
	return 0;
}
