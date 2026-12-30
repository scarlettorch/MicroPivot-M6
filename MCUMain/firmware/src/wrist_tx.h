/* SPDX-License-Identifier: Apache-2.0 */
/* Included exclusively in the Wrist transport. No caller-selected CAN ID,
 * motor mode, gains, direction or absolute target are accepted over USB. */
int wrist_output(enum wrist_action action, float pm, bool jog, unsigned ms, uint64_t deadline)
{
	struct reading *a = &axes[WRIST_J6];
	struct can_frame tx = {.id = 6, .dlc = 8};
	BUILD_ASSERT(WRIST_J6 == 5);
	if (bus_error || a->axis.id != 6 || a->axis.master) {
		return -EPERM;
	}
	if (action == WRIST_OFF) {
		memset(tx.data, 0xff, 7);
		tx.data[7] = 0xfd;
	} else {
		if (!a->ready || !wrist_allowed() ||
		    !wrist_pack_centered(&a->axis, pm, jog, ms, tx.data)) {
			return -EPERM;
		}
		if (action == WRIST_ON) {
			memset(tx.data, 0xff, 7);
			tx.data[7] = 0xfc;
		} else if (action == WRIST_PRIME) {
			/* Before FC, send a neutral, non-position command to displace any stale
			 * reference. This alone cannot prove the drive clears latched targets. */
			const struct dm_setpoint sp = {.position = pm};
			if (dm_pack_setpoint(DM_MIT, &a->axis.mapping, &sp, tx.data) != 8) {
				return -EINVAL;
			}
		} else if (action != WRIST_TARGET) {
			return -EINVAL;
		}
#ifdef M6_WRIST_RESPONSE
		if (action == WRIST_TARGET && !wrist_target_ok(tx.data, &a->sample.motor)) {
			return -ERANGE;
		}
#endif
	}
	struct m6_dm_frame frame;
	int rc = trial_transfer(&tx, &frame, deadline, action == WRIST_OFF, true);
	if (rc) {
		return rc;
	}
	rc = m6_dm_feedback(&a->axis, &frame, &a->sample);
	if (!rc && action == WRIST_TARGET) {
		wrist_target_code = ((uint16_t)tx.data[0] << 8) | tx.data[1];
	}
	return rc;
}
