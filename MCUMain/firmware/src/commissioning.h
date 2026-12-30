/* SPDX-License-Identifier: Apache-2.0 */
/* Shared by commissioning and idle jog shells. Work is synchronous with
 * respect to the USB owner. No persistent writes or implicit setup at boot. */
#ifndef M6_COMMISSIONING_H
#define M6_COMMISSIONING_H

static int commission_timeout(const struct shell *sh, bool apply)
{
	uint32_t before[6], ticks[6];
	float start[6], pm[6];
	int rc = 0, failed = 0;
	unsigned zero = 0, conflict = 0;
	if (!locked() || bus_error) {
		rc = -EPERM;
		goto fail;
	}
	for (int i = 0; i < 6; ++i) {
		failed = i + 1;
		rc = read_inhibited_timeout(i, &before[i]);
		if (rc) {
			goto fail;
		}
		start[i] = axes[i].q;
		pm[i] = axes[i].pm;
		if (!before[i]) {
			zero |= 1U << i;
		} else if (before[i] != M6_TEST_TIMEOUT_TICKS) {
			conflict |= 1U << i;
		}
	}
	/* Reject an unstable start and never turn a new reset into a write. */
	for (int pass = 0; pass < (apply ? 2 : 1); ++pass) {
		for (int i = 0; i < 6; ++i) {
			failed = i + 1;
			rc = read_inhibited_timeout(i, &ticks[i]);
			if (rc) {
				goto fail;
			}
			if (ticks[i] != (pass ? M6_TEST_TIMEOUT_TICKS : before[i]) ||
			    fabsf(axes[i].q - start[i]) > 0.15f * RAD_PER_DEG ||
			    fabsf(axes[i].pm - pm[i]) > 0.15f * RAD_PER_DEG) {
				rc = -EAGAIN;
				goto fail;
			}
		}
		if (apply && !pass) {
			if (conflict) {
				failed = 0;
				rc = -ERANGE;
				goto fail;
			}
			rc = setup_timeouts_checked(&failed, before);
			if (rc) {
				goto fail;
			}
		}
	}
	shell_print(sh, "{\"ok\":true,\"source\":\"commission\",\"actuation\":false,"
		    "\"estop\":true,\"saved\":false,\"operation\":\"%s\","
		    "\"before_zero_mask\":%u,\"conflict_mask\":%u,\"verified_100ms\":%s,"
		    "\"timeout_ticks\":[%u,%u,%u,%u,%u,%u]}",
		    apply ? "ram" : "check", zero, conflict,
		    (!conflict && (apply || !zero)) ? "true" : "false",
		    ticks[0], ticks[1], ticks[2], ticks[3], ticks[4], ticks[5]);
	return 0;
fail:
	/* A failed acknowledgment cannot prove the write did not take effect. */
	shell_print(sh, "{\"ok\":false,\"source\":\"commission\",\"actuation\":false,"
		    "\"error\":\"timeout_check\",\"id\":%d,\"rc\":%d,\"reread_required\":true}",
		    failed, rc);
	return rc;
}
#endif
