/* SPDX-License-Identifier: Apache-2.0 */
/* Volatile maintenance and commissioning images only. No save, retry or auto-start. */
#ifndef M6_TIMEOUT_SETUP_H
#define M6_TIMEOUT_SETUP_H

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#define M6_TEST_TIMEOUT_TICKS 2000U

static int read_inhibited_timeout(int i, uint32_t *ticks)
{
	if (!inhibited || bus_error) {
		return -EPERM;
	}
	int rc = timeout_check(i, ticks);
	if (rc) {
		return rc;
	}
	return (!inhibited || bus_error) ? -EPERM : 0;
}

static int verify_timeout(int i)
{
	uint32_t ticks;
	int rc = read_inhibited_timeout(i, &ticks);
	if (rc) {
		return rc;
	}
	return ticks == M6_TEST_TIMEOUT_TICKS ? 0 : -EIO;
}

static int setup_timeouts_checked(int *failed, const uint32_t *expected)
{
	uint32_t before[6], now;
	int rc;

	*failed = 0;
	if (!inhibited || bus_error) {
		return -EPERM;
	}
	/* Check the complete arm before the first write. Never overwrite an
	 * unexpected user value, including a shorter nonzero timeout. */
	for (int i = 0; i < 6; ++i) {
		*failed = i + 1;
		rc = read_inhibited_timeout(i, &before[i]);
		if (rc || (before[i] && before[i] != M6_TEST_TIMEOUT_TICKS)) {
			return rc ? rc : -ERANGE;
		}
		if (expected && before[i] != expected[i]) {
			return -EAGAIN;
		}
	}
	for (int i = 0; i < 6; ++i) {
		*failed = i + 1;
		rc = read_inhibited_timeout(i, &now);
		if (rc || now != before[i]) {
			return rc ? rc : -EPERM;
		}
		if (now == M6_TEST_TIMEOUT_TICKS) {
			continue;
		}
		rc = write_timeout(i);
		if (rc) {
			return rc;
		}
		rc = verify_timeout(i);
		if (rc) {
			return rc;
		}
	}
	/* An earlier drive may have reset while the remaining axes were
	 * configured. Recheck even the drives that needed no write. */
	for (int i = 0; i < 6; ++i) {
		*failed = i + 1;
		rc = verify_timeout(i);
		if (rc) {
			return rc;
		}
	}
	*failed = 0;
	return 0;
}

#if !defined(M6_COMMISSION) && !defined(M6_JOG)
static int setup_timeouts(int *failed)
{
	return setup_timeouts_checked(failed, (const uint32_t *)0);
}
#endif

#endif
