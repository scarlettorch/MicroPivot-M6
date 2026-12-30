/* SPDX-License-Identifier: Apache-2.0 */
/* Single-owner CAN transport. Each build links exactly one USB application. */
#include <errno.h>
#include <math.h>
#include <string.h>
#include <soc.h>
#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>
#include "dm.h"
#include "motion.h"
#include "arm_can.h"

BUILD_ASSERT(!IS_ENABLED(CONFIG_CAN_SHELL) && !IS_ENABLED(CONFIG_MCU_OTA_CAN) &&
	     !IS_ENABLED(CONFIG_MCU_COMM_TRANSPORT_CAN));
BUILD_ASSERT(DT_PROP(DT_NODELABEL(fdcan2), bitrate) == 1000000);

static const struct device *const bus = DEVICE_DT_GET(DT_NODELABEL(fdcan2));
CAN_MSGQ_DEFINE(replies, 32);
K_SEM_DEFINE(sent, 0, 1);
static int tx_error;
int bus_error;
kin_model_t model;

#if (defined(M6_TIMEOUT_SETUP) || defined(M6_COMMISSION)) && defined(M6_J2_FIXTURE)
#error Maintenance and actuator builds are mutually exclusive.
#endif
#if defined(M6_TIMEOUT_SETUP) || defined(M6_COMMISSION) || defined(M6_JOG)
#ifdef M6_WRIST
#include "wrist.h"
#define inhibited wrist_inhibited()
#elif defined(M6_JOG)
#include "jog_app.h"
#include "joint_config.h"
#define inhibited jog_inhibited()
#else
static const bool inhibited = true;
#endif
#endif
struct reading axes[6];

void arm_start(void)
{
	motion_model(&model, 0);
#if defined(M6_JOG)
	if (!m6_joint_config_init(&model)) {
		bus_error = -EIO;
		return;
	}
#endif
	for (int i = 0; i < 6; i++) {
		axes[i].axis = m6_dm_reference[i];
	}
	if (!device_is_ready(bus)) {
		bus_error = -ENODEV;
		return;
	}
	const struct can_filter filter = {.id = 0, .mask = CAN_STD_ID_MASK};
	int rc = can_add_rx_filter_msgq(bus, &replies, &filter);
	bus_error = rc < 0 ? rc : can_start(bus);
}

static void complete(const struct device *dev, int rc, void *arg)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(arg);
	tx_error = rc;
	k_sem_give(&sent);
}

#ifdef M6_J2_FIXTURE
/* A single worker owns this budget once activated. 0 outside a cycle. */
int64_t cycle_end;
static int64_t deadline(int milliseconds)
{
	int64_t end = k_uptime_get() + milliseconds;
	return cycle_end && cycle_end < end ? cycle_end : end;
}
#endif

#if !defined(M6_WRIST) && !defined(M6_JOG)
static int transmit(const struct can_frame *tx)
{
	if (bus_error) {
		return bus_error;
	}
	k_msgq_purge(&replies);
	k_sem_reset(&sent);
#ifdef M6_J2_FIXTURE
	if (cycle_end && (k_uptime_get() >= cycle_end || !j2_permitted())) {
		return -ECANCELED;
	}
	int rc = can_send(bus, tx, K_NO_WAIT, complete, NULL);
	if (!rc) {
		rc = k_sem_take(&sent, K_TIMEOUT_ABS_MS(deadline(3))) ? -ETIMEDOUT : tx_error;
	}
#else
	int rc = can_send(bus, tx, K_MSEC(5), complete, NULL);
	if (!rc) {
		rc = k_sem_take(&sent, K_MSEC(10)) ? -ETIMEDOUT : tx_error;
	}
#endif
	if (rc) {
		FDCAN2->TXBCR = FDCAN2->TXBRP;
		bus_error = rc;
		(void)can_stop(bus);
	}
	return rc;
}

#ifdef M6_J2_FIXTURE
#include "fixture.h"
/* Only this separately compiled image may address a drive directly.
 * The ID, mode, gains and direction cannot be selected by the caller. */
int j2_output(enum j2_output output, float pm, float delta)
{
	struct can_frame tx = {.id = 2, .dlc = 8};
	if (output == J2_DISABLE) {
		memset(tx.data, 0xff, 7);
		tx.data[7] = 0xfd;
	} else if (output == J2_ENABLE && fixture_mapping(&axes[1].axis, 1)) {
		memset(tx.data, 0xff, 7);
		tx.data[7] = 0xfc;
	} else if (output != J2_TRACK || !fixture_pack(&axes[1].axis, pm, delta, tx.data)) {
		return -EPERM;
	}
	int rc = transmit(&tx);
	if (rc) {
		return rc;
	}
	/* Consume the response to the actual control frame. A query cannot be
	 * substituted for a missing acknowledgement. */
	int64_t end = deadline(3);
	struct can_frame rx;
	while (k_uptime_get() < end && !k_msgq_get(&replies, &rx, K_TIMEOUT_ABS_MS(end))) {
		if (rx.flags || rx.id || rx.dlc != 8) {
			continue;
		}
		struct m6_dm_frame frame = {.len = 8};
		memcpy(frame.data, rx.data, 8);
		rc = m6_dm_feedback(&axes[1].axis, &frame, &axes[1].sample);
		if (rc != -ENOMSG) {
			return rc;
		}
	}
	return -ENOMSG;
}
#endif

#else
#ifdef M6_WRIST
#define trial_now wrist_now
#define trial_allowed wrist_allowed
#define trial_cycle_end wrist_cycle_end
#endif

static int trial_transfer(const struct can_frame *tx, struct m6_dm_frame *frame, uint64_t deadline,
			  bool off, bool guarded)
{
	struct can_frame rx;
	if (k_msgq_num_used_get(&replies) && !off) {
		return -EBADMSG;
	}
	/* Always attempt an FD if TX is healthy, even when the preceding RX
	 * timed out. Only subsequent independent stationary scans confirm off. */
	if (off) {
		k_msgq_purge(&replies);
	}
	k_sem_reset(&sent);
	k_sched_lock();
	if (trial_now() >= deadline || (!off && guarded && !trial_allowed())) {
		k_sched_unlock();
		return -ECANCELED;
	}
	int rc = can_send(bus, tx, K_NO_WAIT, complete, NULL);
	k_sched_unlock();
	if (!rc) {
		while (k_sem_take(&sent, K_NO_WAIT)) {
			if (trial_now() >= deadline) {
				rc = -ETIMEDOUT;
				break;
			}
		}
		if (!rc) {
			rc = tx_error;
		}
	}
	if (rc) {
		FDCAN2->TXBCR = FDCAN2->TXBRP;
		bus_error = rc;
		(void)can_stop(bus);
		return rc;
	}
	while (k_msgq_get(&replies, &rx, K_NO_WAIT)) {
		if (trial_now() >= deadline) {
			return -ETIMEDOUT;
		}
	}
	if (trial_now() >= deadline || rx.flags || rx.id || rx.dlc != 8 ||
	    k_msgq_num_used_get(&replies)) {
		return -EBADMSG;
	}
	*frame = (struct m6_dm_frame){.len = 8};
	memcpy(frame->data, rx.data, 8);
	return 0;
}

#ifdef M6_WRIST
#include "wrist_tx.h"
#else
const char *jog_output(unsigned i, enum jog_action action, const struct jog_plan *plan,
		       unsigned ms, uint64_t deadline, struct jog_effort *rejected)
{
#ifdef M6_J6_CHECK
	if (i != 5) {
		return "target_axis";
	}
#endif
	if (bus_error || i >= 6 || axes[i].axis.id != i + 1 || axes[i].axis.master) {
		return "target_bus";
	}
	struct reading *a = &axes[i];
	struct can_frame tx = {.id = i + 1, .dlc = 8};
	if (action == JOG_OFF) {
		memset(tx.data, 0xff, 7);
		tx.data[7] = 0xfd;
	} else {
		if (!trial_allowed() || !a->ready || !plan || plan->index != i) {
			return "target_state";
		}
		if (!jog_pack(plan, &a->axis, &a->sample.motor, action, ms, tx.data, rejected)) {
			return rejected && rejected->limit_nm > 0.f ? "command_effort" : "target_pack";
		}
	}
	struct m6_dm_frame reply;
	int rc = trial_transfer(&tx, &reply, deadline, action == JOG_OFF, true);
	switch (rc) {
	case 0:
		return m6_dm_feedback(&a->axis, &reply, &a->sample) ? "target_reply" : NULL;
	case -ETIMEDOUT:
		return "target_timeout";
	case -ECANCELED:
		return "target_cancelled";
	case -EBADMSG:
		return "target_reply";
	default:
		return "target_bus";
	}
}
#endif
#endif

static int exchange(struct reading *a, enum m6_dm_reg reg, uint32_t *value,
		    const struct can_frame *tx)
{
	if (bus_error) {
		return bus_error;
	}
	if (tx->id != 0x7ff || tx->flags || tx->data[0] < 1 || tx->data[0] > 6 ||
	    tx->data[0] != a->axis.id || tx->data[1]) {
		return -EPERM;
	}
	bool allowed = (tx->dlc == 4 && tx->data[2] == 0x33 && tx->data[3] == reg) ||
		       (tx->dlc == 8 && tx->data[2] == 0xcc && reg == M6_DM_STATUS &&
			!memcmp(&tx->data[3], (uint8_t[5]){0}, 5));
#if defined(M6_TIMEOUT_SETUP) || defined(M6_COMMISSION) || (defined(M6_JOG) && !defined(M6_J6_CHECK))
	const uint8_t timeout_only[] = {0x55, 0x09, 0xd0, 0x07, 0, 0};
	allowed |= inhibited && tx->dlc == 8 && reg == M6_DM_TIMEOUT &&
		   !memcmp(&tx->data[2], timeout_only, sizeof(timeout_only));
#endif
	if (!allowed) {
		return -EPERM;
	}
#if defined(M6_WRIST) || defined(M6_JOG)
	/* A read during an energized trial shares the same absolute deadline as
	 * its entire cycle, including the second leg of read_axis(). */
	struct m6_dm_frame f;
	uint64_t deadline_us = trial_cycle_end ? trial_cycle_end : trial_now() + 3000;
	int rc = trial_transfer(tx, &f, deadline_us, false, trial_cycle_end != 0);
	if (rc) return rc;
	if (tx->data[2] == 0x55) return memcmp(f.data, tx->data, 8) ? -EBADMSG : 0;
	return reg == M6_DM_STATUS ? m6_dm_feedback(&a->axis, &f, &a->sample)
	                            : m6_dm_read_reply(&a->axis, reg, &f, value);
#else
	int rc = transmit(tx);
	if (rc) {
		return rc;
	}
#ifdef M6_J2_FIXTURE
	int64_t end = deadline(3);
#else
	int64_t end = k_uptime_get() + 40;
#endif
	struct can_frame rx;
	while (true) {
		if (k_uptime_get() >= end || k_msgq_get(&replies, &rx, K_TIMEOUT_ABS_MS(end))) {
			return -ENOMSG;
		}
		if (rx.dlc != 8 || rx.flags || rx.id != a->axis.master) {
			continue;
		}
#if defined(M6_TIMEOUT_SETUP) || defined(M6_COMMISSION)
		if (tx->data[2] == 0x55) {
			if (memcmp(rx.data, tx->data, 4)) {
				continue;
			}
			return memcmp(rx.data, tx->data, 8) ? -EBADMSG : 0;
		}
#endif
		struct m6_dm_frame f = {.id = rx.id, .len = 8};
		memcpy(f.data, rx.data, 8);
		rc = reg == M6_DM_STATUS ? m6_dm_feedback(&a->axis, &f, &a->sample)
					 : m6_dm_read_reply(&a->axis, reg, &f, value);
		if (rc != -ENOMSG) {
			return rc;
		}
	}
#endif
}

int request(struct reading *a, enum m6_dm_reg reg, uint32_t *value)
{
	struct m6_dm_frame query;
	if (m6_dm_query(&a->axis, reg, &query)) {
		return -EINVAL;
	}
	bool status = reg == M6_DM_STATUS;
	if (query.id != 0x7ff || query.data[2] != (status ? 0xcc : 0x33)) {
		return -EPERM;
	}
	struct can_frame tx = {.id = 0x7ff, .dlc = status ? 8 : 4};
	memcpy(tx.data, query.data, 4);
	return exchange(a, reg, value, &tx);
}

int read_output_angle(struct reading *a)
{
	uint32_t raw;
	int rc = request(a, M6_DM_XOUT, &raw);
	if (!rc) {
		a->xout = dm_bits_float(raw);
		a->q = a->axis.sign * remainderf(a->xout, 6.28318530718f);
	}
	return rc;
}

int read_axis(struct reading *a, bool full, int *failed)
{
	static const enum m6_dm_reg config[] = {M6_DM_ESC,     M6_DM_MASTER, M6_DM_MODE,
						M6_DM_TIMEOUT, M6_DM_RATIO,  M6_DM_PMAX,
						M6_DM_VMAX,    M6_DM_TMAX};
	uint32_t val[8];
	int rc;
	if (full || !a->ready) {
		a->ready = false;
		for (size_t i = 0; i < ARRAY_SIZE(config); i++) {
			*failed = config[i];
			rc = request(a, config[i], &val[i]);
			if (rc) {
				return rc;
			}
		}
		a->axis.mode = val[2];
		a->axis.timeout_ticks = val[3];
		a->ratio = dm_bits_float(val[4]);
		a->axis.mapping = (struct dm_limits){dm_bits_float(val[5]), dm_bits_float(val[6]),
						     dm_bits_float(val[7])};
		a->ready = true;
	}
	if (full) {
		*failed = M6_DM_PM;
		rc = request(a, M6_DM_PM, val);
		if (rc) {
			return rc;
		}
		a->pm = dm_bits_float(val[0]);
	}
	*failed = M6_DM_XOUT;
	rc = read_output_angle(a);
	if (rc) {
		return rc;
	}
	*failed = M6_DM_STATUS;
	return request(a, M6_DM_STATUS, NULL);
}

#if defined(M6_TIMEOUT_SETUP) || defined(M6_COMMISSION) || (defined(M6_JOG) && !defined(M6_J6_CHECK))
int write_timeout(int i)
{
	if (i < 0 || i >= 6 || !inhibited || !axes[i].ready || axes[i].axis.timeout_ticks ||
	    axes[i].sample.motor.state) {
		return -EPERM;
	}
	BUILD_ASSERT(M6_DM_TIMEOUT == 0x09);
	/* Only the volatile 100 ms value. Neither address nor value comes from USB. */
	const struct can_frame tx = {
		.id = 0x7ff,
		.dlc = 8,
		.data = {i + 1, 0, 0x55, 0x09, 0xd0, 0x07, 0, 0},
	};
	axes[i].ready = false;
	return exchange(&axes[i], M6_DM_TIMEOUT, NULL, &tx);
}
#endif
