/* SPDX-License-Identifier: Apache-2.0 */
#include "control_v1.h"
#include "app.h"
#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <mcu_comm/mcu_comm.h>

BUILD_ASSERT(CONFIG_MCU_COMM_MAX_PAYLOAD >= M6_PAYLOAD);
extern struct k_mutex desk_access;
struct request_frame {
	uint32_t from;
	atomic_val_t generation;
	int64_t received;
	char json[M6_PAYLOAD + 1];
};
K_MSGQ_DEFINE(control_queue, sizeof(struct request_frame), 4, 8);

static atomic_t generation;
void m6_protocol_disconnected(void)
{
	atomic_inc(&generation);
}

/* The common RX callback runs in the system workqueue. Never scan CAN,
 * compute paths or wait for a serial write in that context. */
int mcu_base_app_data_event(const struct mcu_comm_event *e)
{
	if (e->command != M6_CONTROL_COMMAND) {
		return -ENOTSUP;
	}
	if (e->transport != MCU_COMM_TRANSPORT_USB || e->frame_type != MCU_COMM_FRAME_DATA ||
	    e->destination != mcu_base_app_device_id_get() || e->role != MCU_COMM_ROLE_MASTER ||
	    e->device_id != mcu_comm_master_id_get() || !e->length || e->length > M6_PAYLOAD ||
	    memchr(e->data, 0, e->length)) {
		return -EINVAL;
	}
	struct request_frame frame = {
		.from = e->device_id,
		.received = k_uptime_get(),
		.generation = atomic_get(&generation),
	};
	memcpy(frame.json, e->data, e->length);
	return k_msgq_put(&control_queue, &frame, K_NO_WAIT);
}

static void protocol_thread(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);
	struct request_frame frame;
	char reply[M6_PAYLOAD];
	atomic_val_t current = 0;
	while (!k_msgq_get(&control_queue, &frame, K_FOREVER)) {
		k_mutex_lock(&desk_access, K_FOREVER);
		if (current != atomic_get(&generation)) {
			control_disconnect();
			current = atomic_get(&generation);
		}
		int64_t now = k_uptime_get();
		size_t n = frame.generation == current && now - frame.received < M6_LEASE_MS
				   ? control_dispatch(frame.from, now, frame.json, reply)
				   : 0;
		k_mutex_unlock(&desk_access);
		if (!n || current != atomic_get(&generation)) {
			continue;
		}
		const struct mcu_comm_tx tx = {
			.frame_type = MCU_COMM_FRAME_DATA,
			.destination = frame.from,
			.command = M6_CONTROL_COMMAND,
			.transport = MCU_COMM_TRANSPORT_USB,
			.data = (const uint8_t *)reply,
			.length = n,
		};
		mcu_comm_send(&tx);
	}
}
K_THREAD_DEFINE(m6_protocol, 16384, protocol_thread, NULL, NULL, NULL, K_PRIO_PREEMPT(3), 0, 0);
