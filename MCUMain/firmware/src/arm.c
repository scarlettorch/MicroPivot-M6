/* SPDX-License-Identifier: Apache-2.0 */
#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

#include "app.h"
#include "m6.h"

BUILD_ASSERT(!IS_ENABLED(CONFIG_CAN), "The virtual arm must not drive a CAN bus");

#define PERIOD_MS 5
#define HEARTBEAT_MS 750
K_MUTEX_DEFINE(controller_lock);
K_TIMER_DEFINE(tick, NULL, NULL);

/* Guarded by controller_lock. Zero while idle or after cancelling a move. */
static int64_t heartbeat_deadline;

static void control_loop(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);

	k_timer_start(&tick, K_MSEC(PERIOD_MS), K_MSEC(PERIOD_MS));
	while (true) {
		/* Skip missed ticks instead of running a burst after a slow IK solve. */
		k_timer_status_sync(&tick);
		k_mutex_lock(&controller_lock, K_FOREVER);
		if (heartbeat_deadline && k_uptime_get() >= heartbeat_deadline) {
			const char *stop[] = {"estop"};
			char response[960];

			m6_command(1, stop, response, sizeof(response));
			heartbeat_deadline = 0;
		}
		m6_step(PERIOD_MS * 0.001f, NULL, NULL, NULL, NULL);
		if (!m6_motion_active()) {
			heartbeat_deadline = 0;
		}
		k_mutex_unlock(&controller_lock);
	}
}

K_THREAD_DEFINE(control, 16384, control_loop, NULL, NULL, NULL,
		K_PRIO_PREEMPT(2), 0, SYS_FOREVER_MS);

void arm_start(void)
{
	m6_init();
	k_thread_start(control);
}

static int cmd_m6(const struct shell *sh, size_t argc, char **argv)
{
	const char *args[9];
	size_t count = 0;
	char response[960];
	char *save;

	if (!mcu_base_app_comm_ready()) {
		shell_print(sh, "{\"ok\":false,\"error\":\"starting\"}");
		return -EAGAIN;
	}
	/* Zephyr drops extra characters when its command buffer fills. Never
	 * execute a prefix in place of a truncated target or duration. */
	if (sh->ctx->cmd_buff_len >= CONFIG_SHELL_CMD_BUFF_SIZE - 1) {
		shell_print(sh, "{\"ok\":false,\"error\":\"line_too_long\"}");
		return -EMSGSIZE;
	}
	if (argc == 2) {
		for (char *s = strtok_r(argv[1], " ", &save); s; s = strtok_r(NULL, " ", &save)) {
			if (count == ARRAY_SIZE(args)) {
				shell_print(sh, "{\"ok\":false,\"error\":\"arguments\"}");
				return -EINVAL;
			}
			args[count++] = s;
		}
	}
	if (!count) {
		shell_print(sh, "{\"ok\":false,\"error\":\"arguments\"}");
		return -EINVAL;
	}

	k_mutex_lock(&controller_lock, K_FOREVER);
	const char *cmd = args[0];
	int64_t now = k_uptime_get();
	if (count == 1 && !strcmp(cmd, "heartbeat")) {
		/* A late heartbeat cannot rescue a move between two timer ticks. */
		if (heartbeat_deadline && now < heartbeat_deadline) {
			heartbeat_deadline = now + HEARTBEAT_MS;
		}
		k_mutex_unlock(&controller_lock);
		shell_print(sh, "{\"ok\":true,\"source\":\"loopback\",\"heartbeat_ms\":%d}",
			    HEARTBEAT_MS);
		return 0;
	}
	int ret = m6_command(count, args, response, sizeof(response));
	if (!ret) {
		if (!strcmp(cmd, "movej") || !strcmp(cmd, "movep") || !strcmp(cmd, "movel")) {
			heartbeat_deadline = k_uptime_get() + HEARTBEAT_MS;
		} else if (!strcmp(cmd, "estop") ||
			   (!strcmp(cmd, "stop") && now < heartbeat_deadline)) {
			heartbeat_deadline = 0;
		}
	}
	k_mutex_unlock(&controller_lock);

	/* Serial output may block when the host stops reading. */
	shell_print(sh, "%s", response);
	return ret;
}

SHELL_CMD_ARG_REGISTER(m6, NULL, "MicroPivot-M6 simulation", cmd_m6, 1, SHELL_OPT_ARG_RAW);
