/* SPDX-License-Identifier: Apache-2.0 */
#include "stop_input.h"
#include <errno.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

static const struct gpio_dt_spec pin =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), aux_stop_gpios);
static struct gpio_callback callback;
static atomic_t online, events, acknowledged;
static struct m6_aux_stats stats;

/* The ISR never touches CAN or the session. A brief opening, even if the
 * contact recloses before the next poll, invalidates the current acknowledgement. */
static void opened(const struct device *dev, struct gpio_callback *cb, gpio_port_pins_t pins)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);
	atomic_inc(&events);
	/* Latch first. The level by interrupt service time is evidence only:
	 * a brief pulse can already have disappeared. Keep rising-edge EXTI. */
	int level = gpio_pin_get_dt(&pin);
	stats.last_us = k_cyc_to_us_floor64(k_cycle_get_64());
	++stats.interrupts;
	if (level > 0) {
		++stats.high;
	} else if (!level) {
		++stats.low;
	} else {
		++stats.read_error;
	}
}

struct m6_aux_stats m6_aux_diagnostics(void)
{
	/* PE2 is the sole writer on the single-core H723. */
	unsigned key = irq_lock();
	struct m6_aux_stats snapshot = stats;
	irq_unlock(key);
	return snapshot;
}

unsigned m6_aux_events(void)
{
	return (unsigned)atomic_get(&events);
}

int m6_aux_level(void)
{
	int level = atomic_get(&online) ? gpio_pin_get_dt(&pin) : -ENODEV;
	if (level != 0 && atomic_get(&events) == atomic_get(&acknowledged)) {
		atomic_inc(&events);
	}
	return level;
}

bool m6_aux_stopped(void)
{
	return m6_aux_level() != 0 || atomic_get(&acknowledged) != atomic_get(&events);
}

bool m6_aux_ack(unsigned before)
{
	/* The caller has observed a closed contact across two disabled scans.
	 * A concurrent interrupt advances events; never acknowledge a newer edge. */
	if (m6_aux_level() != 0 || m6_aux_events() != before) {
		return false;
	}
	atomic_set(&acknowledged, (atomic_val_t)before);
	return !m6_aux_stopped();
}

void m6_aux_init(void)
{
	/* Start latched, including a reboot with a closed contact. */
	atomic_inc(&events);
	if (!gpio_is_ready_dt(&pin) || gpio_pin_configure_dt(&pin, GPIO_INPUT)) {
		return;
	}
	gpio_init_callback(&callback, opened, BIT(pin.pin));
	if (gpio_add_callback_dt(&pin, &callback) ||
	    gpio_pin_interrupt_configure_dt(&pin, GPIO_INT_EDGE_TO_ACTIVE)) {
		return;
	}
	atomic_set(&online, 1);
}
