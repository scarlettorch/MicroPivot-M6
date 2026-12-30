/* SPDX-License-Identifier: Apache-2.0 */
/* Exclusive joint worker transport. No USB or power transitions here. */
#include "h723_can.h"
#include "lift_audit.h"
#include <errno.h>
#include <math.h>
#include <soc.h>
#include <string.h>
#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>

BUILD_ASSERT(IS_ENABLED(CONFIG_TIMER_HAS_64BIT_CYCLE_COUNTER));
BUILD_ASSERT(!IS_ENABLED(CONFIG_CAN_SHELL) && !IS_ENABLED(CONFIG_MCU_OTA_CAN) &&
             !IS_ENABLED(CONFIG_MCU_COMM_TRANSPORT_CAN));
BUILD_ASSERT(DT_PROP(DT_NODELABEL(fdcan2), bitrate) == 1000000);

#define PERIOD_US (1000U * M6_LIFT_PERIOD_MS)
static const struct device *const bus = DEVICE_DT_GET(DT_NODELABEL(fdcan2));
CAN_MSGQ_DEFINE(replies, 8);
K_SEM_DEFINE(sent, 0, 1);
static int tx_error;
static bool started, online, stop_signaled, monitor_only;
static bool stopped_cleanly;
static m6_monitor_error monitor_error;
static m6_group *owner;
static m6_site installation;
static m6_axis_input config[6];
static unsigned watchdog_axis;
static volatile unsigned align_stage;
static volatile unsigned align_substage;
static uint32_t dbg_tx_id, dbg_rx_id;
static uint8_t dbg_stage, dbg_rx[8], dbg_tx[8];
static uint32_t dbg_command_tx_id;
static uint8_t dbg_command_stage;
static uint8_t dbg_command_mode;
static bool transfer(const struct m6_dm_frame *tx, struct m6_dm_frame *rx,
		     uint64_t deadline_us);
static bool query(m6_axis_input *a, enum m6_dm_reg reg, uint32_t *value,
		  uint64_t end);
static uint8_t stop_dbg_states[6];
static unsigned stop_dbg_calls, stop_dbg_ok;
static float stop_dbg_disc[6], stop_dbg_vel[6], stop_dbg_torque[6], stop_dbg_out[6];
static uint64_t stop_dbg_age_us[6];

uint64_t m6_can_now_us(void) { return k_cyc_to_us_floor64(k_cycle_get_64()); }

bool m6_can_start(void) {
  if (started)
    return false;
  started = true;
  if (!device_is_ready(bus))
    return false;
  const struct can_filter filter = {.id = 0, .mask = CAN_STD_ID_MASK};
  if (can_add_rx_filter_msgq(bus, &replies, &filter) < 0 || can_start(bus))
    return false;
  online = true;
  return true;
}

bool m6_can_control_ready(void)
{
	return started && online && !monitor_only;
}

static void complete(const struct device *dev, int rc, void *arg) {
  ARG_UNUSED(dev);
  ARG_UNUSED(arg);
  tx_error = rc;
  k_sem_give(&sent);
}

static void request_site_stop(void) {
  if (owner && !stop_signaled) {
    stop_signaled = true;
    m6_abort_move(&owner->motion);
    installation.stop_all(installation.context);
  }
}

static bool offline(void) {
  if (online) {
    online = false;
    uint32_t pending = FDCAN2->TXBRP;
    FDCAN2->TXBCR = pending;
    // Zephyr's can_stop can block entering init mode. Request the
    // independent stop first, even when the last CAN TX is uncertain.
    request_site_stop();
    // If the drives boot late, a read may have no CAN acknowledgement.
    // Let hardware finish cancelling before INIT freezes the TX queue.
    // Never add this delay to the powered path or retry an uncertain TX.
    if (monitor_only && !owner && pending) {
      uint64_t begin = m6_can_now_us();
      while ((FDCAN2->TXBRP & pending) && m6_can_now_us() - begin < 1000U) {
      }
    }
    stopped_cleanly = can_stop(bus) == 0;
  }
  return false;
}

m6_monitor_error m6_monitor_last_error(void) { return monitor_error; }

bool m6_monitor_reopen(void) {
  if (!monitor_only || owner || !started)
    return false;
  if (online)
    return true;
  if (!stopped_cleanly || FDCAN2->TXBRP) {
    monitor_error.reason = stopped_cleanly ? "can_pending" : "can_stop";
    return false;
  }
  /* No motion owner can use this bus. Clear stale replies only with CAN
   * stopped and without outstanding TX, before opening a new read session. */
  k_msgq_purge(&replies);
  k_sem_reset(&sent);
  if (can_start(bus)) {
    monitor_error.reason = "can_start";
    return false;
  }
  stopped_cleanly = false;
  online = true;
  /* Leaving INIT does not mean M_CAN has finished bus-off recovery.
   * Wait only on a clean monitor reopen, never on a motion deadline.
   * At 1 Mbit/s an idle bus provides 129 x 11 recessive bits in ~1.42 ms. */
  for (unsigned attempt = 0; ; ++attempt) {
    enum can_state state;
    if (can_get_state(bus, &state, NULL) || state == CAN_STATE_STOPPED) {
      monitor_error.reason = "can_start";
      return offline();
    }
    if (state != CAN_STATE_BUS_OFF)
      break;
    if (attempt >= 10) {
      monitor_error.reason = "can_bus_off";
      return offline();
    }
    k_msleep(1);
  }
  return true;
}

bool m6_can_control_handover(void)
{
	if (!started || owner || !monitor_only) {
		return false;
	}
	if (online) {
		offline();
	}
	if (!stopped_cleanly || FDCAN2->TXBRP) {
		monitor_error.reason = stopped_cleanly ? "can_pending" : "can_stop";
		return false;
	}
	k_msgq_purge(&replies);
	k_sem_reset(&sent);
	if (can_start(bus)) {
		monitor_error.reason = "can_start";
		return false;
	}
	stopped_cleanly = false;
	online = true;
	monitor_only = false;
	return true;
}

bool m6_can_monitor_handover(void)
{
	if (!started || monitor_only) {
		return false;
	}
	if (online) {
		offline();
	}
	if (owner && !m6_can_control_release()) {
		return false;
	}
	monitor_only = true;
	return m6_monitor_reopen();
}

bool m6_can_control_release(void)
{
	if (!owner || online) {
		return false;
	}
	/* Desk debugging only. The session has finished its stop observation;
	 * release the single-owner claim so another session may align later. */
	owner = NULL;
	stop_signaled = false;
	monitor_error = (m6_monitor_error){0};
	return true;
}

bool m6_can_site_transfer(const struct m6_dm_frame *tx, struct m6_dm_frame *rx,
			  uint64_t deadline_us)
{
	if (!online || monitor_only || !owner || !tx || !rx) {
		return false;
	}
	return transfer(tx, rx, deadline_us);
}

bool m6_can_clear_errors(void)
{
	if (!monitor_only || owner) {
		return false;
	}
	if (!online && !m6_monitor_reopen()) {
		return false;
	}
	struct m6_dm_frame tx = {.len = 8};
	memset(tx.data, 0xff, 7);
	tx.data[7] = 0xfb;
	uint64_t end = m6_can_now_us() + 100000U;
	for (unsigned i = 0; i < M6_DM_AXES; ++i) {
		tx.id = m6_can_command_id(i);
		struct m6_dm_frame rx;
		if (!transfer(&tx, &rx, end)) {
			return false;
		}
	}
	return true;
}

uint16_t m6_can_command_id(unsigned axis)
{
	if (axis >= M6_DM_AXES) {
		return 0;
	}
	uint8_t id = config[axis].axis.id ? config[axis].axis.id
					  : m6_dm_reference[axis].id;
	enum dm_mode mode = config[axis].axis.mode ? config[axis].axis.mode : DM_MIT;
	return dm_control_id(id, mode);
}

bool m6_can_all_disabled(uint64_t deadline_us)
{
	if (!online || monitor_only || !owner) {
		return false;
	}
	for (unsigned i = 0; i < M6_DM_AXES; ++i) {
		if (!query(&config[i], M6_DM_STATUS, NULL, deadline_us) ||
		    config[i].sample.motor.state) {
			return false;
		}
	}
	return true;
}

bool m6_can_drive_tuning(m6_drive_tuning out[6], uint64_t deadline_us)
{
	static const enum m6_dm_reg regs[] = {
		M6_DM_ACCEL, M6_DM_DECEL, M6_DM_I_BW,
		M6_DM_KP_ASR, M6_DM_KI_ASR, M6_DM_KP_APR,
		M6_DM_KI_APR, M6_DM_GREF, M6_DM_DETA, M6_DM_V_BW,
		M6_DM_IQ_C1, M6_DM_VL_C1,
	};
	enum { TUNING_COUNT = sizeof(regs) / sizeof(regs[0]) };
	if (!out || !online || !monitor_only || owner) {
		return false;
	}
	m6_monitor_error saved = monitor_error;
	for (unsigned i = 0; i < M6_DM_AXES; ++i) {
		float values[TUNING_COUNT];
		for (unsigned k = 0; k < TUNING_COUNT; ++k) {
			uint32_t raw;
			if (!query(&config[i], regs[k], &raw, deadline_us)) {
				monitor_error = (m6_monitor_error){"drive_tuning", i + 1, 0};
				return false;
			}
			values[k] = dm_bits_float(raw);
		}
		out[i] = (m6_drive_tuning){
			.acc = values[0], .dec = values[1], .i_bw = values[2],
			.kp_asr = values[3], .ki_asr = values[4], .kp_apr = values[5],
			.ki_apr = values[6], .gref = values[7], .deta = values[8],
			.v_bw = values[9], .iq_c1 = values[10], .vl_c1 = values[11],
		};
	}
	monitor_error = saved;
	return true;
}

/* One outstanding request. Drop the session on unexpected traffic, even
 * a well-formed late frame. Never purge and then reuse an uncertain bus.
 * At the 1 kHz kernel tick, relative waits can exceed a whole exchange.
 * Poll only up to the absolute microsecond deadline on this worker. */
static bool transfer(const struct m6_dm_frame *tx, struct m6_dm_frame *rx,
                     uint64_t deadline_us) {
  if (tx) {
    dbg_tx_id = tx->id;
    memcpy(dbg_tx, tx->data, tx->len <= 8 ? tx->len : 8);
  }
  dbg_stage = 1;
  if (!online || !tx || !rx || tx->flags || (tx->len != 4 && tx->len != 8))
    return false;
  struct can_frame out = {.id = tx->id, .dlc = tx->len}, in;
  memcpy(out.data, tx->data, tx->len);
  if (k_msgq_num_used_get(&replies) || m6_can_now_us() >= deadline_us) {
    dbg_stage = 2;
    return offline();
  }
  int rc = can_send(bus, &out, K_NO_WAIT, complete, NULL);
  if (rc) {
    dbg_stage = 2;
    if (monitor_only)
      monitor_error.reason = rc == -ENETUNREACH ? "can_bus_off" : "can_tx_error";
    return offline();
  }
  if (monitor_only)
    monitor_error.reason = "can_tx_timeout";
  dbg_stage = 3;
  while (k_sem_take(&sent, K_NO_WAIT))
    if (m6_can_now_us() >= deadline_us)
      return offline();
  if (tx_error) {
    if (monitor_only)
      monitor_error.reason = tx_error == -ENETUNREACH ? "can_bus_off" : "can_tx_error";
    return offline();
  }
  dbg_stage = 4;
  if (monitor_only)
    monitor_error.reason = "can_rx_timeout";
  while (k_msgq_get(&replies, &in, K_NO_WAIT))
    if (m6_can_now_us() >= deadline_us)
      return offline();
  if (monitor_only)
    monitor_error.reason = "can_reply";
  if (m6_can_now_us() >= deadline_us || in.flags || in.id || in.dlc != 8 ||
      k_msgq_num_used_get(&replies)) {
    dbg_stage = 5;
    dbg_rx_id = in.id;
    memset(dbg_rx, 0, sizeof(dbg_rx));
    memcpy(dbg_rx, in.data, in.dlc <= 8 ? in.dlc : 8);
    return offline();
  }
  dbg_stage = 0;
  dbg_rx_id = in.id;
  memcpy(dbg_rx, in.data, sizeof(dbg_rx));
  *rx = (struct m6_dm_frame){.len = 8};
  memcpy(rx->data, in.data, 8);
  return true;
}

static bool query(m6_axis_input *a, enum m6_dm_reg reg, uint32_t *value,
                  uint64_t end) {
  if (monitor_only)
    monitor_error = (m6_monitor_error){"can", a->axis.id, 0};
  if (owner && owner->motion.phase != LIFT_STOP_REQUIRED &&
      !installation.permitted(installation.context, owner->calibration.epoch,
                              owner->calibration.tool_revision,
                              owner->calibration.zone_revision))
    return false;
  struct m6_dm_frame tx, rx;
  if (m6_dm_query(&a->axis, reg, &tx))
    return false;
  if (reg == M6_DM_STATUS)
    tx.len = 8; // Zero-padded SDK refresh as in arm_can.c.
  if (!transfer(&tx, &rx, end))
    return false;
  if (reg == M6_DM_STATUS) {
    if (m6_dm_feedback(&a->axis, &rx, &a->sample))
      return offline();
    if (monitor_only) {
      const struct dm_feedback *m = &a->sample.motor;
      if (m->state || m->mos_temperature >= 55 || m->motor_temperature >= 55) {
        monitor_error = (m6_monitor_error){
            m->state == 1 ? "enabled" : m->state ? "drive" : "temperature",
            a->axis.id, m->state};
        return false;
      }
    }
    return true;
  }
  return !m6_dm_read_reply(&a->axis, reg, &rx, value) || offline();
}

/* Independent read-only diagnostics for a partial bus after a power cycle.
 * Use a local axis and preserve the original scan error on success. Missing
 * peers must not prevent queries to the remaining installed IDs. */
bool m6_monitor_probe_axis(unsigned axis, unsigned *state, unsigned *mode,
                           unsigned *ticks, int *failed_reg) {
  if (!axis || axis > M6_DM_AXES || !state || !mode || !ticks || !failed_reg ||
      !monitor_only || owner || !started)
    return false;
  *failed_reg = -2;
  *state = *mode = *ticks = 0;
  m6_monitor_error saved = monitor_error;
  if (!m6_monitor_reopen())
    return false;
  m6_axis_input item = {.axis = m6_dm_reference[axis - 1]};
  item.axis.mapping = (struct dm_limits){12.5f, axis <= 3 ? 10 : 30,
                                        axis <= 3 ? 28 : 10};
  static const enum m6_dm_reg regs[] = {M6_DM_STATUS, M6_DM_ESC,
                                       M6_DM_MODE, M6_DM_TIMEOUT};
  for (unsigned i = 0; i < sizeof(regs) / sizeof(regs[0]); ++i) {
    uint32_t raw = 0;
    *failed_reg = (int)regs[i];
    if (!query(&item, regs[i], &raw, m6_can_now_us() + 20000U)) {
      *state = monitor_error.drive_state;
      return offline();
    }
    if (regs[i] == M6_DM_MODE)
      *mode = raw;
    if (regs[i] == M6_DM_TIMEOUT)
      *ticks = raw;
  }
  monitor_error = saved;
  return true;
}

#if defined(M6_DESK_POS_VEL)
static bool write_register(m6_axis_input *a, enum m6_dm_reg reg, uint32_t raw,
                           uint64_t end, bool verify_read) {
  struct m6_dm_frame tx, rx;
  if (!a || m6_dm_write_frame(&a->axis, reg, raw, &tx)) {
    align_substage = 1;
    return false;
  }
  if (!transfer(&tx, &rx, end)) {
    align_substage = 2;
    return false;
  }
  if (m6_dm_write_reply(&a->axis, reg, raw, &rx)) {
    align_substage = 3;
    return false;
  }
  if (!verify_read) {
    align_substage = 0;
    return true;
  }
  uint32_t got;
  if (!query(a, reg, &got, end)) {
    align_substage = 4;
    return false;
  }
  if (got != raw) {
    align_substage = 5;
    return false;
  }
  align_substage = 0;
  return true;
}

/* Some float registers (for example DETA) do not echo the exact write bytes
 * on every drive revision. Issue the write frame, then verify by reading the
 * register back instead of comparing the immediate reply. */
static bool write_register_readback(m6_axis_input *a, enum m6_dm_reg reg,
                                    uint32_t raw, uint64_t end) {
  struct m6_dm_frame tx, rx;
  if (!a || m6_dm_write_frame(&a->axis, reg, raw, &tx)) {
    align_substage = 1;
    return false;
  }
  if (!transfer(&tx, &rx, end)) {
    align_substage = 2;
    return false;
  }
  uint32_t got;
  if (!query(a, reg, &got, end) || got != raw) {
    align_substage = 5;
    return false;
  }
  align_substage = 0;
  return true;
}

/* Switch only while all six drives are confirmed disabled. ACC/DEC are RAM
 * parameters in Krad/s^2 on the motor rotor; cfg carries output-side rad/s^2. */
static bool prepare_position_mode(const m6_commissioning *cfg, uint64_t end) {
  if (!cfg || m6_commissioning_mode(cfg) != DM_POSITION)
    return false;
  for (unsigned i = 0; i < 6; ++i) {
    float acc = cfg->posvel_accel_rad_s2[i];
    float dec = cfg->posvel_decel_rad_s2[i];
    if (!(acc > 0 && dec > 0 && isfinite(acc) && isfinite(dec)) ||
        !(config[i].ratio > 0) ||
        !write_register(&config[i], M6_DM_MODE, DM_POSITION, end, false)) {
      align_stage = 50 + i;
      return false;
    }
    config[i].axis.mode = DM_POSITION;
    uint32_t raw = dm_float_bits(acc * config[i].ratio / 1000.0f);
    if (!write_register(&config[i], M6_DM_ACCEL, raw, end, false)) {
      align_stage = 60 + i;
      return false;
    }
    raw = dm_float_bits(-dec * config[i].ratio / 1000.0f);
    if (!write_register(&config[i], M6_DM_DECEL, raw, end, false)) {
      align_stage = 70 + i;
      return false;
    }
    if (cfg->posvel_gain_override) {
      float gains[4] = {
          cfg->posvel_deta[i], cfg->posvel_v_bw[i],
          cfg->posvel_kp_apr[i], cfg->posvel_ki_apr[i],
      };
      const enum m6_dm_reg regs[4] = {
          M6_DM_DETA, M6_DM_V_BW, M6_DM_KP_APR, M6_DM_KI_APR,
      };
      for (unsigned k = 0; k < 4; ++k) {
        if (!write_register_readback(&config[i], regs[k],
                                     dm_float_bits(gains[k]), end)) {
          align_stage = 80 + i * 4 + k;
          return false;
        }
      }
    }
  }
  align_stage = 0;
  return true;
}
#endif

static bool configure(uint64_t end) {
  static const enum m6_dm_reg regs[] = {M6_DM_ESC,     M6_DM_MASTER, M6_DM_MODE,
                                        M6_DM_TIMEOUT, M6_DM_RATIO,  M6_DM_PMAX,
                                        M6_DM_VMAX,    M6_DM_TMAX};
  for (int i = 0; i < 6; ++i) {
    uint32_t raw[8];
    m6_axis_input *a = &config[i];
    a->axis = m6_dm_reference[i];
    for (int k = 0; k < 8; ++k)
      if (!query(a, regs[k], &raw[k], end))
        return false;
    a->axis.mode = raw[2];
    a->axis.timeout_ticks = raw[3];
    a->ratio = dm_bits_float(raw[4]);
    a->axis.mapping = (struct dm_limits){
        dm_bits_float(raw[5]), dm_bits_float(raw[6]), dm_bits_float(raw[7])};
    bool mode_ok = a->axis.mode == DM_MIT;
#if defined(M6_DESK_POS_VEL)
    mode_ok = mode_ok || a->axis.mode == DM_POSITION;
#endif
    if (!mode_ok || (!monitor_only && a->axis.timeout_ticks != 2000)) {
      if (monitor_only)
        monitor_error = (m6_monitor_error){"mode", i + 1, 0};
      return false;
    }
    if (!query(a, M6_DM_STATUS, NULL, end) || a->sample.motor.state)
      return false;
  }
  return true;
}

static bool scan(m6_cycle_input *in, uint64_t end, bool alignment) {
  for (int i = 0; i < 6; ++i) {
    m6_axis_input *a = &in->joint[i];
    *a = config[i];
    uint32_t raw;
    // Age the pair from its oldest request, not the end of a six-axis scan.
    a->received_us = m6_can_now_us();
    if (alignment) {
      if (!query(a, M6_DM_PM, &raw, end))
        return false;
      a->pm_rad = dm_bits_float(raw);
    }
    if (!query(a, M6_DM_XOUT, &raw, end) || !query(a, M6_DM_STATUS, NULL, end))
      return false;
    a->output_rad =
        a->axis.sign * remainderf(dm_bits_float(raw), 6.28318530718f);
  }
  in->now_us = m6_can_now_us();
  return in->now_us < end;
}

bool m6_can_monitor(m6_cycle_input *out) {
  if (!out || owner || (started && !monitor_only))
    return false;
  if (!started) {
    monitor_error = (m6_monitor_error){"can_start", 0, 0};
    monitor_only = true;
    if (!m6_can_start())
      return false;
  }
  if (!online)
    return false;
  uint64_t end = m6_can_now_us() + 100000U;
  memset(out, 0, sizeof(*out));
  if (!configure(end) || !scan(out, end, true))
    return offline();
  for (int i = 0; i < 6; ++i) {
    const m6_axis_input *a = &out->joint[i];
    if (a->sample.motor.state || !isfinite(a->sample.motor.velocity) ||
        !isfinite(a->output_rad) || !isfinite(a->pm_rad) ||
        a->ratio != (i < 3 ? 40 : 10) || a->axis.mapping.position != 12.5f ||
        a->axis.mapping.velocity != (i < 3 ? 10 : 30) ||
        a->axis.mapping.torque != (i < 3 ? 28 : 10)) {
      monitor_error = (m6_monitor_error){"mapping", i + 1, 0};
      return offline();
    }
  }
  monitor_error = (m6_monitor_error){0};
  return true;
}

#ifdef M6_DESK_POS_VEL
/* The drives lose TIMEOUT on power loss. The only permitted change here
 * is zero -> 2000 ticks in RAM. Do not save, enable, or retry any write.
 * The caller owns desk_access and repeats the full scan before ack. */
bool m6_monitor_restore_watchdogs(void) {
  if (!monitor_only || owner || !online || monitor_error.reason)
    return false;
  uint64_t end = m6_can_now_us() + 100000U;
  uint32_t before[6];
  for (unsigned i = 0; i < 6; ++i) {
    m6_axis_input *a = &config[i];
    if (!query(a, M6_DM_STATUS, NULL, end) ||
        !query(a, M6_DM_TIMEOUT, &before[i], end))
      return offline();
    if (before[i] != a->axis.timeout_ticks ||
        (before[i] && before[i] != 2000U) ||
        !(fabsf(a->sample.motor.velocity) <= .05f)) {
      monitor_error = (m6_monitor_error){"watchdog_changed", i + 1, 0};
      return offline();
    }
  }
  for (unsigned i = 0; i < 6; ++i) {
    if (before[i])
      continue;
    m6_axis_input *a = &config[i];
    uint32_t ticks;
    if (!query(a, M6_DM_STATUS, NULL, end) ||
        !query(a, M6_DM_TIMEOUT, &ticks, end))
      return offline();
    if (ticks || !(fabsf(a->sample.motor.velocity) <= .05f) ||
        !write_register(a, M6_DM_TIMEOUT, 2000U, end, true)) {
      monitor_error = (m6_monitor_error){"watchdog_setup", i + 1, 0};
      return offline();
    }
  }
  return true;
}
#endif

bool m6_monitor_timing_cycle(m6_cycle_input *out, unsigned cycle) {
  if (!out || !monitor_only || !online || owner || monitor_error.reason)
    return false;
  // Measure missed 5 ms periods too. This ceiling applies to read-only
  // diagnostics exclusively. No power or control transaction is permitted.
  uint64_t end = m6_can_now_us() + 3U * PERIOD_US;
  m6_axis_input *a = &config[cycle % M6_DM_AXES];
  uint32_t ticks;
  if (!query(a, M6_DM_TIMEOUT, &ticks, end))
    return offline();
  if (ticks != a->axis.timeout_ticks) {
    monitor_error = (m6_monitor_error){"watchdog_changed", a->axis.id, 0};
    return offline();
  }
  if (!scan(out, end, false))
    return offline();
  for (unsigned i = 0; i < M6_DM_AXES; ++i) {
    a = &out->joint[i];
    if (!isfinite(a->output_rad)) {
      monitor_error = (m6_monitor_error){"mapping", i + 1, 0};
      return offline();
    }
    if (!query(a, M6_DM_STATUS, NULL, end))
      return offline();
  }
  monitor_error = (m6_monitor_error){0};
  return true;
}

bool m6_can_align(m6_group *g, const m6_commissioning *cfg,
                  const kin_model_t *model, const m6_move *move,
                  const m6_cycle_input *permit, const m6_site *site,
                  uint64_t end) {
  if (!online || monitor_only || owner || !g || g->motion.phase != LIFT_LOCKED || !cfg ||
      !model || !move || !permit || !permit->consent ||
      !m6_retention_valid(cfg, permit->support_ok) ||
      !permit->cell_ok || !site || !site->permitted || !site->stop_all ||
      !cfg->epoch || cfg->epoch != permit->epoch || !cfg->tool_revision ||
      cfg->tool_revision != permit->tool_revision || !cfg->zone_revision ||
      cfg->zone_revision != permit->zone_revision ||
      !site->permitted(site->context, cfg->epoch, cfg->tool_revision,
                       cfg->zone_revision) ||
      end > permit->permit_until_us || end <= m6_can_now_us())
    return false;
  m6_cycle_input in = *permit;
  align_stage = 1;
#if defined(M6_DESK_POS_VEL)
  if (!configure(end) || !scan(&in, end, true)) {
    align_stage = 2;
    m6_abort_move(&g->motion);
    return false;
  }
  if (m6_commissioning_mode(cfg) == DM_POSITION) {
    for (unsigned i = 0; i < 6; ++i) {
      if (!(fabsf(in.joint[i].sample.motor.velocity) <=
            cfg->limits.still_rad_s[i])) {
        align_stage = 40 + i;
        m6_abort_move(&g->motion);
        return false;
      }
    }
    if (!prepare_position_mode(cfg, end)) {
      m6_abort_move(&g->motion);
      return false;
    }
    align_stage = 46;
    if (!configure(end) || !scan(&in, end, true)) {
      m6_abort_move(&g->motion);
      return false;
    }
  }
#else
  if (!configure(end) || !scan(&in, end, true)) {
    align_stage = 2;
    m6_abort_move(&g->motion);
    return false;
  }
#endif
  if (
      !m6_group_plan(g, cfg, model, move, &in) ||
      !site->permitted(site->context, cfg->epoch, cfg->tool_revision,
                       cfg->zone_revision) ||
      m6_can_now_us() >= end) {
    if (!align_stage)
      align_stage = 80;
    m6_abort_move(&g->motion);
    return false;
  }
  installation = *site;
  owner = g;
  watchdog_axis = 0;
  align_stage = 0;
  return true;
}

unsigned m6_can_align_stage(void)
{
	return align_stage;
}

unsigned m6_can_align_substage(void)
{
	return align_substage;
}

void m6_can_transfer_debug(uint32_t *tx_id, uint32_t *rx_id,
			   uint8_t *stage, uint8_t *rx, uint8_t *tx)
{
	*tx_id = dbg_tx_id;
	*rx_id = dbg_rx_id;
	*stage = dbg_stage;
	memcpy(rx, dbg_rx, sizeof(dbg_rx));
	memcpy(tx, dbg_tx, sizeof(dbg_tx));
}

void m6_can_command_debug(uint32_t *tx_id, uint8_t *stage, uint8_t *mode)
{
	*tx_id = dbg_command_tx_id;
	*stage = dbg_command_stage;
	*mode = dbg_command_mode;
}

struct cycle {
  const m6_site *site;
  const m6_commissioning *cfg;
  const m6_cycle_input *in;
  uint64_t end;
};

static uint64_t clock_us(void *ctx) {
  ARG_UNUSED(ctx);
  return m6_can_now_us();
}

static bool permitted(void *ctx, uint32_t epoch, uint32_t tool, uint32_t zone) {
  const struct cycle *c = ctx;
  return online && m6_can_now_us() < c->end &&
         c->site->permitted(c->site->context, epoch, tool, zone);
}

static void stop_all(void *ctx) {
  ARG_UNUSED(ctx);
  request_site_stop();
}

static bool command(void *ctx, const struct m6_dm_frame *tx,
                    struct m6_dm_frame *rx, uint64_t deadline) {
  const struct cycle *c = ctx;
  bool valid_id = false;
  enum dm_mode mode = c ? m6_commissioning_mode(c->cfg) : DM_MIT;
  if (tx && c->in) {
    for (unsigned i = 0; i < 6; ++i)
      valid_id |= tx->id == dm_control_id(c->in->joint[i].axis.id, mode);
  }
  if (!valid_id) {
    dbg_command_tx_id = tx ? tx->id : 0;
    dbg_command_stage = 10;
    dbg_command_mode = mode;
    return false;
  }
  if (tx->flags || tx->len != 8 ||
      !memcmp(tx->data, (uint8_t[7]){255, 255, 255, 255, 255, 255, 255}, 7)) {
    dbg_command_tx_id = tx->id;
    dbg_command_stage = 11;
    dbg_command_mode = mode;
    return false;
  }
  bool ok = transfer(tx, rx, deadline < c->end ? deadline : c->end);
  if (!ok) {
    dbg_command_tx_id = tx->id;
    dbg_command_stage = dbg_stage;
    dbg_command_mode = mode;
  } else {
    dbg_command_stage = 0;
    dbg_command_tx_id = tx->id;
    dbg_command_mode = mode;
  }
  return ok;
}

bool m6_can_cycle(m6_group *g, const m6_cycle_input *permit, bool start,
                  const float ff[6], m6_group_result *r) {
  const m6_site *site = &installation;
  enum m6_bus_fault reason = M6_BUS_INTERFACE;
  m6_cycle_input in;
  struct cycle ctx = {.site = site, .cfg = NULL, .in = &in};
  m6_group_io io = {&ctx, clock_us, permitted, command, stop_all};
  if (!owner || g != owner || g->motion.phase == LIFT_STOP_REQUIRED ||
      !permit || !site->stop_all || !site->permitted || !ff || !r)
    goto failed;
  ctx.cfg = &g->calibration;
  in = *permit;
  // The worker has already spent part of this slot sampling the site and
  // calculating feedforward. Do not start a new period on entry to CAN.
  uint64_t now = m6_can_now_us();
  ctx.end = in.cycle_deadline_us;
  reason = M6_BUS_DEADLINE;
  if (ctx.end <= now || ctx.end - now > PERIOD_US)
    goto failed;
  if (g->motion.motion_deadline_us && g->motion.motion_deadline_us < ctx.end) {
    ctx.end = g->motion.motion_deadline_us;
    if (ctx.end <= now)
      goto failed;
  }
  if (in.permit_until_us < ctx.end)
    ctx.end = in.permit_until_us;
  if (g->motion.permit_until_us && g->motion.permit_until_us < ctx.end)
    ctx.end = g->motion.permit_until_us;
  if (!g->motion.last_us && g->prepare_deadline_us < ctx.end)
    ctx.end = g->prepare_deadline_us;
  reason = M6_BUS_GUARD;
  if (!in.consent || !in.cell_ok ||
      !m6_retention_valid(&g->calibration, in.support_ok) ||
      in.epoch != g->calibration.epoch ||
      in.tool_revision != g->calibration.tool_revision ||
      in.zone_revision != g->calibration.zone_revision ||
      !permitted(&ctx, in.epoch, in.tool_revision, in.zone_revision))
    goto failed;
  reason = M6_BUS_FEEDBACK;
  // A drive reset can restore a zero watchdog while USB remains connected.
  // Re-read one RID before each group, without extending the cycle budget.
  // The disabled alignment and independent power transition must still check
  // every drive. Never write a register during a powered session.
  uint32_t ticks;
  if (!query(&config[watchdog_axis], M6_DM_TIMEOUT, &ticks, ctx.end) ||
      ticks != 2000) {
    request_site_stop();
    *r = (m6_group_result){.reason = reason,
                           .axis = watchdog_axis + 1,
                           .stop_requested = stop_signaled};
    return false;
  }
  watchdog_axis = (watchdog_axis + 1) % M6_DM_AXES;
  if (!scan(&in, ctx.end, false))
    goto failed;
  return m6_group_exchange(g, &in, start, ff, &io, r);
failed:
  request_site_stop();
  if (r)
    *r = (m6_group_result){.reason = reason, .stop_requested = stop_signaled};
  return false;
}

bool m6_can_posvel_snapshot(m6_cycle_input *out, uint64_t deadline_us)
{
  if (!out || !online || monitor_only || !owner) {
    return false;
  }
  memset(out, 0, sizeof(*out));
  return scan(out, deadline_us, true);
}

bool m6_can_stop_observe(m6_stop_check *s, const m6_group *g,
                         const m6_cycle_input *site, bool power_inhibited,
                         bool restrained) {
  if (!s || (s->state != M6_STOP_WAIT && s->state != M6_STOP_SUPPORTED))
    return false;
  ++stop_dbg_calls;
  if (!owner || owner != g || g->motion.phase != LIFT_STOP_REQUIRED ||
      !power_inhibited || !site || !online)
    return m6_stop_observe(s, g, NULL, false);
  m6_cycle_input in = *site;
  uint64_t end = s->last_us + PERIOD_US + M6_STOP_OBSERVE_JITTER_US;
  if (s->deadline_us < end)
    end = s->deadline_us;
  if (!scan(&in, end, false)) {
    return m6_stop_observe(s, g, NULL, false);
  }
  for (unsigned i = 0; i < 6; ++i) {
    stop_dbg_states[i] = in.joint[i].sample.motor.state;
    const m6_axis_input *a = &in.joint[i];
    stop_dbg_disc[i] =
        fabsf(a->axis.sign * (a->sample.motor.position - g->pm0[i]) -
              (a->output_rad - g->motion.path.q[0][i]));
    stop_dbg_vel[i] = a->sample.motor.velocity;
    stop_dbg_torque[i] = a->sample.motor.torque;
    stop_dbg_out[i] = a->output_rad;
    stop_dbg_age_us[i] = in.now_us - a->received_us;
  }
  stop_dbg_ok++;
  return m6_stop_observe(s, g, &in, restrained);
}

void m6_can_stop_debug(uint8_t states[6], unsigned *calls, unsigned *scan_ok)
{
	for (unsigned i = 0; i < 6; ++i) {
		states[i] = stop_dbg_states[i];
	}
	*calls = stop_dbg_calls;
	*scan_ok = stop_dbg_ok;
}

void m6_can_stop_debug_details(float disc_rad[6], float vel[6], float torque[6],
			       float out_rad[6], uint64_t age_us[6])
{
	for (unsigned i = 0; i < 6; ++i) {
		disc_rad[i] = stop_dbg_disc[i];
		vel[i] = stop_dbg_vel[i];
		torque[i] = stop_dbg_torque[i];
		out_rad[i] = stop_dbg_out[i];
		age_us[i] = stop_dbg_age_us[i];
	}
}
