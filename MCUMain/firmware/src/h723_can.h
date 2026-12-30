/* SPDX-License-Identifier: Apache-2.0 */
#ifndef M6_H723_CAN_H
#define M6_H723_CAN_H

#include "group_io.h"
#include "retention.h"

/* Exclusive owner of FDCAN2. The diagnostic and control modes are mutually
 * exclusive until reset. No drive-enable transition or automatic job retry.
 * A separate site implementation must supervise power and restraint. */
typedef struct {
  void *context;
  bool (*permitted)(void *context, uint32_t epoch, uint32_t tool,
                    uint32_t zone);
  void (*stop_all)(void *context);
} m6_site;

bool m6_can_start(void);
uint64_t m6_can_now_us(void);
/* Desk debugging only. The bus must already be open (started). Control is
 * ready once the monitor flag is cleared and the controller is online. */
bool m6_can_control_ready(void);
/* Hand the bus between read-only diagnostics and a powered control session.
 * Both directions require all six drives confirmed disabled by the caller
 * and a clean controller stop with no outstanding transmission. */
bool m6_can_control_handover(void);
bool m6_can_monitor_handover(void);
/* Desk debugging only: drop the single-owner claim after a finished session
 * and a clean controller stop, so a later job can align the bus again. */
bool m6_can_control_release(void);
/* Desk site power transitions: exactly one request/response on the owned
 * control bus, bounded by the absolute deadline. No other user may issue
 * frames while a session is between ticks. */
bool m6_can_site_transfer(const struct m6_dm_frame *tx, struct m6_dm_frame *rx,
			  uint64_t deadline_us);
/* Desk recovery: while the diagnostic bus is open, send the Damiao
 * clear-error control frame (0xFB) to all six drives. Used after a latched
 * communication-loss state blocks the monitor scan. */
bool m6_can_clear_errors(void);
typedef struct {
	float acc, dec;
	float i_bw, kp_asr, ki_asr, kp_apr, ki_apr;
	float gref, deta, v_bw, iq_c1, vl_c1;
} m6_drive_tuning;
/* Read the current RAM control-loop parameters while all drives are disabled
 * in monitor mode. Does not write any register. */
bool m6_can_drive_tuning(m6_drive_tuning out[6], uint64_t deadline_us);
/* Control-frame id for the currently aligned drive mode. */
uint16_t m6_can_command_id(unsigned axis);
unsigned m6_can_align_stage(void);
unsigned m6_can_align_substage(void);
void m6_can_transfer_debug(uint32_t *tx_id, uint32_t *rx_id,
			   uint8_t *stage, uint8_t *rx, uint8_t *tx);
void m6_can_command_debug(uint32_t *tx_id, uint8_t *stage, uint8_t *mode);
/* Desk withdraw: poll all six STATUS replies until every drive reports
 * state 0. Uses the aligned axis configuration. */
bool m6_can_all_disabled(uint64_t deadline_us);
/* Last stop-observation scan: per-axis states and scan result. */
void m6_can_stop_debug(uint8_t states[6], unsigned *calls, unsigned *scan_ok);
void m6_can_stop_debug_details(float disc_rad[6], float vel[6], float torque[6],
			       float out_rad[6], uint64_t age_us[6]);
/* Claim an unused bus for disabled register/status queries only. */
bool m6_can_monitor(m6_cycle_input *out);
#ifdef M6_DESK_POS_VEL
/* Only during explicit fault acknowledgement, never in a read or a move. */
bool m6_monitor_restore_watchdogs(void);
#endif
/* Disabled diagnostic only. Probe the cycle workload with STATUS queries
 * in the six output slots. A full monitor scan must precede this call. */
bool m6_monitor_timing_cycle(m6_cycle_input *out, unsigned cycle);
/* Reopen only for the diagnostic owner after a clean CAN stop. */
bool m6_monitor_reopen(void);
typedef struct {
  const char *reason;
  unsigned axis, drive_state;
} m6_monitor_error;
m6_monitor_error m6_monitor_last_error(void);
/* Diagnostic only. Never supplies an alignment sample or clears a fault. */
bool m6_monitor_probe_axis(unsigned axis, unsigned *state, unsigned *mode,
                           unsigned *ticks, int *failed_reg);
/* Initialize while inhibited. Read configuration followed by a coherent
 * snapshot, without modifying any drive or allocating a motion permit. */
bool m6_can_align(m6_group *g, const m6_commissioning *cfg,
                  const kin_model_t *model, const m6_move *move,
                  const m6_cycle_input *permit, const m6_site *site,
                  uint64_t deadline_us);
/* After an independently supervised power transition. The worker supplies
 * permit->cycle_deadline_us, at most 5 ms after tick start. This includes
 * one rotating TIMEOUT read, six XOUT + status pairs and six command
 * transactions. There are no scheduled application retries. */
bool m6_can_cycle(m6_group *g, const m6_cycle_input *permit, bool start,
                  const float ff[6], m6_group_result *result);
/* Desk POS_VEL retarget: refresh PM/XOUT/STATUS while the owned group is
 * still enabled. The returned timestamp is after the six-axis scan. */
bool m6_can_posvel_snapshot(m6_cycle_input *out, uint64_t deadline_us);
/* Do not refresh a drive's watchdog when waiting for a timeout. Require
 * external confirmation that energization has already been inhibited. */
bool m6_can_stop_observe(m6_stop_check *s, const m6_group *g,
                         const m6_cycle_input *site, bool power_inhibited,
                         bool restrained);

#endif
