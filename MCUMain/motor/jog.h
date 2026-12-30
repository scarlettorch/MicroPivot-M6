/* SPDX-License-Identifier: Apache-2.0 */
#ifndef M6_JOG_H
#define M6_JOG_H
#include "dm.h"
#include "motion.h"

enum jog_action {
	JOG_PRIME,
	JOG_ON,
	JOG_TRACK,
	JOG_OFF
};
struct jog_plan {
	unsigned index, level, ramp_ms;
	bool advance, glide, home_leg;
	int direction;
	float degrees, kp, kd, effort_limit;
	float q0[6], pm0[6];
};
struct jog_effort {
	float estimate_nm, limit_nm;
};
#define JOG_BRAKE_FACTOR 3U
#define JOG_SMALL_APPROACH_NM 0.32f
#define JOG_ACTIVE_SPEED_RAD_S 0.16f
#define JOG_STILL_SPEED_RAD_S 0.05f
#define JOG_TICK_MS   8U
#define JOG_HOLD_MS   240U
#define JOG_DWELL_MS  160U
#define JOG_END_MS    320U
#define JOG_OTHER_DEG 0.18f
#define JOG_PAD_DEG   0.65f
#define JOG_GAP_DEG   0.45f
#define JOG_J5_ORIGIN_DEG 0.76458f
/* Only for the parked wrist approaching home. Keep per-step checks independent. */
#define JOG_J5_ENTRY_LIMIT_DEG 2.0f
#define JOG_J5_TRACK_DEG 0.35f
#define JOG_J5_SWEEP_TRACK_DEG 2.0f
#define JOG_J5_WINDOW_TICKS 64U
#define JOG_J5_WINDOW_LIMIT_DEG 2.0f
#define JOG_J5_CONFIRM_TICKS 128U
#define JOG_J5_MIN_PROGRESS_DEG 0.01f
#define JOG_J5_SWEEP_LEVEL 6U
/* One measured J4/J5 pair for the single positive sweep only. */
#define JOG_PARK_J4_DEG 2.27f
#define JOG_PARK_J5_DEG (-8.82f)
#define JOG_J5_SWEEP_CRUISE_EQUIV_MS 14640U
#define JOG_J5_SWEEP_BLEND_MS 800U
#define JOG_J5_SWEEP_MS (JOG_HOLD_MS + JOG_J5_SWEEP_CRUISE_EQUIV_MS + JOG_J5_SWEEP_BLEND_MS + JOG_END_MS)

bool jog_plan_init(struct jog_plan *p, unsigned index, int dir, unsigned level);
bool jog_advance_init(struct jog_plan *p, unsigned index, unsigned level);
bool jog_glide_init(struct jog_plan *p, unsigned index, unsigned level);
bool jog_home_leg_init(struct jog_plan *p, unsigned index, unsigned level);
float jog_home_gap(unsigned i, float q, float pm);
bool jog_wrist_home_init(struct jog_plan *p, unsigned level);
bool jog_advance_path(const struct jog_plan *p);
bool jog_j5_entry(const struct jog_plan *p);
bool jog_j5_sweep(const struct jog_plan *p);
float jog_track_limit(const struct jog_plan *p);
bool jog_entry_aligned(const struct jog_plan *p, float q, float pm);
unsigned jog_duration(const struct jog_plan *p);
unsigned jog_blend_ms(const struct jog_plan *p);
float jog_delta(const struct jog_plan *p, unsigned ms);
float jog_rate(const struct jog_plan *p, unsigned ms);
float jog_kp(const struct jog_plan *p, unsigned ms);
bool jog_pack(const struct jog_plan *p, const struct m6_dm_axis *axis, const struct dm_feedback *fb,
	      enum jog_action action, unsigned ms, uint8_t data[8], struct jog_effort *rejected);
const char *jog_motor_check(const struct jog_plan *p, unsigned i, const struct dm_feedback *fb,
			    bool active, float reference);
const char *jog_check(const struct jog_plan *p, unsigned i, const struct dm_feedback *fb, float q,
		      bool active, float reference);
const char *jog_confirm_wrist(const struct jog_plan *p, unsigned i, const struct dm_feedback *fb,
			     float q, float previous_out_deg, float previous_motor_deg);
#endif
