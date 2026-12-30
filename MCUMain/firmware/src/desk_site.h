/* SPDX-License-Identifier: Apache-2.0 */
#ifndef M6_DESK_SITE_H
#define M6_DESK_SITE_H

#include "../core/joint_program.h"
#include "../core/tool.h"
#include "../motor/joint_worker.h"
#include "../motor/session.h"

/* USB-driven six-axis desk jobs. Debug only. Passive retention, a simulated
 * power switch and a self-renewing site permit. H1.7 aux and desk-stop stay
 * independent cancellation paths, and desk-start must be held for the whole
 * powered move, like the single-axis jog lease. */

bool m6_desk_setup(const kin_model_t *model);
/* Update the tool used by subsequent jobs. The executor itself is unchanged;
 * only the kinematics, joint and workcell bounds and tool revision are replaced. */
bool m6_desk_set_tool(const m6_tool_profile *tool, uint32_t revision);
bool m6_desk_set_tuning(float accel, float decel, float speed, float still);
void m6_desk_get_tuning(float out[4]);
bool m6_desk_set_gains(float deta, float v_bw, float kp_apr, float ki_apr);
bool m6_desk_set_axis_gains(unsigned axis, float deta, float v_bw,
                            float kp_apr, float ki_apr);
void m6_desk_get_gains(float out[4]);
bool m6_desk_pending(void);
void m6_desk_clear(void);
bool m6_desk_submit(const float goal_deg[6], uint32_t duration_ms);
bool m6_desk_take(m6_joint_job *job);
bool m6_desk_submit_next(const float goal_deg[6], uint32_t duration_ms);
bool m6_desk_next_pending(void);
bool m6_desk_take_next(m6_move *move);
void m6_desk_reject_next(void);
bool m6_desk_next_error(void);
unsigned m6_desk_target_seq(void);
void m6_desk_target_done(void);
unsigned m6_desk_target_done_seq(void);

bool m6_desk_stopped(void); /* aux contact OR desk-stop OR stop_all latch */
bool m6_desk_arm(void);     /* momentary operator edge before take_power */
bool m6_desk_start(bool on);/* level held by the host for the whole move */
bool m6_desk_cancel(void);  /* latched stop request, clears the start level */
bool m6_desk_power(void);   /* simulated power-switch state for status */
bool m6_desk_armed(void);
bool m6_desk_started(void);
bool m6_desk_withdrawing(void);
void m6_desk_reset_stop(void); /* clear the desk stop latch after handback */

#endif /* M6_DESK_SITE_H */
