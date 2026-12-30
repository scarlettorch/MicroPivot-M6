#ifndef M6_H
#define M6_H

#include <stddef.h>

/* One controller per process. Serialize all calls in the transport.
 * m6_command takes tokens after "m6" and writes one JSON object (no newline).
 * 960 bytes recommended for extended state and branch lists (768 minimum). */
void m6_init(void);
int m6_motion_active(void);
int m6_command(size_t argc, const char *const argv[], char *out,
               size_t capacity);

/* q_rad=NULL for ideal loopback. NULL sensors mean unavailable.
 * Positive effort and current follow model joint direction. */
void m6_step(float dt_s, const float q_rad[6], const float effort_nm[6],
             const float current_a[6], float target_rad[6]);
void m6_sim_step(float dt, const float q[6], const float effort[6],
                 float target[6]);
#endif
