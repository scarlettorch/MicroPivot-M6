/* SPDX-License-Identifier: Apache-2.0 */
#ifndef M6_TRACE_H
#define M6_TRACE_H

#include <stddef.h>

#define M6_TRACE_MAX_SAMPLES 1500

enum m6_trace_mode { M6_TRACE_JOINT, M6_TRACE_XYZ, M6_TRACE_POSE };

typedef struct {
  unsigned samples, segments;
  float duration_s, end_tcp[6];
} m6_trace_info;

/* Stateless host preview. The tool offset and Cartesian targets use mm and
 * fixed XYZ degrees. XYZ retains the initial orientation. Each pair of output
 * rows lies on one monotone Hermite segment, with total absolute joint travel
 * <= max_step_deg. On failure discard outputs except info->duration_s on
 * "duration". On success return NULL. Capacity is in rows, including both
 * endpoints. */
const char *m6_trace_path(const float start_deg[6], const float tcp[6],
                          enum m6_trace_mode mode, const float target[6],
                          double max_step_deg, float (*q_deg)[6],
                          size_t capacity, m6_trace_info *info);

/* Host simulation. Use the same curve as the spatial trace and evaluate its
 * time law every 5 ms, omitting t=0 and including the exact endpoint.
 * Outputs are radians for MuJoCo. Capacity is a count of six-axis rows. */
const char *m6_trace_timed(const float start_deg[6], const float tcp[6],
                           enum m6_trace_mode mode, const float target[6],
                           unsigned ticks, float (*q_rad)[6], size_t capacity);

/* Stateless bare-coupler FK for batches of host-only quantization audits.
 * Avoid exposing the kinematic model ABI to ctypes. Returns NULL on success. */
const char *m6_trace_bare_fk(const float (*q_rad)[6], size_t count,
                             float (*tcp)[6], size_t capacity);
#endif
