/* SPDX-License-Identifier: Apache-2.0 */
#ifndef M6_ROUNDTRIP_H
#define M6_ROUNDTRIP_H
#include "lift_codes.h"
#include "workcell.h"

/* Fixed bare-arm rehearsal only. No session, transport or enable operation.
 * The endpoints are chained, with a zero-speed boundary on
 * each leg. No replanning or branch substitution on failure. */
#define M6_TRIP_TICKS 1600U
#define M6_WIDE_TICKS 4800U
enum m6_trip_kind { M6_SMALL, M6_WIDE };
typedef struct {
  float end_deg[4][6];
  float peak_deg_s[6];
  m6_code_report lift;
  unsigned samples;
  bool lift_height_ok;
} m6_trip_report;

/* Tracking allowance in radians for each joint, additional to rounding.
 * Optional samples include the start at index zero. Diagnostic outputs are
 * valid only on NULL return. A computed report is never a power permit. */
const char *m6_trip_audit(enum m6_trip_kind kind, const float start_deg[6],
                          const float pm_rad[6], const m6_workcell *cell,
                          const float tracking_rad[6], m6_trip_report *report,
                          float (*samples_rad)[6], unsigned capacity);
#endif
