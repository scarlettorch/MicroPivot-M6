/* SPDX-License-Identifier: Apache-2.0 */
#ifndef M6_TOOL_H
#define M6_TOOL_H

#include "arm_kinematics.h"
#include <stdbool.h>
#include <stddef.h>

#define M6_TOOL_PROFILE_TYPE_MAX 32U

typedef struct {
  unsigned id;  /* 0..65535 */
  float tcp[6]; /* Flange XYZ in mm, fixed-axis RX RY RZ in degrees */
  float mass_g; /* Metadata only, -1 when unknown */
} m6_tool;

/* Versioned tool description shared by the binary control protocol and the
 * desk executor. Positions are in the firmware flange frame, millimetres;
 * tcp[3..5] are fixed-axis RX/RY/RZ in degrees. height_mm is the axial
 * coordinate of the working point (center_mm[2]) above the flange plane. */
typedef struct {
  unsigned id;                           /* 0..65535 */
  char type[M6_TOOL_PROFILE_TYPE_MAX + 1]; /* ASCII token */
  float height_mm;
  float center_mm[3];
  float tcp[6];
  float radius_mm;
  float mass_g;                          /* -1 when unknown */
} m6_tool_profile;

#define M6_TOOL_DEFAULT                                                        \
  { .mass_g = -1.0f }
#define M6_TOOL_PROFILE_DEFAULT                                                \
  { .id = 0U, .type = "bare", .mass_g = -1.0f }
#define M6_TOOL_JSON_CAP 160

/* Accept "tool z" or "tool id x y z rx ry rz [mass_g]". A successful
 * command replaces every field. A rejected command leaves t unchanged. */
bool m6_tool_parse(m6_tool *t, size_t argc, const char *const argv[]);

/* Rebuild from the bare flange and a validated tool definition. */
void m6_tool_model(kin_model_t *model, const m6_tool *t);
float m6_tool_length(const m6_tool *t);

/* Shared descriptor validation and kinematics. A successful profile always
 * has center_mm == height_mm and tcp XYZ == center_mm. */
void m6_tool_profile_bare(m6_tool_profile *profile);
bool m6_tool_profile_valid(const m6_tool_profile *profile);
void m6_tool_profile_model(kin_model_t *model, const m6_tool_profile *profile);

/* Write one JSON object. Return its length or -1 on error or truncation. */
int m6_tool_json(const m6_tool *t, char *out, size_t cap);

#endif
