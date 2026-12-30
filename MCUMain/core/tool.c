/* SPDX-License-Identifier: Apache-2.0 */
#include "tool.h"
#include "motion.h"

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool number(const char *token, float *value) {
  if (!token || token[strspn(token, "+-0123456789.eE")])
    return false;
  char *end;
  errno = 0;
  *value = strtof(token, &end);
  return end != token && !*end && !errno && isfinite(*value);
}

static bool valid(const m6_tool *t) {
  if (t->id > 65535 || !isfinite(t->mass_g) ||
      (t->mass_g < 0 && t->mass_g != -1))
    return false;
  // Accumulate in double so a small lateral offset at z=80 exceeds the limit.
  double length2 = 0;
  for (int i = 0; i < 3; ++i) {
    if (!isfinite(t->tcp[i]) || !isfinite(t->tcp[i + 3]) ||
        fabsf(t->tcp[i + 3]) > 180)
      return false;
    const double distance = t->tcp[i];
    length2 += distance * distance;
  }
  return t->tcp[2] >= 0 && length2 <= 80 * 80;
}

static bool token(const char *text) {
  if (!text || !*text)
    return false;
  unsigned n = 0;
  for (; text[n]; ++n) {
    unsigned char c = (unsigned char)text[n];
    if (n >= M6_TOOL_PROFILE_TYPE_MAX ||
        !((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
          (c >= '0' && c <= '9') || c == '_' || c == '-'))
      return false;
  }
  return true;
}

void m6_tool_profile_bare(m6_tool_profile *profile) {
  if (!profile)
    return;
  memset(profile, 0, sizeof(*profile));
  memcpy(profile->type, "bare", 5);
  profile->mass_g = -1.0f;
}

bool m6_tool_profile_valid(const m6_tool_profile *p) {
  if (!p || p->id > 65535U || !token(p->type) ||
      !isfinite(p->height_mm) || !isfinite(p->radius_mm) ||
      !isfinite(p->mass_g) || (p->mass_g < 0 && p->mass_g != -1.0f) ||
      !(p->height_mm >= 0 && p->height_mm <= 80.00002f) ||
      !(p->radius_mm >= 0 && p->radius_mm <= 2000))
    return false;
  for (int i = 0; i < 3; ++i) {
    if (!isfinite(p->center_mm[i]) || !isfinite(p->tcp[i]) ||
        !isfinite(p->tcp[i + 3]) || fabsf(p->tcp[i + 3]) > 180)
      return false;
  }
  if (!(p->center_mm[2] >= 0 && p->center_mm[2] <= 80.00002f) ||
      fabsf(p->center_mm[2] - p->height_mm) > .001f)
    return false;
  for (int i = 0; i < 3; ++i)
    if (fabsf(p->tcp[i] - p->center_mm[i]) > .001f)
      return false;
  double length2 = 0;
  for (int i = 0; i < 3; ++i)
    length2 += (double)p->center_mm[i] * (double)p->center_mm[i];
  if (length2 > 80.0 * 80.0 || (length2 > 0 && p->radius_mm <= 0))
    return false;
  if (strcmp(p->type, "bare") == 0)
    return length2 == 0 && p->height_mm == 0 && p->radius_mm == 0;
  return true;
}

bool m6_tool_parse(m6_tool *t, size_t argc, const char *const argv[]) {
  if (!t || !argv || (argc != 2 && argc != 8 && argc != 9) || !argv[0] ||
      strcmp(argv[0], "tool"))
    return false;
  m6_tool next = M6_TOOL_DEFAULT;
  if (argc == 2) {
    if (!number(argv[1], &next.tcp[2]))
      return false;
  } else {
    if (!argv[1] || argv[1][0] < '0' || argv[1][0] > '9')
      return false;
    char *end;
    unsigned long id = strtoul(argv[1], &end, 10);
    if (*end || id > 65535)
      return false;
    next.id = (unsigned)id;
    for (int i = 0; i < 6; ++i)
      if (!number(argv[i + 2], &next.tcp[i]))
        return false;
    if (argc == 9 && (!number(argv[8], &next.mass_g) || next.mass_g < 0))
      return false;
  }
  if (!valid(&next))
    return false;
  *t = next;
  return true;
}

float m6_tool_length(const m6_tool *t) {
  return hypotf(hypotf(t->tcp[0], t->tcp[1]), t->tcp[2]);
}

static void apply_tcp(kin_model_t *model, const float tcp[6]) {
  motion_model(model, 0);
  // The bare flange and last link share axes. Express the offset in those
  // axes before applying the tool's Rz * Ry * Rx orientation.
  float xyz[3], rpy[3];
  for (int i = 0; i < 3; ++i) {
    xyz[i] = model->last_link_to_tcp.position[i] + 0.001f * tcp[i];
    rpy[i] = RAD_PER_DEG * tcp[i + 3];
  }
  kin_transform_from_xyz_rpy(&model->last_link_to_tcp, xyz, rpy);
  /* kin_transform_from_xyz_rpy can leave exact zeros as -0.0f. The desk
   * supervisor compares the bare TCP transform with memcmp, so normalize
   * zero bits here. This only affects representation, never a real angle. */
  for (int i = 0; i < 9; ++i)
    if (model->last_link_to_tcp.rotation[i] == 0)
      model->last_link_to_tcp.rotation[i] = 0.0f;
}

void m6_tool_model(kin_model_t *model, const m6_tool *t) {
  apply_tcp(model, t->tcp);
}

void m6_tool_profile_model(kin_model_t *model, const m6_tool_profile *p) {
  apply_tcp(model, p->tcp);
}

int m6_tool_json(const m6_tool *t, char *out, size_t cap) {
  if (!t || !out || !cap || !valid(t))
    return -1;
  char mass[20] = "null";
  if (t->mass_g >= 0) {
    int n = snprintf(mass, sizeof(mass), "%.9g", (double)t->mass_g);
    if (n < 0 || (size_t)n >= sizeof(mass))
      return -1;
  }
  const float *v = t->tcp;
  int n = snprintf(out, cap,
                   "{\"id\":%u,\"tcp\":[%.9g,%.9g,%.9g,%.9g,%.9g,%.9g],"
                   "\"mass_g\":%s}",
                   t->id, (double)v[0], (double)v[1], (double)v[2],
                   (double)v[3], (double)v[4], (double)v[5], mass);
  return n >= 0 && (size_t)n < cap ? n : -1;
}
