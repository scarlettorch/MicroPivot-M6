/* SPDX-License-Identifier: Apache-2.0 */
#include "plan.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define VEC "[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f]"
#define SIX(v)                                                                 \
  (double)(v)[0], (double)(v)[1], (double)(v)[2], (double)(v)[3],              \
      (double)(v)[4], (double)(v)[5]

static int reject(char *out, size_t cap, const char *msg) {
  snprintf(out, cap, "{\"ok\":false,\"error\":\"%s\"}", msg);
  return -1;
}

static void degrees(const float q[6], float deg[6]) {
  for (int i = 0; i < 6; ++i)
    deg[i] = q[i] / RAD_PER_DEG;
}

static int candidates(const kin_model_t *m, const float seed[6],
                      const float tcp[6], const char *source, char *out,
                      size_t cap) {
  float qs[8][6], deg[6];
  unsigned count = motion_solutions(m, tcp, seed, qs);
  if (!count)
    return reject(out, cap, "ik_failed");
  degrees(seed, deg);
  int n = snprintf(out, cap,
                   "{\"ok\":true,\"source\":\"%s\",\"actuation\":false,"
                   "\"start_deg\":" VEC ",\"solutions_deg\":[",
                   source, SIX(deg));
  if (n < 0 || (size_t)n >= cap)
    return reject(out, cap, "buffer");
  size_t used = n;
  for (unsigned j = 0; j < count; ++j) {
    degrees(qs[j], deg);
    n = snprintf(out + used, cap - used, "%s" VEC, j ? "," : "", SIX(deg));
    if (n < 0 || (size_t)n >= cap - used)
      return reject(out, cap, "buffer");
    used += n;
  }
  if (cap - used < 3)
    return reject(out, cap, "buffer");
  memcpy(out + used, "]}", 3);
  return 0;
}

int m6_plan(const kin_model_t *m, const float seed[6], const char *source,
            size_t argc, const char *const argv[], char *out, size_t cap) {
  if (!argc)
    return reject(out, cap, "arguments");
  bool lift = !strcmp(argv[0], "lift-plan");
  bool list = !strcmp(argv[0], "solutions");
  if ((!list && !lift && strcmp(argv[0], "plan-line")) ||
      argc != (lift ? 1 : 7))
    return reject(out, cap, "arguments");
  float start[6], goal[6], a[6], b[6];
  for (int j = 0; j < 6; ++j) {
    if (!isfinite(seed[j]) || seed[j] < m->joints[j].minimum ||
        seed[j] > m->joints[j].maximum)
      return reject(out, cap, "joint_limit");
    if (!lift) {
      char *end;
      goal[j] = strtof(argv[j + 1], &end);
      if (*end || end == argv[j + 1] || !isfinite(goal[j]) ||
          fabsf(goal[j]) > (j < 3 ? 10000 : 360))
        return reject(out, cap, "number");
    }
  }
  if (list)
    return candidates(m, seed, goal, source, out, cap);
  m6_path path = {0};
  memcpy(path.q[0], seed, sizeof(path.q[0]));
  motion_fk(m, seed, start);
  if (lift) {
    memcpy(goal, start, sizeof(goal));
    goal[2] += 5;
  }
  if (!(lift ? motion_line(m, &path, goal) : motion_line_pose(m, &path, goal)))
    return reject(out, cap, "line_failed");
  float minimum = motion_min_time(&path);
  if (!isfinite(minimum) || minimum > (lift ? 3 : 120))
    return reject(out, cap, "duration");
  degrees(seed, a);
  degrees(path.q[path.n], b);
  motion_fk(m, path.q[path.n], goal);
  int n =
      snprintf(out, cap,
               "{\"ok\":true,\"source\":\"%s\",\"actuation\":false,"
               "\"start_deg\":" VEC ",\"end_deg\":" VEC ",\"start_tcp\":" VEC
               ",\"end_tcp\":" VEC ",\"duration_s\":%.5f,\"segments\":%u}",
               source, SIX(a), SIX(b), SIX(start), SIX(goal),
               lift ? 3.0 : ceil((double)minimum * 1000) / 1000, path.n);
  if (n < 0 || (size_t)n >= cap)
    return reject(out, cap, "buffer");
  return 0;
}

/* Pure host binding. No controller state, hardware or simulated plant. */
#ifndef __ZEPHYR__
#include "tool.h"
int m6_query_from(const float tcp[6], const float deg[6], const char *verb,
                  const float goal[6], char *out, size_t cap) {
  kin_model_t model;
  m6_tool tool = M6_TOOL_DEFAULT;
  memcpy(tool.tcp, tcp, sizeof(tool.tcp));
  char profile[M6_TOOL_JSON_CAP];
  if (m6_tool_json(&tool, profile, sizeof(profile)) < 0)
    return reject(out, cap, "tool_invalid");
  m6_tool_model(&model, &tool);
  float seed[6];
  if (!motion_joints(&model, deg, seed))
    return reject(out, cap, "joint_limit");
  char args[6][24];
  const char *argv[7] = {verb};
  for (int i = 0; i < 6; ++i) {
    snprintf(args[i], sizeof(args[i]), "%.9g", (double)goal[i]);
    argv[i + 1] = args[i];
  }
  return m6_plan(&model, seed, "host", 7, argv, out, cap);
}
#endif
