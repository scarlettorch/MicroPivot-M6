#include "m6.h"
#include "motion.h"
#include "plan.h"
#include "tool.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum mode { IDLE, MOVING, SETTLING, FAULT };
static const char *const modes[] = {"idle", "moving", "settling", "fault"};
static struct {
  kin_model_t model;
  m6_path path;
  float q[6], ref[6], effort[6], current[6], threshold[6];
  m6_tool tool;
  float elapsed, stable;
  bool has_effort, has_current, estimated, external, bad_feedback, estop;
  enum mode mode;
  const char *fault;
  int axis;
} arm;

void m6_init(void) {
  memset(&arm, 0, sizeof(arm));
  arm.tool = (m6_tool)M6_TOOL_DEFAULT;
  m6_tool_model(&arm.model, &arm.tool);
}

int m6_motion_active(void) {
  return arm.mode == MOVING || arm.mode == SETTLING;
}

static void hold(void) {
  memcpy(arm.ref, arm.q, sizeof(arm.q));
  arm.stable = 0;
  arm.elapsed = 0;
  arm.mode = SETTLING;
}

static void trip(const char *why, int axis) {
  if (arm.mode == FAULT)
    return;
  hold();
  arm.mode = FAULT;
  arm.fault = why;
  arm.axis = axis;
}

static int overload(void) {
  if (!arm.has_current)
    return 0;
  for (int i = 0; i < 6; i++)
    if (arm.threshold[i] > 0 && fabsf(arm.current[i]) >= arm.threshold[i])
      return i + 1;
  return 0;
}

static bool valid(const float v[6]) {
  for (int i = 0; i < 6; ++i)
    if (!isfinite(v[i]) || fabsf(v[i]) > 10000)
      return false;
  return true;
}

void m6_step(float dt, const float q[6], const float effort[6],
             const float current[6], float target[6]) {
  arm.estimated = false;
  bool first_sample = q && !arm.external;
  arm.external |= q != NULL;
  arm.has_effort = effort && valid(effort);
  arm.has_current = current && valid(current);
  if (arm.has_effort)
    memcpy(arm.effort, effort, sizeof(arm.effort));
  if (arm.has_current)
    memcpy(arm.current, current, sizeof(arm.current));
  // Once feedback is connected, losing it cannot switch to ideal loopback.
  arm.bad_feedback =
      !(dt > 0 && dt <= 0.1f) || (arm.external && (!q || !valid(q))) ||
      (current && !arm.has_current) || (effort && !arm.has_effort);
  if (arm.bad_feedback) {
    trip("feedback", 0);
    goto done;
  }
  if (q)
    memcpy(arm.q, q, sizeof(arm.q));
  if (first_sample && arm.mode == IDLE)
    memcpy(arm.ref, q, sizeof(arm.ref));
  for (int i = 0; i < 6; ++i) {
    if (fabsf(arm.q[i]) > arm.model.joints[i].maximum + 0.001f)
      trip("joint_limit", i + 1);
    if (arm.threshold[i] > 0 && !arm.has_current)
      trip("current_missing", i + 1);
  }
  int axis = overload();
  if (axis)
    trip("overcurrent", axis);
  if (arm.mode == MOVING) {
    arm.elapsed += dt;
    motion_sample(&arm.path, arm.elapsed, arm.ref);
    if (arm.elapsed >= arm.path.duration) {
      arm.mode = SETTLING;
      arm.elapsed = 0;
      arm.stable = 0;
    }
  }
  if (!q)
    memcpy(arm.q, arm.ref, sizeof(arm.q));
  if (arm.mode == SETTLING) {
    arm.elapsed += dt;
    arm.stable += dt;
    for (int i = 0; i < 6; ++i)
      if (fabsf(arm.ref[i] - arm.q[i]) > 0.0005f)
        arm.stable = 0;
    if (arm.stable >= 0.05f)
      arm.mode = IDLE;
    else if (arm.elapsed > 2)
      trip("tracking", 0);
  }
done:
  if (target)
    memcpy(target, arm.ref, sizeof(arm.ref));
}

// Use only for MuJoCo. Nominal torque/current ratios are a display
// approximation, never a conversion of physical CAN data.
void m6_sim_step(float dt, const float q[6], const float effort[6],
                 float target[6]) {
  if (!q || !effort) {
    trip("feedback", 0);
    arm.bad_feedback = true;
    if (target)
      memcpy(target, arm.ref, sizeof(arm.ref));
    return;
  }
  float estimate[6];
  for (int i = 0; i < 6; i++)
    estimate[i] = effort[i] * (i < 3 ? 4.11f / 12 : 2.5f / 3);
  m6_step(dt, q, effort, estimate, target);
  arm.estimated = true;
}

static int error(char *out, size_t cap, const char *why) {
  snprintf(out, cap, "{\"ok\":false,\"error\":\"%s\"}", why);
  return -1;
}

static void vector(char out[96], const float *v, float scale) {
  if (!v) {
    strcpy(out, "null");
    return;
  }
  snprintf(out, 96, "[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f]", (double)(v[0] * scale),
           (double)(v[1] * scale), (double)(v[2] * scale),
           (double)(v[3] * scale), (double)(v[4] * scale),
           (double)(v[5] * scale));
}

static int state(char *out, size_t cap) {
  char q[96], ref[96], tcp[96], nm[96], amps[96], limits[96];
  char tool[M6_TOOL_JSON_CAP];
  if (m6_tool_json(&arm.tool, tool, sizeof(tool)) < 0)
    return error(out, cap, "buffer");
  float pose[6];
  motion_fk(&arm.model, arm.q, pose);
  vector(q, arm.q, 1 / RAD_PER_DEG);
  vector(ref, arm.ref, 1 / RAD_PER_DEG);
  vector(tcp, pose, 1);
  vector(nm, arm.has_effort ? arm.effort : NULL, 1);
  vector(amps, arm.has_current ? arm.current : NULL, 1);
  vector(limits, arm.threshold, 1);
  int n =
      snprintf(out, cap,
               "{\"ok\":true,\"mode\":\"%s\",\"source\":\"%s\",\"q_deg\":%s,"
               "\"target_deg\":%s,"
               "\"tcp\":%s,\"tool_mm\":%.4f,\"tool\":%s,\"effort_nm\":%s,"
               "\"current_a\":%s,"
               "\"current_source\":\"%s\",\"monitor_a\":%s,\"fault\":\"%s\","
               "\"axis\":%d,\"estop\":%s}",
               modes[arm.mode],
               arm.estimated  ? "mujoco"
               : arm.external ? "feedback"
                              : "loopback",
               q, ref, tcp, (double)m6_tool_length(&arm.tool), tool, nm, amps,
               !arm.has_current ? "none"
               : arm.estimated  ? "estimate"
                                : "sensor",
               limits, arm.fault ? arm.fault : "", arm.axis,
               arm.estop ? "true" : "false");
  if (n < 0 || (size_t)n >= cap)
    return error(out, cap, "buffer");
  return 0;
}

int m6_command(size_t argc, const char *const argv[], char *out, size_t cap) {
  if (cap < 768)
    return error(out, cap, "buffer");
  if (!argc || argc > 9)
    return error(out, cap, "arguments");
  const char *cmd = argv[0];
  if (!strcmp(cmd, "tool-info") && argc == 1) {
    char tool[M6_TOOL_JSON_CAP];
    if (m6_tool_json(&arm.tool, tool, sizeof(tool)) < 0)
      return error(out, cap, "buffer");
    snprintf(out, cap, "{\"ok\":true,\"tool\":%s}", tool);
    return 0;
  }
  if (!strcmp(cmd, "solutions") || !strcmp(cmd, "plan-line") ||
      !strcmp(cmd, "lift-plan")) {
    if (arm.mode != IDLE)
      return error(out, cap, arm.mode == FAULT ? "fault" : "busy");
    return m6_plan(&arm.model, arm.q,
                   arm.estimated  ? "mujoco"
                   : arm.external ? "feedback"
                                  : "loopback",
                   argc, argv, out, cap);
  }
  float a[8] = {0};
  for (size_t k = 1; k < argc; k++) {
    char *end;
    a[k - 1] = strtof(argv[k], &end);
    if (end == argv[k] || *end || !isfinite(a[k - 1]) ||
        (fabsf(a[k - 1]) > 10000 && strcmp(cmd, "tool")))
      return error(out, cap, "number");
  }
  if (!strcmp(cmd, "state") && argc == 1)
    return state(out, cap);
  if (!strcmp(cmd, "estop") && argc == 1) {
    if (!arm.estop && arm.mode != FAULT)
      hold();
    arm.estop = true;
    return state(out, cap);
  }
  if (!strcmp(cmd, "reset-estop") && argc == 1) {
    if (!arm.estop)
      return error(out, cap, "not_latched");
    if (arm.mode != IDLE || arm.bad_feedback || overload())
      return error(out, cap, "not_ready");
    arm.estop = false;
    return state(out, cap);
  }
  if (arm.estop && strcmp(cmd, "clear") && strcmp(cmd, "fk"))
    return error(out, cap, "estop");
  if (!strcmp(cmd, "stop") && argc == 1) {
    if (arm.mode != FAULT)
      hold();
    return state(out, cap);
  }
  if (!strcmp(cmd, "clear") && argc == 1) {
    if (arm.mode != FAULT)
      return error(out, cap, "no_fault");
    if (arm.bad_feedback)
      return error(out, cap, "feedback");
    if (overload())
      return error(out, cap, "overcurrent");
    for (int i = 0; i < 6; i++) {
      if (arm.threshold[i] > 0 && !arm.has_current)
        return error(out, cap, "current_missing");
      if (fabsf(arm.q[i]) > arm.model.joints[i].maximum)
        return error(out, cap, "joint_limit");
    }
    arm.fault = NULL;
    arm.axis = 0;
    hold();
    return state(out, cap);
  }
  if (!strcmp(cmd, "ik") && m6_motion_active())
    return error(out, cap, "busy");
  if ((!strcmp(cmd, "fk") || !strcmp(cmd, "ik")) && argc == 7) {
    char v[96];
    float q[6], pose[6];
    if (!strcmp(cmd, "fk")) {
      if (!motion_joints(&arm.model, a, q))
        return error(out, cap, "joint_limit");
      motion_fk(&arm.model, q, pose);
      vector(v, pose, 1);
      snprintf(out, cap, "{\"ok\":true,\"tcp\":%s}", v);
    } else {
      if (!motion_ik(&arm.model, a, arm.q, q))
        return error(out, cap, "ik_failed");
      vector(v, q, 1 / RAD_PER_DEG);
      snprintf(out, cap, "{\"ok\":true,\"q_deg\":%s}", v);
    }
    return 0;
  }
  if (arm.mode != IDLE)
    return error(out, cap, arm.mode == FAULT ? "fault" : "busy");
  if (!strcmp(cmd, "tool")) {
    m6_tool next;
    if (!m6_tool_parse(&next, argc, argv))
      return error(out, cap, argc == 2 ? "tool_length" : "tool_invalid");
    m6_tool saved = arm.tool;
    arm.tool = next;
    m6_tool_model(&arm.model, &arm.tool);
    int rc = state(out, cap);
    if (rc) {
      arm.tool = saved;
      m6_tool_model(&arm.model, &arm.tool);
    }
    return rc;
  }
  if (!strcmp(cmd, "monitor") && argc == 7) {
    for (int i = 0; i < 6; ++i) {
      if (a[i] < 0)
        return error(out, cap, "threshold");
      if (a[i] && !arm.has_current)
        return error(out, cap, "current_missing");
    }
    memcpy(arm.threshold, a, sizeof(arm.threshold));
    int axis = overload();
    if (axis)
      trip("overcurrent", axis);
    return state(out, cap);
  }
  bool joint = !strcmp(cmd, "movej"), line = !strcmp(cmd, "movel");
  if (!joint && !line && strcmp(cmd, "movep"))
    return error(out, cap, "command");
  size_t required = line && argc <= 5 ? 4 : 7;
  if (argc != required && argc != required + 1)
    return error(out, cap, "arguments");
  m6_path *path = &arm.path;
  path->n = 1;
  memcpy(path->q[0], arm.q, sizeof(arm.q));
  if (joint) {
    if (!motion_joints(&arm.model, a, path->q[1]))
      return error(out, cap, "joint_limit");
  } else if (line) {
    if (!(required == 4 ? motion_line(&arm.model, path, a)
                        : motion_line_pose(&arm.model, path, a)))
      return error(out, cap, "line_failed");
  } else if (!motion_ik(&arm.model, a, arm.q, path->q[1]))
    return error(out, cap, "ik_failed");
  float minimum = motion_min_time(path);
  path->duration = argc == required ? minimum : a[required - 1];
  if (path->duration < minimum || path->duration > 120) {
    snprintf(out, cap, "{\"ok\":false,\"error\":\"duration\",\"min_s\":%.3f}",
             (double)(ceilf(minimum * 1000) / 1000));
    return -1;
  }
  arm.elapsed = 0;
  arm.mode = MOVING;
  snprintf(out, cap, "{\"ok\":true,\"duration_s\":%.5f}",
           (double)path->duration);
  return 0;
}
