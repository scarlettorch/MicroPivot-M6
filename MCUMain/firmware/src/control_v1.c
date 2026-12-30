/* SPDX-License-Identifier: Apache-2.0 */
#include "control_v1.h"
#include "desk_limits.h"
#include "station.h"
#include "tool.h"
#include "joint_config.h"
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef __ZEPHYR__
#include <zephyr/kernel.h>
#endif

/* Implemented by desk_site in the firmware image and by the native fixture. */
bool m6_desk_set_tool(const m6_tool_profile *tool, uint32_t revision);
void m6_desk_get_tuning(float out[4]);

/* Strict subset of the schema: three nested objects, ASCII tokens, decimal
 * scalars and fixed-size vectors. Never search arbitrary payload text for
 * commands. The top, argument and tool key sets are checked separately so
 * ``id`` can exist at both request and tool scope without ambiguity. */
enum top_field { TOP_V, TOP_ID, TOP_OP, TOP_SESSION, TOP_ARGS, TOP_COUNT };
enum arg_field {
	ARG_AXIS,
	ARG_TOOL_REV,
	ARG_ZONE_REV,
	ARG_KIND,
	ARG_Q,
	ARG_XYZ,
	ARG_RPY,
	ARG_DURATION,
	ARG_PLAN,
	ARG_TASK,
	ARG_EXECUTE,
	ARG_TOOL,
	ARG_EXPECTED_REV,
	ARG_MM, ARG_DEG, ARG_CANDIDATES, ARG_POLICY,
	ARG_MIN_DEG, ARG_MAX_DEG,
	ARG_COUNT
};
enum desc_field { DESC_ID, DESC_TYPE, DESC_HEIGHT, DESC_CENTER, DESC_TCP, DESC_RADIUS, DESC_MASS, DESC_COUNT };
#define TOP(n)    (1U << (n))
#define ARG(n)    (1U << (n))
#define DESC(n)   (1U << (n))
#define ENVELOPE  (TOP(TOP_V) | TOP(TOP_ID) | TOP(TOP_OP) | TOP(TOP_ARGS))
#define DESC_ALL  ((1U << DESC_COUNT) - 1U)
#define SAME(a, b) (strcmp((a), (b)) == 0)
#define YES(x)     ((x) ? "true" : "false")
#define SIX(a)                                                                                     \
	(double)(a)[0], (double)(a)[1], (double)(a)[2], (double)(a)[3], (double)(a)[4],            \
		(double)(a)[5]
#define SIXU(a) (a)[0], (a)[1], (a)[2], (a)[3], (a)[4], (a)[5]
#define VEC     "[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f]"
#define UINTS   "[%u,%u,%u,%u,%u,%u]"
struct request {
	unsigned top, args, desc;
	uint32_t v, id, axis, tool_rev, zone_rev, execute_id, expected_rev;
	char op[65], session[65], kind[65], plan_id[65], task_id[65];
	float q[6], pose[6], duration, mm, deg, min_deg, max_deg;
	uint32_t max_candidates;
	char policy[65];
	m6_tool_profile tool;
};

static void space(const char **p)
{
	while (**p && strchr(" \r\n\t", **p)) {
		++*p;
	}
}

static bool take(const char **p, char c)
{
	space(p);
	if (**p != c) {
		return false;
	}
	++*p;
	return true;
}

static bool token(const char **p, char out[65])
{
	if (!take(p, '"')) {
		return false;
	}
	unsigned n = 0;
	while (((**p >= 'a' && **p <= 'z') || (**p >= 'A' && **p <= 'Z') ||
		(**p >= '0' && **p <= '9') || **p == '_' || **p == '-')) {
		if (n >= 64) {
			return false;
		}
		out[n++] = *(*p)++;
	}
	out[n] = 0;
	if (!n || **p != '"') {
		return false;
	}
	++*p;
	return true;
}

static bool digit(const char *p)
{
	return *p >= '0' && *p <= '9';
}

static bool number(const char **p, float *value, uint32_t *integer)
{
	space(p);
	const char *start = *p;
	if (!integer && **p == '-') {
		++*p;
	}
	if (!digit(*p)) {
		return false;
	}
	if (**p == '0' && digit(*p + 1)) {
		return false;
	}
	uint64_t n = 0;
	while (digit(*p)) {
		unsigned d = (unsigned)(*(*p)++ - '0');
		if (integer) {
			if (n > (UINT32_MAX - d) / 10U) {
				return false;
			}
			n = n * 10 + d;
		}
	}
	if (integer) {
		*integer = (uint32_t)n;
		return true;
	}
	if (**p == '.') {
		++*p;
		if (!digit(*p)) {
			return false;
		}
		while (digit(*p)) {
			++*p;
		}
	}
	if (**p == 'e' || **p == 'E') {
		++*p;
		if (**p == '+' || **p == '-') {
			++*p;
		}
		if (!digit(*p)) {
			return false;
		}
		while (digit(*p)) {
			++*p;
		}
	}
	char *end;
	*value = strtof(start, &end);
	return end == *p && isfinite(*value);
}

static bool null(const char **p)
{
	space(p);
	if (strncmp(*p, "null", 4) != 0) {
		return false;
	}
	*p += 4;
	return true;
}

static bool float_vector(const char **p, float *out, unsigned count,
			 float xyz_limit, float angle_limit)
{
	if (!take(p, '[')) {
		return false;
	}
	for (unsigned i = 0; i < count; ++i) {
		if ((i && !take(p, ',')) || !number(p, &out[i], NULL) ||
		    fabsf(out[i]) > (i < 3 ? xyz_limit : angle_limit)) {
			return false;
		}
	}
	return take(p, ']');
}

static bool tool_object(const char **p, m6_tool_profile *t, unsigned *fields)
{
	static const char *const keys[DESC_COUNT] = {
		"id", "type", "height_mm", "center_mm", "tcp", "radius_mm", "mass_g"};
	if (!take(p, '{')) {
		return false;
	}
	if (take(p, '}')) {
		return true;
	}
	do {
		char key[65];
		if (!token(p, key) || !take(p, ':')) {
			return false;
		}
		unsigned field = 0;
		while (field < DESC_COUNT && !SAME(key, keys[field])) {
			++field;
		}
		if (field == DESC_COUNT || (*fields & DESC(field))) {
			return false;
		}
		*fields |= DESC(field);
		if (field == DESC_ID) {
			uint32_t value;
			if (!number(p, NULL, &value) || value > 65535U) {
				return false;
			}
			t->id = value;
		} else if (field == DESC_TYPE) {
			char type[65];
			if (!token(p, type) || strlen(type) > M6_TOOL_PROFILE_TYPE_MAX) {
				return false;
			}
			memcpy(t->type, type, strlen(type) + 1);
		} else if (field == DESC_HEIGHT) {
			if (!number(p, &t->height_mm, NULL) || t->height_mm < 0 ||
			    t->height_mm > 80) {
				return false;
			}
		} else if (field == DESC_CENTER) {
			if (!float_vector(p, t->center_mm, 3, 80, 80)) {
				return false;
			}
		} else if (field == DESC_TCP) {
			if (!float_vector(p, t->tcp, 6, 80, 180)) {
				return false;
			}
		} else if (field == DESC_RADIUS) {
			if (!number(p, &t->radius_mm, NULL) || t->radius_mm < 0 ||
			    t->radius_mm > 2000) {
				return false;
			}
		} else if (field == DESC_MASS) {
			space(p);
			if (**p == 'n') {
				if (!null(p)) {
					return false;
				}
				t->mass_g = -1.0f;
			} else if (!number(p, &t->mass_g, NULL) || t->mass_g < 0) {
				return false;
			}
		}
	} while (take(p, ','));
	return take(p, '}');
}

static bool args_object(const char **p, struct request *r)
{
	static const char *const keys[ARG_COUNT] = {
		"axis", "tool_rev", "zone_rev", "kind", "q_deg", "xyz_mm", "rpy_deg",
		"duration_s", "plan_id", "task_id", "execute_id", "tool", "expected_rev",
		"position_tolerance_mm", "orientation_tolerance_deg", "max_candidates", "policy",
		"min_deg", "max_deg"};
	if (!take(p, '{')) {
		return false;
	}
	if (take(p, '}')) {
		return true;
	}
	do {
		char key[65];
		if (!token(p, key) || !take(p, ':')) {
			return false;
		}
		unsigned field = 0;
		while (field < ARG_COUNT && !SAME(key, keys[field])) {
			++field;
		}
		if (field == ARG_COUNT || (r->args & ARG(field))) {
			return false;
		}
		r->args |= ARG(field);
		if (field == ARG_AXIS) {
			if (!number(p, NULL, &r->axis) || r->axis < 1 || r->axis > 6) {
				return false;
			}
		} else if (field == ARG_TOOL_REV || field == ARG_ZONE_REV || field == ARG_EXECUTE) {
			uint32_t *dest = field == ARG_TOOL_REV ? &r->tool_rev
					  : field == ARG_ZONE_REV ? &r->zone_rev
							  : &r->execute_id;
			if (!number(p, NULL, dest) || !*dest) {
				return false;
			}
		} else if (field == ARG_EXPECTED_REV) {
			if (!number(p, NULL, &r->expected_rev)) {
				return false;
			}
		} else if (field == ARG_MM || field == ARG_DEG) {
			float *v = field == ARG_MM ? &r->mm : &r->deg;
			if (!number(p, v, NULL) || *v < 0 || *v > (field == ARG_MM ? 100 : 45)) {
				return false;
			}
		} else if (field == ARG_MIN_DEG || field == ARG_MAX_DEG) {
			float *v = field == ARG_MIN_DEG ? &r->min_deg : &r->max_deg;
			if (!number(p, v, NULL) || !isfinite(*v) || *v < -360 || *v > 360) {
				return false;
			}
		} else if (field == ARG_CANDIDATES) {
			if (!number(p, NULL, &r->max_candidates) || r->max_candidates < 1 ||
			    r->max_candidates > 3) {
				return false;
			}
		} else if (field == ARG_POLICY) {
			if (!token(p, r->policy) ||
			    !(SAME(r->policy, "STRICT") || SAME(r->policy, "KEEP_POSITION") ||
			      SAME(r->policy, "KEEP_ORIENTATION") || SAME(r->policy, "BEST_EFFORT"))) {
				return false;
			}
		} else if (field == ARG_KIND) {
			if (!token(p, r->kind)) {
				return false;
			}
		} else if (field == ARG_Q) {
			if (!float_vector(p, r->q, 6, 180, 180)) {
				return false;
			}
		} else if (field == ARG_XYZ) {
			if (!float_vector(p, r->pose, 3, 1000, 1000)) {
				return false;
			}
		} else if (field == ARG_RPY) {
			if (!float_vector(p, r->pose + 3, 3, 180, 180)) {
				return false;
			}
		} else if (field == ARG_DURATION) {
			if (!number(p, &r->duration, NULL) || r->duration <= 0 ||
			    r->duration > 120) {
				return false;
			}
		} else if (field == ARG_PLAN) {
			if (!token(p, r->plan_id)) {
				return false;
			}
		} else if (field == ARG_TASK) {
			if (!token(p, r->task_id)) {
				return false;
			}
		} else if (field == ARG_TOOL) {
			if (!tool_object(p, &r->tool, &r->desc)) {
				return false;
			}
		}
	} while (take(p, ','));
	return take(p, '}');
}

static bool request_object(const char **p, struct request *r)
{
	static const char *const keys[TOP_COUNT] = {"v", "id", "op", "session", "args"};
	if (!take(p, '{')) {
		return false;
	}
	if (take(p, '}')) {
		return true;
	}
	do {
		char key[65];
		if (!token(p, key) || !take(p, ':')) {
			return false;
		}
		unsigned field = 0;
		while (field < TOP_COUNT && !SAME(key, keys[field])) {
			++field;
		}
		if (field == TOP_COUNT || (r->top & TOP(field))) {
			return false;
		}
		r->top |= TOP(field);
		if (field == TOP_V || field == TOP_ID) {
			uint32_t *dest = field == TOP_V ? &r->v : &r->id;
			if (!number(p, NULL, dest)) {
				return false;
			}
		} else if (field == TOP_OP) {
			if (!token(p, r->op)) {
				return false;
			}
		} else if (field == TOP_SESSION) {
			if (!token(p, r->session)) {
				return false;
			}
		} else if (field == TOP_ARGS) {
			if (!args_object(p, r)) {
				return false;
			}
		}
	} while (take(p, ','));
	return take(p, '}');
}

#define HISTORY 32
static struct {
	uint32_t peer, high, generation, serial;
	uint64_t lease, idle;
	char token[32];
	bool ready;
} client;
static struct {
	bool valid, next, joint;
	unsigned run_seq;
	char id[24];
	uint64_t expires;
	uint32_t ms, tool_rev, zone_rev;
	float start[6], goal[6];
} plan;
static struct record {
	uint32_t id;
	char raw[M6_PAYLOAD + 1], reply[M6_PAYLOAD];
} cache[HISTORY];
static unsigned slot;
static struct task {
	uint32_t execute;
	char id[24];
	uint64_t at;
	enum control_result result;
	struct control_failure failure;
} tasks[HISTORY];
static unsigned latest;
static struct task *active;
static m6_tool_profile active_tool = M6_TOOL_PROFILE_DEFAULT;
static uint32_t active_tool_rev = 1U;
struct geometry {
	kin_model_t model;
	m6_workcell cell;
	bool bare;
};
static struct geometry installed;
static m6_path path;

static void build_geometry(struct geometry *g, const m6_tool_profile *tool)
{
	m6_tool_profile_model(&g->model, tool);
	g->cell = trip_cell;
	g->cell.tool_radius_mm = fmaxf(g->cell.tool_radius_mm, tool->radius_mm);
	g->bare = SAME(tool->type, "bare");
}

/* Flash values are inclusive command limits. The default model still
 * needs its commissioning allowance when no per-axis limits were set. */
static bool joint_bounds_deg(unsigned i, float *lo, float *hi, float *low, float *high)
{
	float home;
	bool valid, configured;
	if (!m6_joint_config_get(i, &home, &valid, lo, hi, &configured)) return false;
	float pad = desk_target_pad_deg(i, configured);
	*low = *lo + pad;
	*high = *hi - pad;
	return true;
}

static int format_tool(char *out, size_t cap, const m6_tool_profile *t)
{
	char mass[24] = "null";
	if (t->mass_g >= 0) {
		snprintf(mass, sizeof(mass), "%.9g", (double)t->mass_g);
	}
	return snprintf(out, cap,
			"{\"id\":%u,\"type\":\"%s\",\"height_mm\":%.5f,"
			"\"center_mm\":[%.5f,%.5f,%.5f],\"tcp\":" VEC
			",\"radius_mm\":%.9g,\"mass_g\":%s}",
			t->id, t->type, (double)t->height_mm, (double)t->center_mm[0],
			(double)t->center_mm[1], (double)t->center_mm[2], SIX(t->tcp),
			(double)t->radius_mm, mass);
}

static void update_task(uint64_t now)
{
	if (!active) {
		return;
	}
	enum control_result result = control_job(&active->failure);
	if (active->result != result) {
		active->result = result;
		active->at = now;
	}
	if (result >= JOB_DONE) {
		active = NULL;
		client.ready = false;
	}
}

static bool matches_flash_home(const float goal[6])
{
	for (unsigned i = 0; i < 6; ++i) {
		float saved, lo, hi;
		bool valid, configured;
		if (!m6_joint_config_get(i, &saved, &valid, &lo, &hi, &configured) ||
		    !valid || !(fabsf(saved - goal[i]) <= .00005f)) {
			return false;
		}
	}
	return true;
}

/* Shared by PLAN, EXECUTE and the read-only neighbourhood search. For a
 * disabled start reproduce the startup envelope, including inward recovery.
 * A powered retarget uses the measured sweep as in m6_group_replan_posvel. */
static const char *validate_path(const struct geometry *g, const struct control_sample *s,
				 const float goal[6],
				 bool joint, unsigned *axis)
{
	float envelope[6], zero[6] = {0};
	bool recovery = false, from_outside_config = false;
	*axis = 0;
	if (!m6_joint_config_ready()) return "configuration";
	path.n = 1;
	for (unsigned i = 0; i < 6; ++i) {
		float q = s->q[i] * RAD_PER_DEG;
		float end = goal[i] * RAD_PER_DEG;
		float lo, hi, low_deg, high_deg;
		if (!joint_bounds_deg(i, &lo, &hi, &low_deg, &high_deg)) return "configuration";
		envelope[i] = desk_envelope(i);
		bool outside = s->q[i] < lo || s->q[i] > hi;
		bool low = s->q[i] < low_deg;
		bool high = s->q[i] > high_deg;
		/* A measured resting pose can exceed both the configured range and
		 * the nominal model. Only a direct MOVEJ to the six valid saved
		 * angles can use this exception. Never clip the measured geometry. */
		if (!from_outside_config && (s->q[i] < lo - M6_DESK_START_EXTRA_DEG ||
					     s->q[i] > hi + M6_DESK_START_EXTRA_DEG)) {
			if (!joint || !matches_flash_home(goal)) {
				*axis = i + 1;
				return "joint_limit";
			}
			from_outside_config = true;
		}
		if (!isfinite(q) || fabsf(s->q[i]) > 180.f || !isfinite(end) ||
		    goal[i] < low_deg || goal[i] > high_deg ||
		    (outside && (s->enabled || strcmp(s->stop_state, "observed_still") ||
				 s->quiet_ms < 3000)) ||
		    (low && end <= q) || (high && end >= q)) {
			*axis = i + 1;
			return "joint_limit";
		}
		path.q[0][i] = q;
		path.q[1][i] = end;
		recovery |= low || high || outside;
	}
	bool bare = g->bare;
	if (!s->enabled && (!recovery || from_outside_config) && bare) {
		/* A single-pose test is a degenerate segment. Use static storage:
		 * m6_path contains space for 128 segments. */
		static m6_path hold;
		hold.n = 1;
		memcpy(hold.q[0], path.q[0], sizeof(hold.q[0]));
		memcpy(hold.q[1], path.q[0], sizeof(hold.q[1]));
		if (from_outside_config || !m6_path_geometry_in_cell(&g->cell, &g->model, &hold, envelope)) {
			memcpy(hold.q[0], path.q[1], sizeof(hold.q[0]));
			memcpy(hold.q[1], path.q[1], sizeof(hold.q[1]));
			recovery = m6_path_geometry_in_cell(&g->cell, &g->model, &hold, envelope);
			if (from_outside_config && !recovery) {
				return "collision";
			}
		}
	}
	/* Installed tools remain geometry previews only. */
	const float *error = s->enabled || !bare ? zero : envelope;
	if (!(recovery ? m6_path_geometry_in_cell(&g->cell, &g->model, &path, zero)
		       : m6_path_in_cell(&g->cell, &g->model, &path, error))) {
		return "collision";
	}
	return NULL;
}

static const char *select_solution(const struct geometry *g, const struct control_sample *s,
				   const float pose[6],
				   float goal[6], unsigned *axis)
{
	float seed[6], qs[8][6];
	*axis = 0;
	if (!motion_joints(&g->model, s->q, seed)) {
		return "joint_limit";
	}
	unsigned count = motion_solutions(&g->model, pose, seed, qs);
	const char *first = "ik_failed";
	for (unsigned i = 0; i < count; ++i) {
		for (unsigned j = 0; j < 6; ++j) {
			goal[j] = qs[i][j] / RAD_PER_DEG;
			/* IK can return -0.00001 degrees at an exact zero. Only
			 * normalize sub-half-millidegree noise on computed angles.
			 * Explicit MOVEJ commands never pass through this step. */
			float lo, hi, low, high;
			if (!joint_bounds_deg(j, &lo, &hi, &low, &high)) return "configuration";
			if (fabsf(goal[j] - low) < .0005f) goal[j] = low;
			else if (fabsf(goal[j] - high) < .0005f) goal[j] = high;
#ifdef M6_DESK_FIXED_TARGET
			/* Keep an unchanged held axis on its original drive target.
			 * IK roundoff would otherwise re-anchor it to the XOUT residual. */
			else if (s->holding && s->target[j] >= low && s->target[j] <= high &&
				 goal[j] >= low && goal[j] <= high &&
				 fabsf(goal[j] - s->target[j]) < .002f)
				goal[j] = s->target[j];
#endif
		}
		unsigned blocked;
		const char *error = validate_path(g, s, goal, false, &blocked);
		if (!error) {
			*axis = 0;
			return NULL;
		}
		if (!i) {
			first = error;
			*axis = blocked;
		}
	}
	return first;
}

static uint32_t minimum_ms(const float start[6], const float end[6])
{
	float delta = 0;
	for (int i = 0; i < 6; ++i) {
		delta = fmaxf(delta, fabsf(end[i] - start[i]) * RAD_PER_DEG);
	}
	/* Follow the live POS_VEL tuning so desk-tune and firmware defaults
	 * share one source of truth with desk_run.minimum_duration_ms(). */
	float tuning[4];
	m6_desk_get_tuning(tuning);
	float v = tuning[2], a = tuning[0];
	float travel = delta <= v * v / a ? 2 * sqrtf(delta / a) : delta / v + v / a;
	return 1000 + (uint32_t)ceilf(travel * 50) * 20;
}

#define CAP (M6_PAYLOAD - 112)
#define DATA(...)                                                                                  \
	do {                                                                                       \
		int n_ = snprintf(data, CAP, __VA_ARGS__);                                         \
		return n_ > 0 && n_ < CAP ? NULL : "too_large";                                    \
	} while (0)

static const char *read_joint_config(char *data)
{
	float home[6], lo[6], hi[6], low[6], high[6];
	bool hv[6], lv[6];
	for (unsigned i = 0; i < 6; ++i) {
		if (!m6_joint_config_get(i, &home[i], &hv[i], &lo[i], &hi[i], &lv[i])) return "configuration";
		float pad = desk_target_pad_deg(i, lv[i]);
		low[i] = lo[i] + pad;
		high[i] = hi[i] - pad;
	}
#define PAIRS "[[%.5f,%.5f],[%.5f,%.5f],[%.5f,%.5f],[%.5f,%.5f],[%.5f,%.5f],[%.5f,%.5f]]"
#define BOUNDS(a,b) (double)a[0], (double)b[0], (double)a[1], (double)b[1], \
	(double)a[2], (double)b[2], (double)a[3], (double)b[3], \
	(double)a[4], (double)b[4], (double)a[5], (double)b[5]
	DATA("{\"home_deg\":" VEC ",\"home_valid\":[%s,%s,%s,%s,%s,%s],"
	     "\"limits_deg\":" PAIRS ",\"target_limits_deg\":" PAIRS ","
	     "\"j6_limits_deg\":[%.5f,%.5f],"
	     "\"limit_valid\":[%s,%s,%s,%s,%s,%s],\"persistent\":true}",
	     SIX(home), YES(hv[0]), YES(hv[1]), YES(hv[2]), YES(hv[3]), YES(hv[4]), YES(hv[5]),
	     BOUNDS(lo, hi), BOUNDS(low, high), (double)lo[5], (double)hi[5],
	     YES(lv[0]), YES(lv[1]), YES(lv[2]), YES(lv[3]), YES(lv[4]), YES(lv[5]));
#undef BOUNDS
#undef PAIRS
}

/* Change one axis, wrapping angles into the protocol's RPY domain. */
static float candidate_coordinate(float value, float change, unsigned j)
{
	float result = value + change;
	if (j >= 3) {
		if (result > 180.f) result -= 360.f;
		if (result < -180.f) result += 360.f;
	}
	return result;
}

/* Each candidate changes a single translation or Euler coordinate. The
 * orientation distance for a single Rz/Ry/Rx change is its absolute angle.
 * Sample increasingly large fractions of the caller's tolerances. Never
 * create or replace a plan, acquire a lease, or send a drive command. */
static const char *reachability(const struct control_sample *s, const struct request *r,
				 char *data)
{
	unsigned axis, found = 0;
	float goal[6];
	const char *reason = select_solution(&installed, s, r->pose, goal, &axis);
	bool exact = !reason;
	unsigned limit = r->max_candidates ? r->max_candidates : 3;
	const char *policy = *r->policy ? r->policy : "BEST_EFFORT";
	bool xyz = r->mm > 0 && (SAME(policy, "KEEP_ORIENTATION") || SAME(policy, "BEST_EFFORT"));
	bool rpy = r->deg > 0 && (SAME(policy, "KEEP_POSITION") || SAME(policy, "BEST_EFFORT"));
	int n = snprintf(data, CAP, "{\"reachable\":%s,\"reason\":%s%s%s,\"axis\":%u,"
			 "\"tool_rev\":%u,\"zone_rev\":1,\"execution_supported\":%s,\"candidates\":[",
			 YES(exact), exact ? "" : "\"", exact ? "null" : reason, exact ? "" : "\"",
			 axis, (unsigned)active_tool_rev, YES(SAME(active_tool.type, "bare")));
	if (n < 0 || n >= CAP) {
		return "too_large";
	}
	size_t used = n;
	bool truncated = false;
#ifdef __ZEPHYR__
	int64_t deadline = k_uptime_get() + (s->enabled ? 350 : 950);
#endif
	/* A valid exact solution always takes precedence. */
	unsigned trials = exact ? 1 : (xyz || rpy ? 36 : 0);
	/* At most three alternatives. Retain each feasible endpoint while
	 * refining toward the original, then sort by fraction of tolerance.
	 * These are local suggestions, with no global optimality claim. */
	struct alternative {
		float pose[6], q[6], fraction, delta;
		unsigned component;
	} best[3];
	unsigned tried = 0;
	for (unsigned k = 0; k < trials && found < limit; ++k) {
		float trial[6], delta = 0.f, fraction = 0.f;
		unsigned j = 0;
		memcpy(trial, r->pose, sizeof(trial));
		if (!exact) {
			const unsigned order[6] = {2, 3, 0, 4, 1, 5};
			j = order[(k / 2) % 6];
			if (j < 3 ? !xyz : !rpy) continue;
			if (tried & (1U << (k % 12))) continue;
#ifdef __ZEPHYR__
			if (k_uptime_get() >= deadline) {
				truncated = true;
				break;
			}
#endif
			const float span = j < 3 ? r->mm : r->deg;
			const float signed_span = k % 2 ? -span : span;
			fraction = k < 12 ? .5f : k < 24 ? .75f : 1.f;
			trial[j] = candidate_coordinate(r->pose[j], signed_span * fraction, j);
			if (fabsf(trial[j]) > 1000.f || trial[j] == r->pose[j]) continue;
			unsigned ignored;
			if (select_solution(&installed, s, trial, goal, &ignored)) continue;
			tried |= 1U << (k % 12);
			float lower = k < 12 ? 0.f : k < 24 ? .5f : .75f;
			for (unsigned step = 0; step < 4; ++step) {
#ifdef __ZEPHYR__
				if (k_uptime_get() >= deadline) {
					truncated = true;
					break;
				}
#endif
				float f = (lower + fraction) * .5f;
				float candidate[6];
				trial[j] = candidate_coordinate(r->pose[j], signed_span * f, j);
				if (!select_solution(&installed, s, trial, candidate, &ignored)) {
					fraction = f;
					memcpy(goal, candidate, sizeof(goal));
				} else {
					lower = f;
				}
			}
			delta = span * fraction;
			trial[j] = candidate_coordinate(r->pose[j], signed_span * fraction, j);
		}
		unsigned slot = found++;
		while (slot && best[slot - 1].fraction > fraction) {
			best[slot] = best[slot - 1];
			--slot;
		}
		struct alternative *b = &best[slot];
		b->component = j;
		b->fraction = fraction;
		b->delta = delta;
		memcpy(b->q, goal, sizeof(b->q));
		memcpy(b->pose, trial, sizeof(b->pose));
	}
	for (unsigned index = 0; index < found; ++index) {
		const struct alternative *b = &best[index];
		const float *trial = b->pose;
		float delta = b->delta;
		unsigned j = b->component;
		/* Return nominal targets, preserving constrained coordinates exactly.
		 * PLAN.end_tcp gives the actual forward solution after rounding. */
		n = snprintf(data + used, CAP - used,
			     "%s{\"xyz_mm\":[%.5f,%.5f,%.5f],\"rpy_deg\":[%.5f,%.5f,%.5f],"
			     "\"q_deg\":" VEC ",\"position_error_mm\":%.5f,\"orientation_error_deg\":%.5f}",
			     index ? "," : "", SIX(trial), SIX(b->q),
			     (double)(j < 3 ? delta : 0), (double)(j < 3 ? 0 : delta));
		if (n < 0 || (size_t)n + 26 >= CAP - used) {
			truncated = true;
			break;
		}
		used += n;
	}
	snprintf(data + used, CAP - used, "],\"truncated\":%s}", YES(truncated));
	return NULL;
}

static const char *read_state(char *data, const struct control_sample *s)
{
	float rad[6], tcp[6];
	for (int i = 0; i < 6; ++i) {
		rad[i] = s->q[i] * RAD_PER_DEG;
	}
	motion_fk(&installed.model, rad, tcp);
	char target[96] = "null", task[32] = "null", fault[80] = "null";
	if (s->enabled) {
		snprintf(target, sizeof(target), VEC, SIX(s->target));
	}
	if (active) {
		snprintf(task, sizeof(task), "\"%s\"", active->id);
	}
	if (s->fault) {
		snprintf(fault, sizeof(fault), "\"%.64s\"", s->fault);
	}
	DATA("{\"at_ms\":%llu,\"mode\":\"%s\",\"enabled\":%s,\"locked\":%s,"
	     "\"fault\":%s,\"task_id\":%s,\"q_deg\":" VEC ",\"target_deg\":%s,"
	     "\"tcp\":" VEC ",\"velocity_rad_s\":" VEC ",\"effort_nm\":" VEC
	     ",\"current_a\":null,\"current_source\":\"none\",\"drive_state\":" UINTS
	     ",\"tool_rev\":%u,\"tool_type\":\"%s\",\"zone_rev\":1,"
	     "\"phase\":%d,\"run_seq\":%u,"
	     "\"aux\":%d,\"aux_latched\":%s,\"desk_inhibit\":%s,\"aux_state\":\"%s\","
	     "\"watchdog_ok_mask\":%u,\"timeout_ticks\":" UINTS
	     ",\"stop_state\":\"%s\",\"quiet_ms\":%u,\"pm_rad\":" VEC "}",
	     (unsigned long long)s->at,
	     s->fault                     ? "FAULT"
	     : active                     ? "RUNNING"
	     : s->holding || client.ready ? "READY"
					  : "LOCKED",
	     YES(s->enabled), YES(s->fault || (!s->enabled && !client.ready)), fault, task,
	     SIX(s->q), target, SIX(tcp), SIX(s->velocity), SIX(s->effort), SIXU(s->drive),
	     (unsigned)active_tool_rev, active_tool.type, s->phase, s->run_seq, s->aux,
	     YES(s->aux_latched), YES(s->inhibited),
	     s->aux < 0 ? "input_error" : s->aux ? "open" :
	     s->aux_latched ? "ack_required" :
#if defined(M6_AUX_INPUT) && !M6_AUX_INPUT
	     "disabled"
#else
	     "closed"
#endif
	     , s->watchdog,
	     SIXU(s->timeout), s->stop_state, s->quiet_ms, SIX(s->pm));
}

static const char *read_axis(char *data, const struct control_sample *s, unsigned i)
{
	if (i >= 6) {
		return "arguments";
	}
	DATA("{\"at_ms\":%llu,\"axis\":%u,\"id\":%u,\"sign\":%d,\"master\":%u,"
	     "\"mode_id\":%u,\"timeout_ticks\":%u,\"ratio\":%.3f,"
	     "\"pvt_max\":[%.3f,%.3f,%.3f],\"pm_rad\":%.7f,\"xout_rad\":%.7f,"
	     "\"q_deg\":%.5f,\"velocity_rad_s\":%.6f,\"effort_nm\":%.6f,"
	     "\"current_a\":null,\"drive_state\":%u,\"mos_c\":%u,\"motor_c\":%u}",
	     (unsigned long long)s->at, i + 1, s->id[i], s->sign[i], s->master[i], s->mode[i],
	     s->timeout[i], (double)s->ratio[i], (double)s->pvt[i][0], (double)s->pvt[i][1],
	     (double)s->pvt[i][2], (double)s->pm[i], (double)(s->sign[i] * s->q[i] * RAD_PER_DEG),
	     (double)s->q[i], (double)s->velocity[i], (double)s->effort[i], s->drive[i], s->mos[i],
	     s->motor[i]);
}

#ifdef M6_DESK_FIXED_TARGET
#define FIXED_TARGET "true"
#define DONE_PM_DEG M6_DESK_DONE_PM_DEG
#else
#define FIXED_TARGET "false"
#define DONE_PM_DEG 0.f
#endif

static const char *process(struct request *r, uint64_t now, char *data)
{
	const char *op = r->op;
	unsigned args = r->args;
	bool joint = SAME(r->kind, "MOVEJ");
	bool reach = SAME(op, "REACHABILITY");
	bool solve = SAME(op, "SOLVE_TOOL");
	if (SAME(op, "PLAN")) {
		if (active) {
			return "busy";
		}
		plan.valid = client.ready = false;
		if (!joint && !SAME(r->kind, "MOVEP")) {
			return "unsupported";
		}
		unsigned need = ARG(ARG_TOOL_REV) | ARG(ARG_ZONE_REV) | ARG(ARG_KIND) |
				(joint ? ARG(ARG_Q) : ARG(ARG_XYZ) | ARG(ARG_RPY));
		if ((args & ~ARG(ARG_DURATION)) != need) {
			return "arguments";
		}
	} else if (solve) {
		unsigned need = ARG(ARG_TOOL) | ARG(ARG_ZONE_REV) | ARG(ARG_XYZ) | ARG(ARG_RPY);
		if (args != need) return "arguments";
	} else if (reach) {
		unsigned need = ARG(ARG_TOOL_REV) | ARG(ARG_ZONE_REV) | ARG(ARG_XYZ) | ARG(ARG_RPY);
		unsigned optional = ARG(ARG_MM) | ARG(ARG_DEG) | ARG(ARG_CANDIDATES) | ARG(ARG_POLICY);
		if ((args & ~optional) != need) {
			return "arguments";
		}
	} else if (SAME(op, "TASK")) {
		if (args != ARG(ARG_TASK) && args != ARG(ARG_EXECUTE)) {
			return "arguments";
		}
	} else if (SAME(op, "SET_TOOL")) {
		if (args != (ARG(ARG_TOOL) | ARG(ARG_EXPECTED_REV))) {
			return "arguments";
		}
	} else if (SAME(op, "GET_JOINT_CONFIG")) {
		if (args) return "arguments";
	} else if (SAME(op, "SET_HOME")) {
		if (args != ARG(ARG_Q)) return "arguments";
	} else if (SAME(op, "SET_JOINT_LIMIT")) {
		if (args != (ARG(ARG_AXIS) | ARG(ARG_MIN_DEG) | ARG(ARG_MAX_DEG))) return "arguments";
	} else if (SAME(op, "CLEAR_JOINT_LIMIT")) {
		if (args != ARG(ARG_AXIS)) return "arguments";
	} else if (args != (SAME(op, "AXIS")      ? ARG(ARG_AXIS)
			    : SAME(op, "FK")      ? ARG(ARG_Q) | ARG(ARG_TOOL_REV)
			    : SAME(op, "IK")      ? ARG(ARG_XYZ) | ARG(ARG_RPY) | ARG(ARG_TOOL_REV)
			    : SAME(op, "EXECUTE") ? ARG(ARG_PLAN)
						  : 0U)) {
		return "arguments";
	}

	if (SAME(op, "HELLO")) {
		build_geometry(&installed, &active_tool);
		DATA("{\"device\":\"MicroPivot-M6\",\"source\":\"hardware\","
		     "\"profile\":\"desk-posvel\",\"actuation\":true,\"axes\":6,"
		     "\"fixed_target\":" FIXED_TARGET ",\"j4_arrive_deg\":%.2f,"
		     "\"ops\":[\"HELLO\",\"STATE\",\"AXIS\",\"GET_TOOL\",\"SET_TOOL\","
		     "\"GET_ZONE\",\"FK\",\"IK\",\"SOLVE_TOOL\",\"REACHABILITY\",\"PLAN\",\"ENABLE\",\"HEARTBEAT\","
		     "\"EXECUTE\",\"TASK\",\"STOP\",\"ESTOP\",\"DISABLE\","
				"\"CLEAR_FAULT\",\"GET_JOINT_CONFIG\",\"SET_HOME\","
				"\"SET_JOINT_LIMIT\",\"CLEAR_JOINT_LIMIT\"],"
		     "\"kinds\":[\"MOVEJ\",\"MOVEP\"],\"max_payload\":1024,"
		     "\"desk_rev\":25,\"done_pm_deg\":%.2f,\"tool_contract\":\"descriptor-v1\",\"tool_rev\":%u,"
		     "\"zone_rev\":1,\"station\":\"" TRIP_REVISION "\","
		     "\"heartbeat_ms\":250,\"lease_ms\":%u,\"request_timeout_ms\":3000}",
		     (double)M6_DESK_J4_DEG, (double)DONE_PM_DEG, (unsigned)active_tool_rev, M6_LEASE_MS);
	}
	if (SAME(op, "GET_TOOL")) {
		char tool[280];
		int n = format_tool(tool, sizeof(tool), &active_tool);
		if (n <= 0 || (size_t)n >= sizeof(tool)) {
			return "too_large";
		}
		DATA("{\"tool_rev\":%u,\"tool\":%s}", (unsigned)active_tool_rev, tool);
	}
	if (SAME(op, "GET_ZONE")) {
		const m6_box *b = &trip_cell.bounds, *k = &trip_cell.keepouts[0];
		if (trip_cell.count != 1) {
			return "configuration";
		}
#define BOX "{\"min\":[%.4g,%.4g,%.4g],\"max\":[%.4g,%.4g,%.4g]"
#define COORDS(b)                                                                                  \
	(double)b->min[0], (double)b->min[1], (double)b->min[2], (double)b->max[0],                \
		(double)b->max[1], (double)b->max[2]
		DATA("{\"zone_rev\":1,\"spec\":{\"bounds\":" BOX "},\"keepouts\":[" BOX
		     ",\"name\":\"禁入区 1\"}],\"margin_mm\":%.4g,\"tool_radius_mm\":%.4g}}",
		     COORDS(b), COORDS(k), (double)trip_cell.margin_mm,
		     (double)trip_cell.tool_radius_mm);
	}
	if (SAME(op, "GET_JOINT_CONFIG")) {
		return read_joint_config(data);
	}
	if (SAME(op, "SET_HOME") || SAME(op, "SET_JOINT_LIMIT") ||
	    SAME(op, "CLEAR_JOINT_LIMIT")) {
		struct control_sample cfg_sample = {0};
		if (active || !control_read(&cfg_sample)) return "busy";
		if (cfg_sample.enabled) return "busy";
		for (unsigned i = 0; i < 6; ++i) {
			if (fabsf(cfg_sample.velocity[i]) > .05f) return "busy";
		}
		if (SAME(op, "SET_HOME")) {
			for (unsigned i = 0; i < 6; ++i) {
				float lo, hi, low, high;
				if (!joint_bounds_deg(i, &lo, &hi, &low, &high)) return "configuration";
				float saved = roundf(r->q[i] * 1000.f) / 1000.f;
				if (!(saved >= low && saved <= high)) {
					snprintf(data, CAP, "{\"axis\":%u,\"min_deg\":%.5f,\"max_deg\":%.5f}",
						 i + 1, (double)low, (double)high);
					return "joint_limit";
				}
			}
			if (!m6_joint_config_set_home(r->q)) return "configuration";
		} else if (SAME(op, "SET_JOINT_LIMIT")) {
			if (!m6_joint_config_set_limit(r->axis - 1U, r->min_deg, r->max_deg)) return "configuration";
		} else if (!m6_joint_config_clear_limit(r->axis - 1U)) {
			return "configuration";
		}
		plan.valid = client.ready = false;
		return read_joint_config(data);
	}
	if (SAME(op, "TASK")) {
		for (unsigned i = 0; i < HISTORY; ++i) {
			struct task *t = &tasks[i];
			if (!t->execute || !(args == ARG(ARG_TASK) ? SAME(r->task_id, t->id)
							     : t->execute == r->execute_id)) {
				continue;
			}
			static const char *const states[] = {"ACCEPTED", "RUNNING", "DONE",
							     "FAILED", "CANCELLED"};
			if (t->result == JOB_FAILED && t->failure.limit_axis) {
				DATA("{\"task_id\":\"%s\",\"execute_id\":%u,\"status\":\"FAILED\","
				     "\"at_ms\":%llu,\"error\":\"worker\",\"detail\":{"
				     "\"reason\":\"joint_limit\",\"axis\":%u,\"measured_deg\":%.6f}}",
				     t->id, t->execute, (unsigned long long)t->at,
				     t->failure.limit_axis, (double)t->failure.measured_deg);
			}
			DATA("{\"task_id\":\"%s\",\"execute_id\":%u,\"status\":\"%s\","
			     "\"at_ms\":%llu,\"error\":%s}",
			     t->id, t->execute, states[t->result], (unsigned long long)t->at,
			     t->result == JOB_FAILED ? "\"worker\"" : "null");
		}
		return "unknown_task";
	}
	if (SAME(op, "HEARTBEAT")) {
		if (!client.ready) {
			return "locked";
		}
		client.lease = now + M6_LEASE_MS;
		control_renew();
		DATA("{\"at_ms\":%llu,\"lease_ms\":%u}", (unsigned long long)now, M6_LEASE_MS);
	}
	if (SAME(op, "STOP") || SAME(op, "ESTOP") || SAME(op, "DISABLE") ||
	    SAME(op, "CLEAR_FAULT")) {
		if (active && (SAME(op, "CLEAR_FAULT") || SAME(op, "DISABLE"))) {
			return "busy";
		}
		client.ready = plan.valid = false;
		if (SAME(op, "CLEAR_FAULT")) {
			if (!control_clear()) {
				return "fault";
			}
			DATA("{\"mode\":\"LOCKED\",\"enabled\":false,\"locked\":true}");
		}
		if (SAME(op, "DISABLE")) {
			if (!control_disable()) {
				return "busy";
			}
			DATA("{\"mode\":\"STOPPING\",\"enabled\":true,\"locked\":true}");
		}
		control_stop(SAME(op, "ESTOP"));
		DATA("{\"mode\":\"STOPPING\",\"locked\":true}");
	}
	if (solve || SAME(op, "SET_TOOL")) {
		if (r->desc != DESC_ALL) {
			return "arguments";
		}
		if (!m6_tool_profile_valid(&r->tool) ||
		    (SAME(r->tool.type, "bare") && (r->tool.tcp[3] || r->tool.tcp[4] ||
						      r->tool.tcp[5]))) {
			return "tool_invalid";
		}
	}
	if (SAME(op, "SET_TOOL")) {
		if (active) {
			return "busy";
		}
		if (r->expected_rev != active_tool_rev || active_tool_rev == UINT32_MAX) {
			snprintf(data, CAP, "{\"tool_rev\":%u}", (unsigned)active_tool_rev);
			return "stale_config";
		}
		struct control_sample s = {0};
		if (!control_read(&s)) {
			return "feedback";
		}
		if (s.enabled) {
			return "busy";
		}
		for (unsigned i = 0; i < 6; ++i) {
			if (s.drive[i] || fabsf(s.velocity[i]) > .05f) {
				return "busy";
			}
		}
		uint32_t next = active_tool_rev + 1U;
		if (!m6_desk_set_tool(&r->tool, next)) {
			return "busy";
		}
		active_tool = r->tool;
		active_tool_rev = next;
		build_geometry(&installed, &active_tool);
		plan.valid = client.ready = false;
		char tool[280];
		int n = format_tool(tool, sizeof(tool), &active_tool);
		if (n <= 0 || (size_t)n >= sizeof(tool)) {
			return "too_large";
		}
		DATA("{\"tool_rev\":%u,\"tool\":%s}", (unsigned)active_tool_rev, tool);
	}
	if ((args & ARG(ARG_TOOL_REV)) && r->tool_rev != active_tool_rev) {
		snprintf(data, CAP, "{\"tool_rev\":%u,\"zone_rev\":1}",
			 (unsigned)active_tool_rev);
		return "stale_config";
	}
	if ((args & ARG(ARG_ZONE_REV)) && r->zone_rev != 1U) {
		snprintf(data, CAP, "{\"tool_rev\":%u,\"zone_rev\":1}",
			 (unsigned)active_tool_rev);
		return "stale_config";
	}
	float rad[6], tcp[6];
	if (SAME(op, "FK")) {
		if (!motion_joints(&installed.model, r->q, rad)) {
			return "joint_limit";
		}
		motion_fk(&installed.model, rad, tcp);
		DATA("{\"tool_rev\":%u,\"tcp\":" VEC "}", (unsigned)active_tool_rev, SIX(tcp));
	}
	struct control_sample s = {0};
	if (!solve && !reach && !SAME(op, "STATE") && !SAME(op, "AXIS") && !SAME(op, "PLAN") && !SAME(op, "IK") &&
	    !SAME(op, "ENABLE") && !SAME(op, "EXECUTE")) {
		return "unsupported";
	}
	if (!control_read(&s)) {
		if (SAME(op, "STATE") && s.scan_error) {
			snprintf(data, CAP, "{\"reason\":\"%s\",\"axis\":%u}",
				 s.scan_error, s.scan_axis);
		}
		return "feedback";
	}
	if (SAME(op, "STATE")) {
		return read_state(data, &s);
	}
	if (SAME(op, "AXIS")) {
		return read_axis(data, &s, r->axis - 1U);
	}
	if (SAME(op, "IK")) {
		float qs[8][6];
		if (!motion_joints(&installed.model, s.q, rad)) {
			return "joint_limit";
		}
		unsigned count = motion_solutions(&installed.model, r->pose, rad, qs);
		if (!count) {
			return "ik_failed";
		}
		for (unsigned i = 0; i < count; ++i) {
			for (int j = 0; j < 6; ++j) {
				qs[i][j] /= RAD_PER_DEG;
			}
		}
		char rows[704];
		size_t used = 0;
		for (unsigned i = 0; i < count; ++i) {
			int n = snprintf(rows + used, sizeof(rows) - used, "%s" VEC,
					 i ? "," : "", SIX(qs[i]));
			if (n < 0 || (size_t)n >= sizeof(rows) - used) {
				return "too_large";
			}
			used += n;
		}
		DATA("{\"tool_rev\":%u,\"start_deg\":" VEC ",\"solutions_deg\":[%s]}",
		     (unsigned)active_tool_rev, SIX(s.q), rows);
	}
	if (active || (s.enabled && !s.holding)) {
		return "busy";
	}
	if (s.fault || s.aux || s.aux_latched || s.inhibited || s.watchdog != 63) {
		if (s.aux || s.aux_latched) {
			snprintf(data, CAP, "{\"reason\":\"aux_stop\",\"aux_state\":\"%s\"}",
				 s.aux < 0 ? "input_error" : s.aux ? "open" : "ack_required");
		}
		return "fault";
	}
	for (int i = 0; i < 6; ++i) {
		if (s.drive[i] != (unsigned)s.enabled ||
		    (!s.enabled && fabsf(s.velocity[i]) > .05f)) {
			return "feedback";
		}
	}
	if (solve) {
		/* Serialized USB dispatcher. Use independent scratch geometry, never
		 * install a hypothetical tool or overwrite a pending plan. */
		static struct geometry preview;
		if (client.ready) return "busy";
		build_geometry(&preview, &r->tool);
		unsigned axis;
		const char *err = select_solution(&preview, &s, r->pose, r->q, &axis);
		if (err) {
			if (axis) snprintf(data, CAP, "{\"axis\":%u}", axis);
			return err;
		}
		motion_fk(&preview.model, path.q[1], tcp);
		DATA("{\"preview_only\":true,\"tool_id\":%u,\"zone_rev\":1,"
		     "\"start_deg\":" VEC ",\"end_deg\":" VEC ",\"end_tcp\":" VEC ",\"min_s\":%.3f}",
		     r->tool.id, SIX(s.q), SIX(r->q), SIX(tcp), minimum_ms(s.q, r->q) / 1000.);
	}
	if (reach) {
		/* Never starve a running task or an armed lease with a search. */
		if (client.ready) {
			return "busy";
		}
		return reachability(&s, r, data);
	}
	if (SAME(op, "PLAN")) {
		unsigned axis;
		const char *err = joint ? validate_path(&installed, &s, r->q, true, &axis)
					: select_solution(&installed, &s, r->pose, r->q, &axis);
		if (err) {
			if (axis) {
				snprintf(data, CAP, "{\"axis\":%u}", axis);
			}
			return err;
		}
		unsigned min_ms = minimum_ms(s.q, r->q);
		unsigned ms =
			r->duration ? (unsigned)ceilf(r->duration * 50 - .0001f) * 20 : min_ms;
		if (ms < min_ms || ms > 120000) {
			snprintf(data, CAP, "{\"min_s\":%.3f}", min_ms / 1000.);
			return "duration";
		}
		plan.valid = true;
		plan.joint = joint;
		plan.next = s.holding;
		plan.run_seq = s.run_seq;
		plan.ms = ms;
		plan.tool_rev = active_tool_rev;
		plan.zone_rev = 1U;
		plan.expires = now + 30000;
		snprintf(plan.id, sizeof(plan.id), "p%08x", ++client.serial);
		memcpy(plan.start, s.q, sizeof(s.q));
		memcpy(plan.goal, r->q, sizeof(r->q));
		motion_fk(&installed.model, path.q[1], tcp);
		DATA("{\"plan_id\":\"%s\",\"expires_ms\":%llu,\"start_deg\":" VEC
		     ",\"end_deg\":" VEC ",\"end_tcp\":" VEC ",\"duration_s\":%.3f,"
		     "\"segments\":1,\"tool_rev\":%u,\"zone_rev\":1,\"preview_only\":%s}",
		     plan.id, (unsigned long long)plan.expires, SIX(s.q), SIX(r->q), SIX(tcp),
		     ms / 1000., (unsigned)plan.tool_rev, YES(!SAME(active_tool.type, "bare")));
	}
	if (!plan.valid || plan.expires <= now || plan.tool_rev != active_tool_rev ||
	    plan.zone_rev != 1U || plan.next != s.holding ||
	    plan.run_seq != s.run_seq) {
		return "plan_expired";
	}
	if (SAME(op, "ENABLE")) {
		/* Match the desktop executor. A mounted tool may be previewed but
		 * is not approved for passive-retention alignment. */
		if (!SAME(active_tool.type, "bare")) {
			return "tool_unsupported";
		}
		client.ready = true;
		client.lease = now + M6_LEASE_MS;
		DATA("{\"mode\":\"READY\",\"enabled\":%s,\"locked\":false}", YES(s.enabled));
	}
	if (!client.ready) {
		return "locked";
	}
	if (!SAME(plan.id, r->plan_id)) {
		return "plan_expired";
	}
	plan.valid = false;
	for (int i = 0; i < 6; ++i) {
		if (fabsf(s.q[i] - plan.start[i]) > .1f) {
			return "start_changed";
		}
	}
	unsigned axis;
	const char *err = validate_path(&installed, &s, plan.goal, plan.joint, &axis);
	if (err) {
		return err;
	}
	if (!control_submit(plan.goal, plan.ms, plan.next)) {
		return "busy";
	}
	active = &tasks[latest++ % HISTORY];
	*active = (struct task){.at = now, .execute = r->id, .result = JOB_QUEUED};
	strcpy(active->id, plan.id);
	DATA("{\"task_id\":\"%s\",\"status\":\"ACCEPTED\"}", active->id);
}

void control_disconnect(void)
{
	client.idle = 0;
	client.ready = plan.valid = false;
}

#ifdef M6_CONTROL_TEST
void control_reset_tool(void)
{
	m6_tool_profile bare = M6_TOOL_PROFILE_DEFAULT;
	active_tool = bare;
	active_tool_rev = 1U;
	plan.valid = false;
	build_geometry(&installed, &active_tool);
}
#endif

size_t control_dispatch(uint32_t peer, uint64_t now, const char *json, char out[M6_PAYLOAD])
{
	struct request r = {0};
	const char *p = json;
	if (!peer || !json || strlen(json) > M6_PAYLOAD) {
		return 0;
	}
	bool parsed = request_object(&p, &r);
	bool trailing_newline = strpbrk(p, "\r\n") != NULL;
	space(&p);
	if (!r.id || !r.op[0]) {
		return 0;
	}
	bool hello = SAME(r.op, "HELLO");
	const char *err = NULL;
	struct record *save = NULL;
	update_task(now);
	if ((client.ready && now >= client.lease) || now >= client.idle) {
		client.ready = plan.valid = false;
	}
	if (!parsed || *p || trailing_newline || (r.top & ENVELOPE) != ENVELOPE ||
	    (hello ? r.top != ENVELOPE : !(r.top & TOP(TOP_SESSION)))) {
		err = "arguments";
	} else if (r.v != 1) {
		err = "version";
	} else if (hello) {
		if (active || (client.peer != peer && now < client.idle)) {
			err = "busy";
		} else {
			client.peer = peer;
			client.high = 0;
			client.ready = plan.valid = false;
			/* Request IDs are positive. Invalidate without clearing every payload. */
			for (unsigned i = 0; i < HISTORY; ++i) {
				cache[i].id = 0;
			}
			slot = 0;
			memset(tasks, 0, sizeof(tasks));
			snprintf(client.token, sizeof(client.token), "%08x-%08x", (unsigned)now,
				 ++client.generation);
		}
	} else if (peer != client.peer || now >= client.idle ||
		   !SAME(client.token, r.session)) {
		err = "session";
	} else if (r.id <= client.high) {
		err = "id_expired";
		for (unsigned i = 0; i < HISTORY; ++i) {
			if (cache[i].id != r.id) {
				continue;
			}
			if (!SAME(cache[i].raw, json)) {
				err = "id_conflict";
				break;
			}
			strcpy(out, cache[i].reply);
			return strlen(out);
		}
	}
	char data[CAP] = {0};
	if (!err) {
		client.idle = now + 30000;
		client.high = r.id;
		save = &cache[slot++ % HISTORY];
		err = process(&r, now, data);
	}
	bool identified = !err || (!hello && client.peer == peer && now < client.idle &&
				   SAME(client.token, r.session));
	int n = snprintf(out, M6_PAYLOAD,
			 "{\"v\":1,\"id\":%u,\"op\":\"%s\",\"session\":%s%s%s,"
			 "\"ok\":%s,%s%s%s%s%s}",
			 r.id, r.op, identified ? "\"" : "",
			 identified ? client.token : "null", identified ? "\"" : "", YES(!err),
			 err ? "\"error\":\"" : "\"data\":", err ? err : data, err ? "\"" : "",
			 err && *data ? ",\"detail\":" : "", err && *data ? data : "");
	if (n <= 0 || n >= M6_PAYLOAD) {
		return 0;
	}
	if (save) {
		save->id = r.id;
		strcpy(save->raw, json);
		strcpy(save->reply, out);
	}
	return (size_t)n;
}
