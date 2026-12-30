/* Numeric trajectory tests only. No lift_cycle, device feedback or transport. */
#include <limits.h>
#include <math.h>
#include <string.h>

#include <zephyr/ztest.h>

#include "joint_program.h"
#include "lift_audit.h"
#include "lift_control.h"
#include "m6_geometry.h"
#include "roundtrip.h"
#include "tool.h"

struct test_move {
	const char *name;
	float start_deg[6];
	m6_move move;
	float end_tcp[6];
	const double (*target_deg)[6];
};

#include "motion.inc"

/* Synthetic planning inputs match tests/test_lift_control.c. */
static lift_limits test_limits(void)
{
	lift_limits limits = {.stable_cycles = 4, .settle_timeout_cycles = 12};

	for (int j = 0; j < 6; j++) {
		limits.speed_rad_s[j] = 0.2f;
		limits.effort_nm[j] = 2;
		limits.tracking_rad[j] = 0.01f;
		limits.settle_rad[j] = 0.001f;
		limits.still_rad_s[j] = 0.005f;
	}
	return limits;
}

static void compare_samples(const struct test_move *test)
{
	const m6_tool tool = M6_TOOL_DEFAULT;
	const lift_limits limits = test_limits();
	kin_model_t model;
	lift_control ctl = {0};
	float q[6], tcp[6];
	double max_error_deg = 0.0;
	float distance2 = 0, rpy_error = 0;

	m6_tool_model(&model, &tool);
	zassert_true(motion_joints(&model, test->start_deg, q));
	zassert_true(m6_begin_move(&ctl, &model, q, &limits, &test->move, 1),
		     "%s fault %d", test->name, ctl.fault);
	zassert_equal(ctl.steps * M6_LIFT_PERIOD_MS, test->move.duration_ms);
	zassert_equal(ctl.path.duration, test->move.duration_ms / 1000.0f);
	for (unsigned ms = 50; ms <= test->move.duration_ms; ms += 50) {
		motion_sample(&ctl.path, ms / 1000.0f, q);
		for (int j = 0; j < 6; j++) {
			const double expected = test->target_deg[ms / 50 - 1][j];
			const double delta = fabs((double)q[j] * 57.29577951308232 - expected);

			zassert_true(isfinite(delta));
			if (delta > max_error_deg) {
				max_error_deg = delta;
			}
		}
	}
	motion_fk(&model, q, tcp);
	for (int j = 0; j < 3; j++) {
		float d = tcp[j] - test->end_tcp[j];

		zassert_true(isfinite(tcp[j]) && isfinite(tcp[j + 3]));
		distance2 += d * d;
		rpy_error = fmaxf(rpy_error, fabsf(tcp[j + 3] - test->end_tcp[j + 3]));
	}
	printk("%s: %u samples, peak joint error %u microdeg, "
	       "end XYZ %u nm, peak end RPY %u microdeg\n",
	       test->name, test->move.duration_ms / 50, (unsigned)(max_error_deg * 1e6 + 0.5),
	       (unsigned)(sqrtf(distance2) * 1e6f + 0.5f), (unsigned)(rpy_error * 1e6f + 0.5f));
	zassert_true(max_error_deg < 0.001);
	zassert_true(sqrtf(distance2) < 0.001f);
	zassert_true(rpy_error < 0.001f);
}

ZTEST(m6_motion, test_move_targets_every_50ms)
{
	ARRAY_FOR_EACH(moves, i) {
		compare_samples(&moves[i]);
	}
}

ZTEST(m6_motion, test_plus_5mm_line_failed)
{
	const m6_tool tool = M6_TOOL_DEFAULT;
	const lift_limits limits = test_limits();
	kin_model_t model;
	lift_control ctl = {0};
	m6_path path = {0};

	m6_tool_model(&model, &tool);
	zassert_true(motion_joints(&model, moves[0].start_deg, path.q[0]));
	zassert_false(m6_begin_move(&ctl, &model, path.q[0], &limits, &rejected, 1));
	zassert_equal(ctl.fault, LIFT_PLAN);
	/* Confirm the line itself failed, independently of timing and speed limits. */
	zassert_false(motion_line(&model, &path, rejected.goal));
}

ZTEST(m6_motion, test_measured_roundtrip)
{
	/* 17:40:28.970868 alignment. No bus or servo output. */
	const float home[] = {-17.34268f, -58.71653f, 34.4179f, -4.42451f, 73.71513f, -54.3619f};
	const float pm[] = {-0.30009055f, -1.0152075f, 0.59566897f, -0.086260438f,
			    -1.3018248f, -0.96145177f};
	m6_workcell cell = {.bounds = {{-400, -400, 0}, {400, 400, 500}},
			     .keepouts = {{{-25, 114, 0}, {426, 349, 500}},
					  {{-352, -266, 0}, {-113, 224, 500}}},
			     .count = 2, .margin_mm = 5};
	m6_trip_report result;
	float tracking[6];
	for (int i = 0; i < 6; ++i) {
		tracking[i] = 0.12f * RAD_PER_DEG;
	}
	const char *error = m6_trip_audit(M6_SMALL, home, pm, &cell, tracking, &result, NULL, 0);
	zassert_is_null(error, "rehearsal: %s", error);
	zassert_equal(result.samples, 1601);
	zassert_equal(result.lift.samples, 601);
	zassert_false(result.lift_height_ok);
	zassert_true(result.lift.min_mixed_dz_mm < -0.02f);
	zassert_true(fabsf(result.end_deg[0][4] - home[4] - 2.1483f) < 0.002f);
	zassert_true(fabsf(result.end_deg[1][5] - home[5] + 1.3000f) < 0.002f);
	for (int i = 0; i < 6; ++i) {
		zassert_true(fabsf(result.end_deg[2][i] - home[i]) < 0.00001f);
	}
	error = m6_trip_audit(M6_WIDE, home, pm, &cell, tracking, &result, NULL, 0);
	zassert_is_null(error, "wide: %s", error);
	zassert_equal(result.samples, 4801);
	zassert_equal(result.lift.samples, 1201);
	zassert_false(result.lift_height_ok);
	zassert_true(fabsf(result.end_deg[1][5] + 99.48f) < 0.05f);
	for (int i = 0; i < 6; ++i) {
		zassert_true(fabsf(result.end_deg[3][i] - home[i]) < 0.00001f);
	}
	/* 17:47:15.844431, the snapshot used by the 40 mm / 40 degree replay. */
	const float start[] = {-17.36461f, -58.69709f, 34.42731f, -4.42448f, 73.70876f, -54.35563f};
	const float motor[] = {-0.30008769f, -1.0152075f, 0.59566897f, -0.086222172f,
			       -1.3018248f, -0.96148992f};
	error = m6_trip_audit(M6_WIDE, start, motor, &cell, tracking, &result, NULL, 0);
	zassert_is_null(error, "wide preview: %s", error);
	zassert_equal(result.samples, M6_WIDE_TICKS + 1);
	zassert_false(result.lift_height_ok);
	zassert_true(fabsf(result.lift.min_mixed_dz_mm + 0.02148f) < 0.0001f);
	zassert_true(fabsf(result.end_deg[1][5] + 99.48058f) < 0.005f);
	zassert_true(fabsf(result.peak_deg_s[5] - 14.03604f) < 0.01f);
	cell.keepouts[0] = (m6_box){{210, -85, 56}, {230, -65, 70}};
	error = m6_trip_audit(M6_SMALL, home, pm, &cell, tracking, &result, NULL, 0);
	zassert_not_null(error);
	zassert_equal(strcmp(error, "workcell"), 0);
	error = m6_trip_audit(M6_WIDE, start, motor, &cell, tracking, &result, NULL, 0);
	zassert_not_null(error);
	zassert_equal(strcmp(error, "workcell"), 0);
}

static const float joint_start_deg[6] = {-17, -58, 34, -4, 73, -54};
static const float joint_limit_deg[6] = M6_LIMIT_DEG;
static const uint8_t zero_move[sizeof(m6_move)] = {0};

static void check_joint_endpoint(const m6_move *move, const float expected_deg[6])
{
	const lift_limits limits = test_limits();
	kin_model_t model;
	lift_control ctl = {0};
	float q[6], end[6];

	motion_model(&model, 0);
	zassert_true(motion_joints(&model, joint_start_deg, q));
	zassert_true(m6_begin_move(&ctl, &model, q, &limits, move, 1), "fault %d", ctl.fault);
	zassert_equal(ctl.steps * M6_LIFT_PERIOD_MS, move->duration_ms);
	zassert_mem_equal(ctl.target_rad, q, sizeof(q));
	motion_sample(&ctl.path, ctl.path.duration, end);
	for (int i = 0; i < 6; ++i) {
		zassert_true(fabsf(end[i] - expected_deg[i] * RAD_PER_DEG) < 1e-6f, "J%d", i + 1);
	}
}

ZTEST(m6_motion, test_joint_steps_from_nonzero_start)
{
	for (unsigned joint = 1; joint <= 6; ++joint) {
		for (int dir = -1; dir <= 1; dir += 2) {
			m6_move move;
			float expected[6];

			memset(&move, 0xa5, sizeof(move));
			zassert_true(m6_joint_step(&move, joint, dir));
			zassert_equal(move.kind, M6_AXIS_STEP);
			zassert_equal(move.duration_ms, M6_AXIS_STEP_MS);
			zassert_equal(m6_service_axis(&move), joint);
			zassert_equal(move.goal[joint - 1], dir * M6_AXIS_STEP_DEG);
			memcpy(expected, joint_start_deg, sizeof(expected));
			expected[joint - 1] += dir * M6_AXIS_STEP_DEG;
			check_joint_endpoint(&move, expected);
		}
	}
}

ZTEST(m6_motion, test_joint_step_rejects_outward_plan_at_limit)
{
	const lift_limits limits = test_limits();
	kin_model_t model;

	motion_model(&model, 0);
	for (unsigned i = 0; i < 6; ++i) {
		for (int dir = -1; dir <= 1; dir += 2) {
			m6_move move;
			lift_control ctl = {0};
			float q[6];

			zassert_true(motion_joints(&model, joint_start_deg, q));
			q[i] = dir * joint_limit_deg[i] * RAD_PER_DEG;
			zassert_true(m6_joint_step(&move, i + 1, dir));
			zassert_false(m6_begin_move(&ctl, &model, q, &limits, &move, 1));
			zassert_equal(ctl.fault, LIFT_PLAN);
			zassert_equal(ctl.axis, i + 1);
		}
	}
}

ZTEST(m6_motion, test_invalid_joint_steps_clear_output)
{
	static const struct {
		unsigned joint;
		int direction;
	} invalid[] = {{0, 1}, {7, -1}, {UINT_MAX, 1}, {1, 0}, {3, 2}, {6, -2}};
	m6_move move;

	zassert_false(m6_joint_step(NULL, 1, 1));
	ARRAY_FOR_EACH(invalid, i) {
		memset(&move, 0xa5, sizeof(move));
		zassert_false(m6_joint_step(&move, invalid[i].joint, invalid[i].direction));
		zassert_mem_equal(&move, zero_move, sizeof(move));
	}
}

ZTEST(m6_motion, test_absolute_joint_target)
{
	const float goal[6] = {-15, -59, 35, -6, 70, -51};
	m6_move move;

	zassert_true(m6_joint_target(&move, goal, 2005));
	zassert_equal(move.kind, M6_MOVEJ);
	zassert_equal(move.duration_ms, 2005);
	zassert_mem_equal(move.goal, goal, sizeof(goal));
	check_joint_endpoint(&move, goal);
}

static void reject_joint_target(const float goal[6], uint32_t ms)
{
	m6_move move;

	memset(&move, 0xa5, sizeof(move));
	zassert_false(m6_joint_target(&move, goal, ms));
	zassert_mem_equal(&move, zero_move, sizeof(move));
}

ZTEST(m6_motion, test_joint_target_boundaries)
{
	static const uint32_t bad_ms[] = {0, 95, 101, 119999, 120005, UINT32_MAX};
	static const float invalid[] = {NAN, INFINITY, -INFINITY};
	float goal[6] = {0};
	m6_move move;

	zassert_false(m6_joint_target(NULL, goal, 100));
	reject_joint_target(NULL, 100);
	ARRAY_FOR_EACH(bad_ms, i) {
		reject_joint_target(goal, bad_ms[i]);
	}
	for (int i = 0; i < 6; ++i) {
		for (int dir = -1; dir <= 1; dir += 2) {
			goal[i] = dir * joint_limit_deg[i];
			zassert_true(m6_joint_target(&move, goal, 100));
			zassert_equal(move.duration_ms, 100);
			zassert_true(m6_joint_target(&move, goal, 120000));
			zassert_equal(move.duration_ms, 120000);
			zassert_mem_equal(move.goal, goal, sizeof(goal));
			goal[i] += dir * 0.001f;
			reject_joint_target(goal, 2000);
		}
		ARRAY_FOR_EACH(invalid, j) {
			goal[i] = invalid[j];
			reject_joint_target(goal, 2000);
		}
		goal[i] = 0;
	}
}

ZTEST_SUITE(m6_motion, NULL, NULL, NULL, NULL, NULL);
