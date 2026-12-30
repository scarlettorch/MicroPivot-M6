/* Offline IO fixture. Link the same protocol, FK, IK and path code as H723. */
#include "control_v1.h"
#include "tool.h"
#include "arm_kinematics.h"
#include <string.h>

/* Keep the real joint configuration implementation and replace only ZMS. */
#include <sys/types.h>
#include <stdint.h>
#include <errno.h>
#include "motion.h"
#define BIT(n) (1u << (n))
#define BIT_MASK(n) (BIT(n) - 1u)
#define PARTITION_DEVICE(p) ((void *)1)
#define PARTITION_SIZE(p) 8192
#define PARTITION_OFFSET(p) 0
#define device_is_ready(dev) ((dev) != NULL)
#define flash_get_page_info_by_offs(dev, off, info) ((info)->size=4096, 0)
struct flash_pages_info { size_t size; };
struct zms_fs { void *flash_device; size_t offset, sector_size, sector_count; };
#define zms_mount(fs) 0
static unsigned char storage[128];
static size_t stored_size;
static bool fail_save;
void fixture_fail_save(int fail) { fail_save = fail; }
static ssize_t zms_write(struct zms_fs *fs, unsigned id, const void *data, size_t n)
{
	if (!fs || !id || n > sizeof(storage) || fail_save) return -EIO;
	if (n == stored_size && !memcmp(data, storage, n)) return 0;
	memcpy(storage, data, n);
	stored_size = n;
	return (ssize_t)n;
}
static ssize_t zms_read(struct zms_fs *fs, unsigned id, void *data, size_t n)
{
	if (!fs || !id || !stored_size || stored_size > n) return -ENOENT;
	memcpy(data, storage, stored_size);
	return (ssize_t)stored_size;
}
#include "joint_config.c"

void fixture_reboot(void)
{
	kin_model_t model;
	motion_model(&model, 0);
	initialized = mounted = false;
	record = (struct flash_record){.magic = CONFIG_MAGIC, .version = CONFIG_VERSION,
	                               .count = M6_JOINT_COUNT};
	m6_joint_config_init(&model);
}
static float q[6] = {-91.89492f, 58.74285f, 74.65324f, -2.27389f, 69.46178f, -83.08146f};
static float goal[6];
static unsigned stamp, submissions;
static enum control_result result = JOB_FAILED;
static bool powered;
static unsigned failed_poll;
void fixture_scan_failure(unsigned axis) { failed_poll = axis; }
static m6_tool_profile configured_tool = M6_TOOL_PROFILE_DEFAULT;
static uint32_t configured_tool_rev = 1U;
#ifdef M6_CONTROL_TEST
void control_reset_tool(void);
#endif
unsigned count_submissions(void)
{
	return submissions;
}
/* Inject a pre-existing HOLD without starting a new alignment at that pose. */
void fixture_hold(void)
{
	memcpy(goal, q, sizeof(q));
	powered = true;
}
void offset_start(void)
{
	q[0] += .2f;
}
void set_pose(const float pose[6])
{
	memcpy(q, pose, sizeof(q));
}
void reset_io(void)
{
	stored_size = 0;
	fail_save = false;
	fixture_reboot();
	set_pose((float[6]){-91.89492f, 58.74285f, 74.65324f, -2.27389f, 69.46178f, -83.08146f});
	result = JOB_FAILED;
	powered = false;
	failed_poll = 0;
	submissions = 0;
	configured_tool = (m6_tool_profile)M6_TOOL_PROFILE_DEFAULT;
	configured_tool_rev = 1U;
#ifdef M6_CONTROL_TEST
	control_reset_tool();
#endif
}
bool control_read(struct control_sample *s)
{
	if (failed_poll) {
		s->scan_error = "can_bus_off";
		s->scan_axis = failed_poll;
		return false;
	}
	s->watchdog = 63;
	s->at = stamp += 250;
	s->phase = powered ? 5 : -1;
	s->enabled = powered;
	s->holding = powered;
	s->quiet_ms = 4000;
	s->stop_state = powered ? "active" : "observed_still";
	for (int i = 0; i < 6; i++) {
		s->q[i] = q[i];
		s->target[i] = goal[i];
		s->id[i] = i + 1;
		s->sign[i] = i == 4 ? -1 : 1;
		s->mode[i] = 2;
		s->timeout[i] = 2000;
		s->pm[i] = q[i] * .01745329f * s->sign[i];
		s->drive[i] = powered;
		s->mos[i] = 30;
		s->motor[i] = 33;
		s->ratio[i] = i < 3 ? 40 : 10;
	}
	return true;
}
bool control_submit(const float g[6], uint32_t ms, bool next)
{
	if (next != powered || ms % 20 || ms < 1000) {
		return false;
	}
	memcpy(goal, g, sizeof(goal));
	++submissions;
	result = JOB_QUEUED;
	return true;
}

bool m6_desk_set_tool(const m6_tool_profile *tool, uint32_t revision)
{
	if (!m6_tool_profile_valid(tool) || !revision) {
		return false;
	}
	configured_tool = *tool;
	configured_tool_rev = revision;
	return true;
}

void m6_desk_get_tuning(float out[4])
{
	/* Match firmware/src/desk_site.c POS_VEL defaults. */
	out[0] = 1.0f;
	out[1] = 1.0f;
	out[2] = 0.55f;
	out[3] = 0.15f;
}

uint32_t fixture_tool_revision(void)
{
	return configured_tool_rev;
}

float fixture_tool_radius_mm(void)
{
	return configured_tool.radius_mm;
}
static struct control_failure failure;
void fixture_limit_failure(unsigned axis, float deg)
{
	failure = (struct control_failure){axis, deg};
	result = JOB_FAILED;
}
enum control_result control_job(struct control_failure *out)
{
	if (result == JOB_FAILED) *out = failure;
	return result;
}
void progress(void)
{
	if (result == JOB_QUEUED) {
		result = JOB_RUNNING;
	} else if (result == JOB_RUNNING) {
		result = JOB_DONE;
		powered = true;
		memcpy(q, goal, sizeof(q));
	}
}
void control_renew(void)
{
}
void control_stop(bool lock)
{
	(void)lock;
	powered = false;
	result = JOB_CANCELLED;
}
bool control_disable(void)
{
	powered = false;
	return true;
}
bool control_clear(void)
{
	return !powered;
}
