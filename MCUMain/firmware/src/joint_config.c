/* SPDX-License-Identifier: Apache-2.0 */
#include "joint_config.h"

#include <math.h>
#include <string.h>
#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/kvss/zms.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/util.h>

#define STORAGE_PARTITION joint_storage_partition
#define STORAGE_DEVICE    PARTITION_DEVICE(STORAGE_PARTITION)
#define STORAGE_OFFSET    PARTITION_OFFSET(STORAGE_PARTITION)
#define STORAGE_SIZE      PARTITION_SIZE(STORAGE_PARTITION)
#define CONFIG_ID         2U
#define CONFIG_MAGIC      UINT32_C(0x3247464D) /* MFG2 */
#define CONFIG_VERSION    UINT16_C(1)
#define DEG_TO_MDEG       1000.0f
#define RAD_PER_DEG       0.017453292519943295f

struct flash_record {
	uint32_t magic;
	uint16_t version;
	uint16_t count;
	uint32_t home_valid_mask;
	uint32_t limit_valid_mask;
	int32_t home_millidegrees[M6_JOINT_COUNT];
	int32_t minimum_millidegrees[M6_JOINT_COUNT];
	int32_t maximum_millidegrees[M6_JOINT_COUNT];
};

static struct zms_fs fs;
static struct flash_record record = {
	.magic = CONFIG_MAGIC,
	.version = CONFIG_VERSION,
	.count = M6_JOINT_COUNT,
};
static kin_model_t defaults;
static bool mounted;
static bool initialized;

static bool valid_axis(unsigned axis)
{
	return axis < M6_JOINT_COUNT;
}

static int32_t to_mdeg(float value)
{
	return (int32_t)lroundf(value * DEG_TO_MDEG);
}

static bool finite_angle(float value)
{
	return isfinite(value) && value >= -360.0f && value <= 360.0f;
}

/* Keep GET_JOINT_CONFIG and control limits on the last committed record.
 * ZMS returns zero for an identical record, which is also a successful save. */
static bool persist(const struct flash_record *next)
{
	if (!mounted) {
		return false;
	}
	ssize_t n = zms_write(&fs, CONFIG_ID, next, sizeof(*next));
	if (n != 0 && n != (ssize_t)sizeof(*next)) {
		return false;
	}
	record = *next;
	return true;
}

bool m6_joint_config_init(const kin_model_t *model)
{
	struct flash_pages_info info;
	struct flash_record stored;
	ssize_t n;
	int ret;
	if (!model || initialized) {
		return initialized;
	}
	defaults = *model;
	fs.flash_device = STORAGE_DEVICE;
	if (!device_is_ready(fs.flash_device)) {
		return false;
	}
	fs.offset = STORAGE_OFFSET;
	ret = flash_get_page_info_by_offs(fs.flash_device, fs.offset, &info);
	if (ret || !info.size || STORAGE_SIZE % info.size) {
		return false;
	}
	fs.sector_size = info.size;
	fs.sector_count = STORAGE_SIZE / info.size;
	ret = zms_mount(&fs);
	if (ret) {
		return false;
	}
	mounted = true;
	n = zms_read(&fs, CONFIG_ID, &stored, sizeof(stored));
	if (n == -ENOENT) {
		initialized = true;
		return true;
	}
	if (n != sizeof(stored) || stored.magic != CONFIG_MAGIC ||
	    stored.version != CONFIG_VERSION || stored.count != M6_JOINT_COUNT ||
	    (stored.home_valid_mask & ~BIT_MASK(M6_JOINT_COUNT)) ||
	    (stored.limit_valid_mask & ~BIT_MASK(M6_JOINT_COUNT))) {
		return false;
	}
	for (unsigned i = 0; i < M6_JOINT_COUNT; ++i) {
		if ((stored.limit_valid_mask & BIT(i)) &&
		    (stored.minimum_millidegrees[i] >= stored.maximum_millidegrees[i] ||
		     stored.minimum_millidegrees[i] < to_mdeg(defaults.joints[i].minimum / RAD_PER_DEG) ||
		     stored.maximum_millidegrees[i] > to_mdeg(defaults.joints[i].maximum / RAD_PER_DEG))) {
			return false;
		}
	}
	record = stored;
	initialized = true;
	return true;
}

bool m6_joint_config_ready(void)
{
	return initialized;
}

bool m6_joint_config_limit(unsigned axis, float *minimum_rad, float *maximum_rad)
{
	if (!initialized || !valid_axis(axis) || !minimum_rad || !maximum_rad) {
		return false;
	}
	if (record.limit_valid_mask & BIT(axis)) {
		*minimum_rad = record.minimum_millidegrees[axis] / DEG_TO_MDEG * RAD_PER_DEG;
		*maximum_rad = record.maximum_millidegrees[axis] / DEG_TO_MDEG * RAD_PER_DEG;
	} else {
		*minimum_rad = defaults.joints[axis].minimum;
		*maximum_rad = defaults.joints[axis].maximum;
	}
	return true;
}

bool m6_joint_config_get(unsigned axis, float *home_deg, bool *home_valid,
	                       float *minimum_deg, float *maximum_deg, bool *limit_valid)
{
	if (!initialized || !valid_axis(axis) || !home_deg || !home_valid ||
	    !minimum_deg || !maximum_deg || !limit_valid) {
		return false;
	}
	*home_valid = (record.home_valid_mask & BIT(axis)) != 0;
	*home_deg = record.home_millidegrees[axis] / DEG_TO_MDEG;
	*limit_valid = (record.limit_valid_mask & BIT(axis)) != 0;
	*minimum_deg = *limit_valid ? record.minimum_millidegrees[axis] / DEG_TO_MDEG
				    : defaults.joints[axis].minimum / RAD_PER_DEG;
	*maximum_deg = *limit_valid ? record.maximum_millidegrees[axis] / DEG_TO_MDEG
				    : defaults.joints[axis].maximum / RAD_PER_DEG;
	return true;
}

bool m6_joint_config_set_home(const float home_deg[M6_JOINT_COUNT])
{
	if (!initialized || !home_deg) return false;
	for (unsigned i = 0; i < M6_JOINT_COUNT; ++i) {
		float lo, hi;
		float saved;
		bool hv, lv;
		if (!finite_angle(home_deg[i]) || !m6_joint_config_get(i, &saved, &hv, &lo, &hi, &lv) ||
		    home_deg[i] < lo || home_deg[i] > hi) return false;
	}
	struct flash_record next = record;
	for (unsigned i = 0; i < M6_JOINT_COUNT; ++i) next.home_millidegrees[i] = to_mdeg(home_deg[i]);
	next.home_valid_mask = BIT_MASK(M6_JOINT_COUNT);
	return persist(&next);
}

bool m6_joint_config_clear_home(void)
{
	if (!initialized) return false;
	struct flash_record next = record;
	next.home_valid_mask = 0;
	return persist(&next);
}

bool m6_joint_config_set_limit(unsigned axis, float minimum_deg, float maximum_deg)
{
	float model_lo, model_hi;
	if (!initialized || !valid_axis(axis) || !finite_angle(minimum_deg) ||
	    !finite_angle(maximum_deg) || minimum_deg >= maximum_deg ||
	    !m6_joint_config_limit(axis, &model_lo, &model_hi) ||
	    minimum_deg < defaults.joints[axis].minimum / RAD_PER_DEG ||
	    maximum_deg > defaults.joints[axis].maximum / RAD_PER_DEG) return false;
	struct flash_record next = record;
	next.minimum_millidegrees[axis] = to_mdeg(minimum_deg);
	next.maximum_millidegrees[axis] = to_mdeg(maximum_deg);
	if (next.minimum_millidegrees[axis] >= next.maximum_millidegrees[axis]) {
		return false;
	}
	next.limit_valid_mask |= BIT(axis);
	if ((next.home_valid_mask & BIT(axis)) &&
	    (next.home_millidegrees[axis] < next.minimum_millidegrees[axis] ||
	     next.home_millidegrees[axis] > next.maximum_millidegrees[axis])) {
		next.home_valid_mask &= ~BIT(axis);
	}
	return persist(&next);
}

bool m6_joint_config_clear_limit(unsigned axis)
{
	if (!initialized || !valid_axis(axis)) return false;
	struct flash_record next = record;
	next.limit_valid_mask &= ~BIT(axis);
	return persist(&next);
}
