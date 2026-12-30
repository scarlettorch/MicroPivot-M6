/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <stdbool.h>

#include "arm_kinematics.h"

#define M6_JOINT_COUNT 6U

/* The record lives in joint_storage_partition, which is separate from the
 * application image and therefore survives an ordinary firmware update. */
bool m6_joint_config_init(const kin_model_t *model);
bool m6_joint_config_ready(void);
bool m6_joint_config_get(unsigned axis, float *home_deg, bool *home_valid,
                         float *minimum_deg, float *maximum_deg,
                         bool *limit_valid);
bool m6_joint_config_set_home(const float home_deg[M6_JOINT_COUNT]);
bool m6_joint_config_clear_home(void);
bool m6_joint_config_set_limit(unsigned axis, float minimum_deg, float maximum_deg);
bool m6_joint_config_clear_limit(unsigned axis);
bool m6_joint_config_limit(unsigned axis, float *minimum_rad, float *maximum_rad);
