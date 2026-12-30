#ifndef M6_PLAN_H
#define M6_PLAN_H

#include "motion.h"
#include <stddef.h>

/* Non-mutating planning queries shared by the serial shell and native host.
 * Seed is a fresh measured joint vector in rad. Output is in mm and degrees. */
int m6_plan(const kin_model_t *model, const float seed[6], const char *source,
            size_t argc, const char *const argv[], char *out, size_t cap);
#endif
