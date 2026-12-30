/* SPDX-License-Identifier: Apache-2.0 */
#ifndef M6_JOINT_APP_H
#define M6_JOINT_APP_H

#include "joint_worker.h"

/* Only an installation-specific local input driver may provide a job.
 * It waits for a new selection after boot, verifies the exact move and
 * supplies the calibrated model, independent callbacks and expiry. All
 * callback contexts must remain valid through final stop observation.
 * No persisted jobs, USB dispatch, provisional gains or simulated inputs. */
bool m6_local_joint_job(m6_joint_job *out);

/* Read-only USB status is named separately from this hook.  It never grants
 * power or constructs a job.  A real installation must replace the weak hook
 * above with a local operator/input binding and calibrated site callbacks. */

#endif
