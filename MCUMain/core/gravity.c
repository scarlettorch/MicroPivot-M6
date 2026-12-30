/* SPDX-License-Identifier: Apache-2.0 */
#include "gravity.h"
#include "../model/m6_geometry.h"
#include "motion.h"
#include <math.h>
#include <string.h>

bool m6_gravity_bare(const float q[6], float out[6]) {
  static const float axes[][3] = M6_AXES, offsets[][3] = M6_OFFSETS_MM;
  static const float mass[] = M6_MASS_KG, com[][3] = M6_COM_MM;
  static const float limits[] = M6_LIMIT_DEG;
  if (!q || !out)
    return false;
  kin_transform_t link[6];
  float up[7][3] = {{0, 0, 9.81f}}, tau[6];
  for (int i = 0; i < 6; ++i) {
    if (!(fabsf(q[i]) <= limits[i] * RAD_PER_DEG))
      return false;
    // The M6 zero rotations are identity and all axes are signed basis
    // vectors. Only one RPY component can be nonzero for a given joint.
    float rpy[3];
    int count = 0;
    for (int k = 0; k < 3; ++k) {
      if (axes[i][k] != 0) {
        if (fabsf(axes[i][k]) != 1)
          return false;
        ++count;
      }
      rpy[k] = axes[i][k] * q[i];
    }
    if (count != 1)
      return false;
    kin_transform_from_xyz_rpy(&link[i], offsets[i], rpy);
    // Express the upward acceleration in each moving link's coordinates.
    const float *r = link[i].rotation;
    for (int k = 0; k < 3; ++k)
      up[i + 1][k] =
          r[k] * up[i][0] + r[3 + k] * up[i][1] + r[6 + k] * up[i][2];
  }
  // Fold the subtree's first mass moment (kg mm) back towards the base.
  float moment[3] = {0}, total = 0;
  for (int i = 5; i >= 0; --i) {
    total += mass[i];
    for (int k = 0; k < 3; ++k)
      moment[k] += mass[i] * com[i][k];
    const float *a = axes[i], *g = up[i + 1];
    float x = moment[0], y = moment[1], z = moment[2];
    tau[i] =
        0.001f * (a[0] * (y * g[2] - z * g[1]) + a[1] * (z * g[0] - x * g[2]) +
                  a[2] * (x * g[1] - y * g[0]));
    if (!isfinite(tau[i]))
      return false;
    for (int k = 0; k < 3; ++k) {
      const float *row = &link[i].rotation[k * 3];
      moment[k] = row[0] * x + row[1] * y + row[2] * z + total * offsets[i][k];
    }
  }
  memcpy(out, tau, sizeof(tau));
  return true;
}
