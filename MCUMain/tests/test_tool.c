/* SPDX-License-Identifier: Apache-2.0 */
#include "../core/motion.h"
#include "../core/tool.h"

#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void test_commands(void) {
  m6_tool t = M6_TOOL_DEFAULT;
  const char *full[] = {"tool", "65535", "-48", "0",      "64",
                        "-180", "90",    "180", "250.125"};
  assert(m6_tool_parse(&t, 9, full));
  assert(t.id == 65535 && t.mass_g == 250.125f);
  char json[M6_TOOL_JSON_CAP];
  const char expected[] =
      "{\"id\":65535,\"tcp\":[-48,0,64,-180,90,180],\"mass_g\":250.125}";
  assert(m6_tool_json(&t, json, sizeof(expected)) == (int)strlen(expected));
  assert(!strcmp(json, expected));
  assert(m6_tool_json(&t, json, sizeof(expected) - 1) == -1);
  assert(m6_tool_parse(&t, 8, full));
  assert(t.mass_g == -1);
  const char *short_form[] = {"tool", "8e1"};
  assert(m6_tool_parse(&t, 2, short_form));
  assert(m6_tool_json(&t, json, sizeof(json)) > 0);
  assert(!strcmp(json, "{\"id\":0,\"tcp\":[0,0,80,0,0,0],\"mass_g\":null}"));
  const char *zero[] = {"tool", "0", "0", "0", "0", "0", "0", "0", "0"};
  assert(m6_tool_parse(&t, 9, zero));
  assert(m6_tool_json(&t, json, sizeof(json)) > 0);
  assert(!strcmp(json, "{\"id\":0,\"tcp\":[0,0,0,0,0,0],\"mass_g\":0}"));
}

static void test_rejections(void) {
  const m6_tool initial = {42, {1, 2, 3, 4, 5, 6}, 7};
  m6_tool t = initial;
  const char *args[] = {"tool", "1", "0", "0", "80", "0", "0", "0", "9"};
  assert(!m6_tool_parse(&t, 0, NULL));
  assert(!m6_tool_parse(&t, 1, args));
  assert(!m6_tool_parse(&t, 7, args));
  assert(!m6_tool_parse(&t, 10, args));
  const struct {
    int index;
    const char *token;
  } bad[] = {
      {0, "toolx"}, {1, ""},        {1, "65536"},  {1, "4294967296"},
      {1, "-1"},    {1, "1.0"},     {1, "1e2"},    {2, "0.001"},
      {3, "-1"},    {4, "-0.001"},  {4, "80.001"}, {4, "nan"},
      {4, "1e500"}, {4, "-1e-500"}, {5, "-180.1"}, {6, "180.1"},
      {7, "-inf"},  {7, "0x2"},     {7, "0.2x"},   {7, ""},
      {7, NULL},    {8, "-1"},      {8, "NaN"},    {8, "10g"},
  };
  for (size_t i = 0; i < sizeof(bad) / sizeof(*bad); ++i) {
    const int k = bad[i].index;
    const char *original = args[k];
    args[k] = bad[i].token;
    assert(!m6_tool_parse(&t, 9, args));
    args[k] = original;
  }
  assert(t.id == initial.id && t.mass_g == initial.mass_g);
  assert(!memcmp(t.tcp, initial.tcp, sizeof(t.tcp)));
}

static void test_precision(void) {
  m6_tool t = {65535,
               {-1.23456789e-10f, -1.23456789e-12f, 1.23456789e-14f,
                -1.23456789e-16f, -1.23456789e-18f, -1.23456789e-20f},
               FLT_MAX};
  char json[M6_TOOL_JSON_CAP];
  assert(m6_tool_json(&t, json, sizeof(json)) > 0);
  m6_tool parsed;
  float *v = parsed.tcp;
  assert(sscanf(json, "{\"id\":%u,\"tcp\":[%f,%f,%f,%f,%f,%f],\"mass_g\":%f}",
                &parsed.id, v, v + 1, v + 2, v + 3, v + 4, v + 5,
                &parsed.mass_g) == 8);
  assert(parsed.id == t.id && parsed.mass_g == t.mass_g);
  assert(!memcmp(v, t.tcp, sizeof(t.tcp)));
  t.tcp[1] = NAN;
  assert(m6_tool_json(&t, json, sizeof(json)) == -1);
}

static void test_model(void) {
  const float q[] = {0.3f, -0.4f, 0.6f, -0.2f, 0.7f, 0.1f};
  kin_model_t model;
  kin_transform_t flange, tcp;
  motion_model(&model, 0);
  assert(kin_forward(&model, q, &flange) == KIN_STATUS_OK);
  const m6_tool t = {13, {15, -20, 30, 90, -90, 180}, 500};
  m6_tool_model(&model, &t);
  m6_tool_model(&model, &t); // Reapplication must not accumulate offsets.
  assert(kin_forward(&model, q, &tcp) == KIN_STATUS_OK);
  for (int i = 0; i < 3; ++i) {
    const float *r = flange.rotation + 3 * i;
    float offset = 0.015f * r[0] - 0.020f * r[1] + 0.030f * r[2];
    assert(fabsf(tcp.position[i] - flange.position[i] - offset) < 1e-7f);
    // Rz(180) Ry(-90) Rx(90) maps tool X,Y,Z to flange Z,X,Y.
    for (int j = 0; j < 3; ++j)
      assert(fabsf(tcp.rotation[3 * i + j] - r[(j + 2) % 3]) < 1e-6f);
  }
}

static void test_profile(void) {
  m6_tool_profile profile = M6_TOOL_PROFILE_DEFAULT;
  assert(m6_tool_profile_valid(&profile));

  profile.id = 2;
  strcpy(profile.type, "suction");
  profile.height_mm = 79.2f;
  profile.center_mm[0] = -4.5f;
  profile.center_mm[1] = -7.79423f;
  profile.center_mm[2] = 79.2f;
  profile.tcp[0] = -4.5f;
  profile.tcp[1] = -7.79423f;
  profile.tcp[2] = 79.2f;
  profile.tcp[5] = 60;
  profile.radius_mm = 28.5f;
  assert(m6_tool_profile_valid(&profile));

  const float q[] = {0.3f, -0.4f, 0.6f, -0.2f, 0.7f, 0.1f};
  kin_model_t profile_model, tool_model;
  m6_tool_profile_model(&profile_model, &profile);
  const m6_tool tool = {profile.id,
                        {-4.5f, -7.79423f, 79.2f, 0, 0, 60},
                        -1};
  m6_tool_model(&tool_model, &tool);
  kin_transform_t a, b;
  assert(kin_forward(&profile_model, q, &a) == KIN_STATUS_OK);
  assert(kin_forward(&tool_model, q, &b) == KIN_STATUS_OK);
  for (int i = 0; i < 3; ++i)
    assert(fabsf(a.position[i] - b.position[i]) < 1e-7f);
  for (int i = 0; i < 9; ++i)
    assert(fabsf(a.rotation[i] - b.rotation[i]) < 1e-7f);

  profile.center_mm[2] = 78.0f;
  assert(!m6_tool_profile_valid(&profile));
  profile.center_mm[2] = 79.2f;
  profile.radius_mm = 0;
  assert(!m6_tool_profile_valid(&profile));
  profile.radius_mm = 28.5f;
  strcpy(profile.type, "bad type");
  assert(!m6_tool_profile_valid(&profile));
}

int main(void) {
  test_commands();
  test_rejections();
  test_precision();
  test_model();
  test_profile();
  return 0;
}
