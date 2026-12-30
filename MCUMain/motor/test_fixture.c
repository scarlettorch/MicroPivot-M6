#include "fixture.h"
#include <assert.h>
#include <math.h>
#include <string.h>

int main(void)
{
	struct fixture_permit p = {123, 0, 5000};
	assert(fixture_hold(&p, 123, 1, 4999));
	assert(!fixture_hold(&p, 123, 2, 5059));
	assert(!fixture_hold(&p, 123, 2, 5060));
	p = (struct fixture_permit){123, 0, 5000};
	assert(!fixture_hold(&p, 123, 2, 10));
	p = (struct fixture_permit){123, 0, 5000};
	assert(!fixture_hold(&p, 111, 1, 10));
	p = (struct fixture_permit){123, 0, 5000};
	assert(fixture_hold(&p, 123, 1, 10));
	assert(!fixture_hold(&p, 123, 1, 20));
	struct m6_dm_axis a = m6_dm_reference[1];
	a.mode = DM_MIT;
	a.mapping = (struct dm_limits){12.5, 10, 28};
	uint8_t d[8] = {0};
	assert(!fixture_pack(&a, 0, 0, d));
	a.timeout_ticks = 2000;
	assert(!fixture_pack(&a, NAN, 0, d));
	assert(!fixture_pack(&a, 0, NAN, d));
	assert(!fixture_pack(&a, 0, -0.01f, d));
	assert(!fixture_pack(&a, 0, FIXTURE_PEAK + 0.00001f, d));
	for (int i = 0; i < 6; ++i) {
		a.id = i + 1;
		assert(fixture_pack(&a, 0, 0, d) == (i == 1));
	}
	a.id = 2;
	for (int ms = 0; ms <= 800; ++ms) {
		float dx = fixture_delta(ms);
		assert(dx == fixture_delta(800 - ms));
		assert(fixture_pack(&a, -0.675f, dx, d));
		float pos = ((d[0] << 8) | d[1]) * 25.f / 65535 - 12.5f;
		assert(fabsf(pos + 0.675f - dx) < 0.00039f);
		assert(((d[2] << 4) | (d[3] >> 4)) == 2047);
		assert((((d[3] & 15) << 8) | d[4]) == 245);
		assert(((d[5] << 4) | (d[6] >> 4)) == 409);
		assert((((d[6] & 15) << 8) | d[7]) == 2047);
	}
	assert(fixture_delta(400) == FIXTURE_PEAK && fixture_delta(801) == 0);
	struct m6_dm_sample s = {.motor = {.state = 1, .position = 0.1f}};
	assert(fixture_sample(&s, 1, true, 0, 0, 0.1f));
	assert(!fixture_sample(&s, 1, false, 0, 0, 0.1f));
	assert(!fixture_sample(&s, 2, true, 0, 0, 0.1f));
	assert(!fixture_sample(&s, 1, true, NAN, 0, 0.1f));
	assert(!fixture_sample(&s, 1, true, -0.003f, 0, 0.1f));
	assert(!fixture_sample(&s, 1, true, 0.01f, 0, 0.1f));
	assert(!fixture_sample(&s, 1, true, 0, 0, 0.11f));
	s.motor.torque = 0.4f;
	assert(!fixture_sample(&s, 1, true, 0, 0, 0.1f));
	return 0;
}
