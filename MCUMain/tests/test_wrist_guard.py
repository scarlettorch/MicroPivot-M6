"""Host-only wrist guard tests. Link the actual VectorSpin codec without a CAN driver."""

from pathlib import Path
import subprocess
import tempfile
import unittest


HARNESS = r"""
#include "wrist_guard.h"
#include <assert.h>
#include <limits.h>
#include <math.h>
#include <string.h>

_Static_assert(WRIST_J6 == 5 && WRIST_LEASE_US == 60000U, "wrist identity and lease");
_Static_assert(WRIST_HOLD_MS == 300U && WRIST_JOG_MS == 800U, "bounded actions");

static void reject(struct wrist_lease p, const char *args, uint64_t now) {
    struct wrist_lease old = p;
    assert(!wrist_renew(&p, args, now));
    assert(!p.token && p.seq == old.seq && p.due_us == old.due_us);
    assert(!wrist_renew(&p, "17 1", 1)); // Never revive a rejected token.
}

static void leases(void) {
    const struct wrist_lease start = {.token=17, .due_us=100};
    const char *invalid[] = {
        "", " ", "17", "17 ", " 17 1", "17  1", "17 1 ", "17 1 2",
        "17\t1", "17 1\r", "17 1\n", "17 1e0", "17 1.0", "0x11 1",
        "017 1", "17 01", "0 1", "17 0", "+17 1", "17 +1", "-17 1",
        "17 -1", "16 1", "17 2", "4294967313 1", "17 4294967297",
        "17 9999999999999999999999999999999999999999999"
    };
    for (unsigned i=0; i<sizeof(invalid)/sizeof(*invalid); ++i)
        reject(start, invalid[i], 99);
    reject(start, "17 1", 100);
    reject(start, "17 1", 101);
    reject((struct wrist_lease){.due_us=100}, "0 1", 99);
    struct wrist_lease p = start;
    assert(wrist_renew(&p, "17 1", 99) && p.token==17 && p.seq==1 && p.due_us==60099);
    reject(p, "17 1", 100);
    reject(p, "17 3", 100);
    assert(wrist_renew(&p, "17 2", 60098) && p.seq==2 && p.due_us==120098);
    reject(p, "17 3", 120098);
    p = (struct wrist_lease){.token=UINT32_MAX,.seq=UINT32_MAX-1,.due_us=UINT64_MAX};
    reject(p, "4294967295 4294967295", UINT64_MAX-59999);
    assert(wrist_renew(&p, "4294967295 4294967295", UINT64_MAX-60000));
    assert(p.seq==UINT32_MAX && p.due_us==UINT64_MAX);
    reject(p, "4294967295 0", UINT64_MAX-1);
    reject(p, "4294967295 1", UINT64_MAX-1);
}

static struct m6_dm_axis axis(unsigned i) {
    struct m6_dm_axis a = m6_dm_reference[i];
    a.mapping = (struct dm_limits){12.5f, i<3 ? 10 : 30, i<3 ? 28 : 10};
    a.mode = DM_MIT;
    a.timeout_ticks = 2000;
    return a;
}

static void no_frame(const struct m6_dm_axis *a, float pm, bool jog, unsigned ms) {
    uint8_t data[8], original[8];
    memset(data, 0xa5, sizeof(data));
    memcpy(original, data, sizeof(data));
    assert(!wrist_pack(a, pm, jog, ms, data));
    assert(!memcmp(data, original, sizeof(data)));
}

static void mappings(void) {
    const struct m6_dm_sample off = {0};
    for (unsigned i=0; i<6; ++i) {
        struct m6_dm_axis a = axis(i);
        assert(wrist_ok(&a, i, &off, false, 0, 0, 0));
        assert(!wrist_ok(&a, 6, &off, false, 0, 0, 0));
        assert(!wrist_ok(&a, UINT_MAX, &off, false, 0, 0, 0));
        if (i!=5) no_frame(&a, 0, true, 1);
        for (unsigned id=0; id<=255; ++id) {
            if (id==i+1) continue;
            a.id=id;
            assert(!wrist_ok(&a, i, &off, false, 0, 0, 0));
            if (i==5) no_frame(&a, 0, false, 0);
        }
        for (int k=0; k<10; ++k) {
            a = axis(i);
            switch (k) {
                case 0: a.sign *= -1; break;
                case 1: a.master=1; break;
                case 2: a.mode=DM_POSITION; break;
                case 3: a.timeout_ticks=0; break;
                case 4: a.timeout_ticks=2001; break;
                case 5: a.mapping.position=12; break;
                case 6: a.mapping.velocity=i<3 ? 30 : 10; break;
                case 7: a.mapping.torque=i<3 ? 10 : 28; break;
                case 8: a.mapping.position=NAN; break;
                case 9: a.mapping.velocity=INFINITY; break;
            }
            assert(!wrist_ok(&a, i, &off, false, 0, 0, 0));
            no_frame(&a, 0, true, 400);
        }
    }
    struct m6_dm_axis j6 = axis(5);
    assert(dm_control_id(j6.id, j6.mode)==6);
    no_frame(&j6, 0, false, 300);
    no_frame(&j6, 0, true, 800);
    no_frame(&j6, 0, true, UINT_MAX);
    const float invalid[] = {12, -12, NAN, INFINITY, -INFINITY};
    for (unsigned i=0; i<sizeof(invalid)/sizeof(*invalid); ++i) {
        no_frame(&j6, invalid[i], true, 0);
        no_frame(&j6, invalid[i], false, 0);
    }
}

static bool delta(unsigned i, bool powered, float dq_deg, float dp_deg) {
    struct m6_dm_axis a = axis(i);
    struct m6_dm_sample s = {0};
    s.motor.state = (i == 5 && powered);
    s.motor.position = dp_deg * WRIST_RAD; // Unsigned by installation.
    return wrist_ok(&a, i, &s, powered, dq_deg*WRIST_RAD, 0, 0);
}

static void feedback(void) {
    for (unsigned i=0; i<6; ++i) {
        struct m6_dm_axis a = axis(i);
        for (unsigned powered=0; powered<=1; ++powered) {
            const unsigned expected = powered && i==5;
            struct m6_dm_sample s = {0};
            struct dm_feedback *m = &s.motor;
            for (unsigned state=0; state<16; ++state) {
                m->state=state;
                assert(wrist_ok(&a,i,&s,powered,0,0,0)==(state==expected));
            }
            m->state=expected;
            m->motor_temperature=m->mos_temperature=54;
            for (int sign=-1; sign<=1; sign+=2) {
                m->velocity = sign * 0.05f;
                m->torque = sign * (i==5 ? 0.12f : 0.35f);
                assert(wrist_ok(&a,i,&s,powered,0,0,0));
                for (int k=0; k<12; ++k) {
                    struct m6_dm_sample bad = s;
                    float q=0, q0=0, pm0=0;
                    switch (k) {
                        case 0: bad.motor.motor_temperature=55; break;
                        case 1: bad.motor.mos_temperature=55; break;
                        case 2: bad.motor.velocity*=1.001f; break;
                        case 3: bad.motor.torque*=1.001f; break;
                        case 4: bad.motor.position=NAN; break;
                        case 5: bad.motor.velocity=NAN; break;
                        case 6: bad.motor.torque=NAN; break;
                        case 7: q=NAN; break;
                        case 8: q0=INFINITY; break;
                        case 9: pm0=NAN; break;
                        case 10: pm0=bad.motor.position=sign*12.0f; break;
                        case 11: q=-INFINITY; break;
                    }
                    assert(!wrist_ok(&a,i,&bad,powered,q,q0,pm0));
                }
            }
        }
        assert(delta(i, false, .119f, i==4 ? -.119f : .119f));
        assert(!delta(i, false, .121f, i==4 ? -.121f : .121f));
        if (i!=5) assert(!delta(i, true, .15f, i==4 ? -.15f : .15f));
    }
    assert(delta(4, true, .10f, -.10f));
    assert(!delta(4, true, .10f, .10f));
    assert(delta(5, true, .299f, .299f));
    assert(!delta(5, true, .301f, .299f));
    assert(!delta(5, true, .299f, .301f));
    assert(delta(5, true, -.099f, -.099f));
    assert(!delta(5, true, -.101f, -.099f));
    assert(!delta(5, true, -.099f, -.101f));
    assert(delta(5, true, .169f, .05f));
    assert(!delta(5, true, .171f, .05f));
    assert(!delta(5, true, .05f, .171f));
}

static void trajectory(void) {
    const struct m6_dm_axis a = axis(5);
    const float pm_values[] = {-11.99f, -.978f, 0, .482f, 11.99f};
    const float q0 = -.977f;
    assert(WRIST_MAX_DEG==.15f);
    for (unsigned j=0; j<sizeof(pm_values)/sizeof(*pm_values); ++j) {
        float pm=pm_values[j];
        uint8_t hold[8];
        assert(wrist_pack(&a, pm, false, 0, hold));
        for (unsigned ms=1; ms<300; ++ms) {
            uint8_t d[8];
            assert(wrist_pack(&a, pm, false, ms, d));
            assert(!memcmp(d,hold,8));
        }
        unsigned prev=0, peak=0, base=0;
        for (unsigned ms=0; ms<800; ++ms) {
            uint8_t d[8];
            assert(wrist_pack(&a, pm, true, ms, d));
            if (!ms) assert(!memcmp(d,hold,8));
            // Check bit fields independently of the MIT encoder.
            unsigned pos=(d[0]<<8)|d[1];
            assert(((d[2]<<4)|(d[3]>>4))==2047);
            assert((((d[3]&15)<<8)|d[4])==65);
            assert(((d[5]<<4)|(d[6]>>4))==122);
            assert((((d[6]&15)<<8)|d[7])==2047);
            if (!ms) base=pos;
            if (ms==400) peak=pos;
            assert(ms<=400 ? pos>=prev : pos<=prev);
            prev=pos;
            double t=(ms<=400 ? ms : 800-ms)/400.0;
            double delta_rad=.15*WRIST_RAD*t*t*(3-2*t);
            double actual=pos*25.0/65535.0-12.5;
            assert(fabs(actual-(pm+delta_rad))<25.0/65535.0+0.000004);
            // Synthetic feedback has the same absolute PM code but a
            // distinct output-axis origin. Exercise the real reply decoder.
            struct m6_dm_frame rx = {.len=8, .data={0x16,d[0],d[1],0x80,0x08,0,25,25}};
            struct m6_dm_sample s;
            assert(!m6_dm_feedback(&a,&rx,&s));
            assert(wrist_ok(&a,5,&s,true,q0+(float)delta_rad,q0,pm));
            if (ms==400) assert(!wrist_ok(&a,5,&s,true,q0,q0,pm));
            rx.data[0]=0x15;
            assert(m6_dm_feedback(&a,&rx,&s));
        }
        assert(peak>base && prev>=base && prev<=base+1);
    }
}

static void centered(void) {
    const struct m6_dm_axis a = axis(5);
    uint8_t b[8], old[8];
    assert(!wrist_pack_centered(&a, NAN, true, 0, b));
    assert(!wrist_pack_centered(&a, 12, true, 0, b));
    assert(!wrist_pack_centered(&a, 0, true, 800, b));
    assert(!wrist_pack_centered(&a, 0, false, 300, b));
    for (int j=-200; j<=200; j++) {
        float pm=j*0.05997f;
        unsigned prev=0;
        for (unsigned ms=0; ms<800; ms+=5) {
            assert(wrist_pack_centered(&a,pm,true,ms,b));
            assert(wrist_pack(&a,pm,true,ms,old));
            assert((b[3]&15)==(old[3]&15) && !memcmp(b+4,old+4,4));
            assert(((b[2]<<4)|(b[3]>>4))==2048);
            unsigned pos=(b[0]<<8)|b[1];
            assert(ms<=400 ? pos>=prev : pos<=prev);
            double t=(ms<=400 ? ms : 800-ms)/400.0;
            double delta=.15*WRIST_RAD*t*t*(3-2*t);
            assert(fabs(pos*25./65535.-12.5-pm-delta)<12.5/65535.+4e-6);
            if (!ms) {
                assert(wrist_pack_centered(&a,pm,false,0,old));
                assert(!memcmp(b,old,8));
            }
            prev=pos;
        }
    }
}

#ifdef M6_WRIST_RESPONSE
static void response(void) {
    const struct m6_dm_axis a = axis(5);
    float pm=-0.96148992f;
    uint8_t d[8], h[8];
    assert(wrist_pack_centered(&a,pm,false,0,h));
    for (unsigned ms=0;ms<800;ms+=5) {
        assert(wrist_pack_centered(&a,pm,true,ms,d));
        if (!ms || ms==795) assert(!memcmp(h,d,8));
        assert((((d[3]&15)<<8)|d[4])==196 && ((d[5]<<4)|(d[6]>>4))==262);
        struct dm_feedback m={.state=1,.position=pm};
        assert(wrist_target_ok(d,&m));
        for (unsigned k=2;k<8;k++) {
            d[k]^=1;
            assert(!wrist_target_ok(d,&m));
            d[k]^=1;
        }
        m.position=pm+0.27f*WRIST_RAD;
        if (!ms) assert(!wrist_target_ok(d,&m));
        m.position=pm-0.09f*WRIST_RAD;
        if (ms==400) assert(!wrist_target_ok(d,&m));
        m.position=NAN;
        assert(!wrist_target_ok(d,&m));
        m.position=pm; m.velocity=0.051f;
        assert(!wrist_target_ok(d,&m));
        m.velocity=0; m.torque=-0.121f;
        assert(!wrist_target_ok(d,&m));
        m.torque=0; m.state=0;
        assert(!wrist_target_ok(d,&m));
    }
}
#endif

int main(int argc, char **argv) {
    assert(argc==2);
    if (!strcmp(argv[1],"leases")) leases();
    else if (!strcmp(argv[1],"mappings")) mappings();
    else if (!strcmp(argv[1],"feedback")) feedback();
    else if (!strcmp(argv[1],"trajectory")) trajectory();
    else if (!strcmp(argv[1],"centered")) centered();
#ifdef M6_WRIST_RESPONSE
    else if (!strcmp(argv[1],"response")) response();
#endif
    else assert(0);
}
"""


class WristGuardTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        folder = tempfile.TemporaryDirectory()
        cls.addClassCleanup(folder.cleanup)
        cls.exe = Path(folder.name) / "wrist"
        cls.build(cls.exe)
        cls.build(cls.exe.with_name("response"), "-DM6_WRIST_RESPONSE=1")

    @classmethod
    def build(cls, exe, *flags):
        subprocess.run(
            [
                "cc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                "-Imotor", "-I../../VectorSpin/src", "motor/wrist_guard.c",
                "motor/dm.c", "../../VectorSpin/src/damiao_protocol.c",
                *flags, "-x", "c", "-", "-lm", "-o", exe,
            ],
            cwd=Path(__file__).resolve().parents[1],
            input=HARNESS, text=True, check=True, timeout=15,
        )

    def run_case(self, name):
        subprocess.run([self.exe, name], cwd=self.exe.parent, check=True, timeout=3)

    def test_lease_and_strict_parser(self):
        self.run_case("leases")

    def test_mapping_and_fixed_id(self):
        self.run_case("mappings")

    def test_feedback_and_encoder_disagreement(self):
        self.run_case("feedback")

    def test_hold_and_return_mit_round_trip(self):
        self.run_case("trajectory")

    def test_live_trial_centered_mapping(self):
        self.run_case("centered")

    def test_guarded_pd24(self):
        exe = self.exe.with_name("response")
        for name in ("leases", "mappings", "feedback", "trajectory", "response"):
            subprocess.run([exe, name], cwd=exe.parent, check=True, timeout=3)
