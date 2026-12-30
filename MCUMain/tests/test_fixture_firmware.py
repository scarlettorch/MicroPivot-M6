"""Run the unmodified Zephyr J2 shell/worker against a deterministic test clock and fake CAN."""

from pathlib import Path
import subprocess
import tempfile
import unittest


HARNESS = r"""
#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "arm_can.h"
#include "fixture.h"
#define BUILD_ASSERT(cond) _Static_assert(cond, "config")
#define IS_ENABLED(name) 0
#define ARG_UNUSED(a) (void)(a)
#define K_FOREVER -1
#define K_SEM_DEFINE(s,...) static int s
#define K_THREAD_DEFINE(...)
#define SHELL_CMD_ARG_REGISTER(...)
#define CONFIG_SHELL_CMD_BUFF_SIZE 256
#define K_TIMEOUT_ABS_MS(t) (t)
struct shell {struct {int cmd_buff_len;} *ctx;};
static struct shell sh;
static char reply[512];
static int64_t now;
static const char *test;
static int enables, tracks, disables, running;
struct reading axes[6];
kin_model_t model;
int64_t cycle_end;
int bus_error;
typedef int k_spinlock_key_t;
struct k_spinlock {int held;};
static int k_spin_lock(struct k_spinlock *p) {assert(!p->held);return p->held=1;}
static void k_spin_unlock(struct k_spinlock *p,int old) {assert(old==1&&p->held);p->held=0;}
#define mcu_base_app_comm_ready() true
#define shell_print(shell,...) ((void)(shell),snprintf(reply,sizeof(reply), __VA_ARGS__))
static int64_t k_uptime_get(void) {return now;}
#define sys_rand32_get() 100U
#define k_sem_take(s,tm) assert((*s)-- == 1)
#define k_sem_give(s) assert(++(*s) == 1)
static void k_msleep(int ms);
static void k_sleep(int64_t t);
#include "j2_fixture.c"

static int command(char *line) {
    char *args[]={"m6",line};
    return cmd_fixture(&sh,2,args);
}
static void advance(int64_t t) {
    static unsigned seq=1;
    now=t;
    if ((phase==STARTING || phase==ACTIVE) && now-first>=20*seq) {
        if (!strcmp(test,"click") || (!strcmp(test,"loss")&&tracks>7)) return;
        if (!strcmp(test,"release")&&tracks>3) {command("estop");return;}
        if (!strcmp(test,"repeat")&&tracks>3) {assert(command("hold 101 1")<0);return;}
        char line[32];
        snprintf(line,sizeof(line),"hold 101 %u",++seq);
        assert(command(line)==0);
    }
}
static void k_sleep(int64_t t) {advance(t);}
static void k_msleep(int ms) {advance(now+ms);}

int read_axis(struct reading *a,bool full,int *failed) {
    (void)full; (void)failed;
    if (a==&axes[1]&&running) {
        if (!strcmp(test,"delay")&&tracks==6) now+=6;
        if (!strcmp(test,"lost")&&tracks==10) return -ETIMEDOUT;
    }
    if (!strcmp(test,"moved") && running && a==&axes[4]) a->q=0.01;
    if (!strcmp(test,"postcheck") && disables && a==&axes[1]) a->q=0.01;
    return 0;
}

int j2_output(enum j2_output mode,float pm,float delta) {
    struct reading *a=&axes[1];
    assert(!guard.held);
    if (mode==J2_DISABLE) {
        assert(++disables==1 && phase==STOPPING);
        running=0;
        if (!strcmp(test,"disable_lost")) return -ENOMSG;
        a->sample.motor.state=0;
        return 0;
    }
    assert(j2_permitted() && phase==ACTIVE && cycle_end>now);
    if (mode==J2_ENABLE) {
        assert(!running && ++enables==1 && permit.seq>=3);
        running=1;
        if (!strcmp(test,"enable_lost")) return -ETIMEDOUT;
        a->sample.motor.state=1;
        return 0;
    }
    assert(mode==J2_TRACK && running && ++tracks<=160 && pm==a->pm);
    uint8_t frame[8];
    assert(fixture_pack(&a->axis, pm,delta,frame));
    if (!strcmp(test,"tx_fail")&&tracks==7) return -EIO;
    if (!strcmp(test,"stuck")) return 0;
    a->sample.motor.position=a->pm+delta;
    a->q=q0[1]+delta;
    if (!strcmp(test,"torque")&&tracks==8) a->sample.motor.torque=1;
    return 0;
}
int main(int argc,char **argv) {
    assert(argc==2);
    test=argv[1];
    sh.ctx=calloc(1,sizeof(*sh.ctx));
    motion_model(&model,0);
    const float contact[6]={8.62837f,-38.92642f,88.19965f,-4.02557f,49.76345f,-55.60303f};
    for(int i=0;i<6;++i) {
        struct reading *a=&axes[i];
        a->axis=m6_dm_reference[i];
        a->axis.mode=DM_MIT;
        a->axis.timeout_ticks=2000;
        a->axis.mapping=(struct dm_limits){12.5f,i<3?10:30,i<3?28:10};
        a->ratio=i<3?40:10;
        a->q=!strcmp(test,"contact")?contact[i]*FIXTURE_RAD:0;
        a->sample.motor.position=a->pm=-0.008f;
    }
    assert(command("info")==0 && phase==LOCKED && strstr(reply,"j2_fixture"));
    assert(command("hold 101 1")<0 && command("movej 0 0 0 0 0 0")<0);
    if (!strcmp(test,"timeout")) axes[5].axis.timeout_ticks=0;
    if (!strcmp(test,"busy")) axes[3].sample.motor.state=1;
    if (!strcmp(test,"timeout")||!strcmp(test,"contact")||!strcmp(test,"busy")) {
        assert(command("prepare")<0 && phase==LOCKED && !enables);
        free(sh.ctx);return 0;
    }
    assert(command("prepare")==0&&phase==READY&&!enables);
    if (!strcmp(test,"replay")) {
        now=permit.deadline;
        assert(command("hold 101 1")<0 && phase==LOCKED && !enables);
        free(sh.ctx);return 0;
    }
    assert(command("hold 101 1")==0&&phase==STARTING);
    worker(NULL,NULL,NULL);
    assert(command("result")==0);
    assert(!running);
    if (!strcmp(test,"click")) assert(!enables&&!disables&&!tracks);
    else assert(enables==1&&disables==1);
    if (!strcmp(test,"ok")) {
        assert(phase==DONE && tracks==160 && disabled);
    } else {
        assert(phase==FAULT);
        assert(disabled==!!strcmp(test,"disable_lost"));
        if (!strcmp(test,"loss")||!strcmp(test,"release")||!strcmp(test,"repeat")) assert(tracks<30);
    }
    assert(command("prepare")<0 && !begin_test);
    free(sh.ctx);
}
"""


class FirmwareTest(unittest.TestCase):
    def test_faults(self):
        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            for name in [
                "app.h",
                "zephyr/kernel.h",
                "zephyr/shell/shell.h",
                "zephyr/random/random.h",
            ]:
                (d / name).parent.mkdir(parents=True, exist_ok=True)
                (d / name).touch()
            (d / "test.c").write_text(HARNESS)
            subprocess.run(
                [
                    "cc",
                    "-std=c11",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-DM6_J2_FIXTURE",
                    "-I" + tmp,
                    "-Ifirmware/src",
                    "-Icore",
                    "-Imotor",
                    "-I../../VectorSpin/src",
                    "-I../../digital_twin/c_kinematics/include",
                    str(d / "test.c"),
                    "motor/fixture.c",
                    "-Lbuild",
                    "-lm6",
                    "-Lbuild/motor",
                    "-lm6_motor",
                    "-lm",
                    "-Wl,-rpath," + str(root / "build"),
                    "-o",
                    str(d / "test"),
                ],
                cwd=root,
                check=True,
            )
            for scenario in (
                "ok",
                "click",
                "release",
                "contact",
                "timeout",
                "replay",
                "busy",
                "loss",
                "repeat",
                "enable_lost",
                "disable_lost",
                "delay",
                "lost",
                "tx_fail",
                "moved",
                "torque",
                "postcheck",
                "stuck",
            ):
                with self.subTest(scenario=scenario):
                    subprocess.run([d / "test", scenario], cwd=d, check=True, timeout=1)
