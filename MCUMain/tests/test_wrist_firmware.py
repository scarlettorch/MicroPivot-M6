"""Run the actual wrist worker and its CAN transport with a synthetic bus and clock."""

import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import Mock

import wrist_trace
import wrist_feed

CODE = r"""
#include "arm_can.h"
#include "wrist.h"
#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#define M6_COMMISSION 1
#define ARRAY_SIZE(a) (sizeof(a)/sizeof(*(a)))
#define M6_WRIST 1
#define CONFIG_TIMER_HAS_64BIT_CYCLE_COUNTER 1
#define CONFIG_MCU_OTA 0
#define CONFIG_MCU_OTA_CAN 0
#define CONFIG_MCU_COMM_TRANSPORT_CAN 0
#define CONFIG_CAN_SHELL 0
#define BUILD_ASSERT(c) _Static_assert((c), #c)
#define IS_ENABLED(c) (c)
#define ARG_UNUSED(x) (void)x
#define DT_PROP(n,key) 1000000
#define DEVICE_DT_GET(x) (&fake)
#define CAN_STD_ID_MASK 0x7ff
#define K_NO_WAIT 0
#define K_FOREVER -1
#define K_SEM_DEFINE(name,initial,n) static int name
#define K_THREAD_DEFINE(name,size,entry,...) static void *name __attribute__((unused)) = (void*)entry
#define CAN_MSGQ_DEFINE(name,n) static struct queue name
#define k_cyc_to_us_floor64(x) (x)
struct device {int x;};
struct can_frame {uint32_t id; uint8_t flags,dlc,data[8];};
struct can_filter {int id,mask;};
struct queue {struct can_frame rx; bool waiting;};
struct k_spinlock {int locked;};
typedef int k_spinlock_key_t;
static int k_spin_lock(struct k_spinlock *g) {assert(!g->locked);return g->locked=1;}
static void k_spin_unlock(struct k_spinlock *g,int key){assert(g->locked==key);g->locked=0;}
static struct {uint32_t TXBRP,TXBCR;} regs;
#define FDCAN2 (&regs)
static const struct device fake;
struct shell {int x;};
static const struct shell tty;
static char out[1024];
#define shell_print(sh,...) ((void)(sh),(void)snprintf(out,sizeof(out),__VA_ARGS__))
static uint64_t now=10000000000LL;
static int sched_lock=0;
static uint64_t k_cycle_get_64(void){now+=2;return now;}
static void k_sched_lock(void){sched_lock++;}
static void k_sched_unlock(void){assert(sched_lock--==1);}
static void advance(uint32_t us);
static void k_msleep(unsigned ms){while(ms--) advance(1000);}
static void k_busy_wait(unsigned us){advance(us);}
static unsigned sys_rand32_get(void){static unsigned t=100; return ++t;}
static void k_sem_reset(int *p){*p=0;}
static void k_sem_give(int *p){*p=1;}
static int k_sem_take(int *p,int wait){(void)wait;if (!*p) return -1; *p=0; return 0;}
static int k_msgq_num_used_get(struct queue *q){return q->waiting;}
static void k_msgq_purge(struct queue *q){q->waiting=false;}
static int k_msgq_get(struct queue *q,struct can_frame *r,int wait){
    assert(wait==0);if (!q->waiting) return -1;*r=q->rx;q->waiting=false;return 0;
}
static bool device_is_ready(const struct device*d){return d==&fake;}
static int can_add_rx_filter_msgq(const struct device*d,struct queue*q,const struct can_filter*f){
    assert(d==&fake && q && f->id==0 && f->mask==0x7ff);return 0;
}
static int can_start(const struct device *d){assert(d==&fake);return 0;}
static int can_stop(const struct device *d){assert(d==&fake);return 0;}
typedef void (*callback)(const struct device *,int,void *);
static int can_send(const struct device*,const struct can_frame*,int,callback,void*);
#include "arm_can.c"
#include "wrist.c"
static const m6_tool bare=M6_TOOL_DEFAULT;
static const char *scenario;
static bool is(const char *s){return !strcmp(scenario,s);}
static bool on, pumping, interrupted;
static int enabled, disabled, targets, primes, requests;
static uint64_t next_hold,last_target;
static unsigned seq,token;
static unsigned streamed;
static float motor_pos;
static int cmd(const char *s){return wrist_command(&tty,s,true,&bare);}
static void pulse(void){
    char line[80];
    snprintf(line,sizeof(line),"wrist-hold %u %u",token,++seq);
    assert(!cmd(line));
    if (stage==ACTIVE && live.us) {
        assert(strstr(out,"\"live\":{\"us\":") && strstr(out,"\"torque_unm\":-"));
        assert(strstr(out,"\"xout_udeg\":") && strstr(out,"\"target_udeg\":"));
        assert(live.us>streamed && live.us<=(jog?800000:300000));
        if (is("stuck")) assert(!live.xout_udeg);
        streamed=live.us;
        if (is("normal") || is("stuck")) printf("LIVE %s\n",out);
    } else assert(!strstr(out,"\"live\""));
}
static void advance(uint32_t us){
    now+=us;
    if (!pumping || now<next_hold || interrupted) return;
    assert(!sched_lock);
    if (stage==STOPPING) {
        if (!is("lost") && !is("expired")) {
            pulse();
            assert(strstr(out,"\"phase\":\"stopping\""));
        }
        pumping=false;
        return;
    }
    if (is("expired") && stage==STARTING) {pumping=false;return;}
    if (on && (is("lost") || is("release") || is("wrong") || is("inspect") || is("trace_busy"))) {
        interrupted=true;
        if (is("release")) assert(!cmd("estop"));
        if (is("wrong")) assert(cmd("wrist-hold 21 0")<0);
        if (is("inspect")) assert(cmd("state")<0);
        if (is("trace_busy")) assert(cmd("wrist-trace 0")<0);
        return;
    }
    pulse();next_hold=now+20000;
}
static int can_send(const struct device*d,const struct can_frame*tx,int wait,callback cb,void*arg){
    assert(sched_lock==1 && d==&fake && wait==0 && !tx->flags && !replies.waiting);
    unsigned id=tx->id==0x7ff?tx->data[0]:tx->id;
    assert(id>=1 && id<=6);
    now+=230;
    cb(d,0,arg);
    replies.rx=(struct can_frame){.dlc=8};
    replies.waiting=true;
    uint8_t *p=replies.rx.data;
    if(tx->id!=0x7ff){
        assert(id==6 && tx->dlc==8);
        if(!memcmp(tx->data,(uint8_t[]){255,255,255,255,255,255,255},7)){
            if(tx->data[7]==0xfd) {
                disabled++;
                if(is("late")) assert(now-last_target<=5500);
                if(is("fd_missing")) {replies.waiting=false;return 0;}
                on=false;
            } else {
                assert(tx->data[7]==0xfc && !on && primes==enabled+1 && wrist_allowed());
                on=true;enabled++;
            }
        } else if(!on) {
            assert(wrist_allowed() && tx->data[4]==0 && tx->data[5]==0);primes++;
        } else {
            assert(wrist_allowed() && tx->data[4]!=0 && tx->data[5]!=0);
#ifdef M6_WRIST_RESPONSE
            assert(tx->data[4]==196 && tx->data[5]==16);
#endif
            targets++;last_target=now;
            if (!is("stuck")) motor_pos=((tx->data[0]*256+tx->data[1])/65535.f-0.5f)*25;
            if (is("spike") && jog) motor_pos=targets==140 ? 0.08f*WRIST_RAD : 0;
            if (is("drift") && jog) motor_pos=targets>110 ? 0.08f*WRIST_RAD : 0;
        }
    } else if(tx->dlc==4){
        assert(!tx->data[1] && tx->data[2]==0x33);
        memcpy(p,tx->data,4);
        uint32_t raw=0;requests++;
        switch(p[3]){
        case M6_DM_ESC: raw=id;break;
        case M6_DM_MASTER:break;
        case M6_DM_MODE:raw=DM_MIT;break;
        case M6_DM_TIMEOUT:raw=(is("reset") && on) || is("timeout0")?0:2000;break;
        case M6_DM_RATIO:raw=dm_float_bits(id<=3?40:10);break;
        case M6_DM_PMAX:raw=dm_float_bits(12.5f);break;
        case M6_DM_VMAX:raw=dm_float_bits(id<=3?10:30);break;
        case M6_DM_TMAX:raw=dm_float_bits(id<=3?28:10);break;
        case M6_DM_XOUT:case M6_DM_PM:
            if(is("late") && on && id==4){replies.waiting=false;return 0;}
            raw=dm_float_bits(id==6?motor_pos:0);
            if (id==6 && on && p[3]==M6_DM_PM && is("bad_pm"))
                raw=dm_float_bits(motor_pos+0.08f*WRIST_RAD);
            if (id==6 && on && p[3]==M6_DM_PM && is("late_pm")) now+=5000;
            break;
        default:assert(0);
        }
        memcpy(p+4,&raw,4);return 0;
    } else assert(tx->dlc==8 && tx->data[2]==0xcc);
    uint16_t pos=(uint16_t)(((id==6?motor_pos:0)+12.5f)/25*65535+0.5f);
    memcpy(p,(uint8_t[]){id|((on && id==6)?16:0),pos>>8,pos,128,8,0,27,27},8);
    // Only the MIT target acknowledgement has negative torque in this test.
    if (tx->id==6 && tx->data[4]!=255 && on) { p[5]=0xff; p[4]=0x07; }
    if(is("badframe") && on && targets==2) p[0]=0x12;
    if(is("other_on") && on && id==3) p[0]|=16;
    if(is("post") && disabled && id==3) p[0]|=16;
    return 0;
}
static void test_round(bool move){
    assert(!cmd(move?"wrist-prepare jog":"wrist-prepare hold"));
    assert(strstr(out,"\"phase\":\"ready\"") && stage==READY && !on);
    assert(!live.us);
    seq=0;token=lease.token;streamed=0;
    pulse();pumping=true;next_hold=now+20000;
    assert(begin_wrist && stage==STARTING);
    run_trial();pumping=false;
    assert(!cmd("wrist-result"));
    assert(!strstr(out,"\"live\""));
    if (is("normal") || is("stuck")) assert(streamed);
}
int main(int argc,char **argv){
    assert(argc==2);scenario=argv[1];arm_start();
    assert(!enabled && !disabled && !requests && !wrist_allowed() && wrist_inhibited());
    assert(cmd("wrist-trace 0")<0 && !requests && !published);
    assert(cmd("wrist-prepare jog")<0);
    assert(wrist_output(WRIST_ON,0,false,0,now+3000)<0);
    if(is("off")){
        assert(!cmd("wrist-check-off") && disabled==1 && !enabled && !primes && !targets);
        assert(strstr(out,"\"disabled\":true") && stage==LOCKED);return 0;
    }
    if(is("low") || is("timeout0")){
        if(is("low")) model.joints[0].parent_to_joint_zero.position[2]-=0.5f;
        assert(cmd("wrist-prepare hold")<0 && stage==LOCKED && !primes && !disabled);
        assert(strstr(out,is("low")?"low_tcp":"preflight"));return 0;
    }
    if(is("cancel_prepare")){
        assert(!cmd("wrist-prepare hold"));
        assert(!cmd("estop") && stage==LOCKED && !lease.token && !enabled);return 0;
    }
    test_round(false);
    if(is("normal") || is("stuck") || is("drift") || is("spike")){
        assert(stage==HELD && disabled==1 && enabled==1 && targets==60 && confirmed && !on);
        assert(published==60 && !cmd("wrist-trace 59"));
        assert(strstr(out,"\"trial\":\"hold\"") && strstr(out,"\"count\":60"));
        assert(cmd("wrist-trace 60")<0);
        assert(cmd("wrist-prepare hold")<0);
        test_round(true);
        assert(disabled==2 && enabled==2 && targets==220 && confirmed && !on);
        assert(stage==(is("normal")?DONE:FAULT));
        if (!is("normal")) assert(strstr(out,"response_unresolved"));
        if (is("drift") || is("spike")) {
            assert(peak>0.06f && published==160 && cmd("wrist-prepare jog")<0);
            return 0;
        }
        puts(out);
        int nr=requests;
        assert(published==160);
        for (unsigned n=0;n<160;n++) {
            char query[32];
            snprintf(query,sizeof(query),"wrist-trace %u",n);
            assert(!cmd(query) && strstr(out,"\"source\":\"wrist_trace\""));
            puts(out);
            assert(strstr(out,"\"actuation\":false") && strstr(out,"\"trial\":\"jog\""));
            assert(strstr(out,"\"count\":160") && strstr(out,"\"torque_nm\":-"));
            assert(!n || samples[n].us>samples[n-1].us);
            assert(samples[n].us>=n*5000 && samples[n].us<(n+1)*5000);
        }
        assert(samples[80].code>samples[0].code);
        assert((samples[80].xout==0)==is("stuck"));
        assert((samples[80].mit==samples[0].mit)==is("stuck"));
        assert(cmd("wrist-trace -1")<0 && cmd("wrist-trace 160")<0);
        assert(cmd("wrist-trace 00")<0 && cmd("wrist-trace 1 ")<0);
        assert(cmd("wrist-trace ")<0 && cmd("wrist-trace 99999999999999")<0);
        assert(wrist_command(&tty,"wrist-trace 0",false,&bare)<0);
        assert(requests==nr && targets==220 && disabled==2 && enabled==2 && !on);
        assert(cmd("wrist-prepare jog")<0);
        return 0;
    }
    assert(stage==FAULT && !lease.token && !wrist_allowed());
    if(is("expired")) assert(!enabled && !disabled && !primes && !targets);
    else assert(enabled==1 && disabled==1 && (targets<60 || is("fd_missing") || is("post")));
    if(is("reset")) assert(!targets);
    if(is("late_pm") || is("bad_pm")) assert(targets==1 && confirmed && !on && !published);
    if(is("fd_missing") || is("post")){
        assert(!confirmed && !wrist_inhibited() && cmd("state")<0);
        assert(!published && cmd("wrist-trace 0")<0);
    }
    return 0;
}
"""


class TestWrist(unittest.TestCase):
    def test_transport_and_worker(self):
        self.run_transport(False)

    def test_response_and_worker(self):
        self.run_transport(True)

    def run_transport(self, response):
        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            for name in (
                "soc.h",
                "zephyr/drivers/can.h",
                "zephyr/kernel.h",
                "zephyr/random/random.h",
                "zephyr/shell/shell.h",
            ):
                (d / name).parent.mkdir(parents=True, exist_ok=True)
                (d / name).touch()
            (d / "trial.c").write_text(CODE)
            subprocess.run(
                [
                    "cc",
                    "-std=c11",
                    *(["-DM6_WRIST_RESPONSE=1"] if response else []),
                    "-Wall",
                    "-Werror",
                    "-I" + tmp,
                    "-Ifirmware/src",
                    "-Icore",
                    "-Imotor",
                    "-I../../VectorSpin/src",
                    "-I../../digital_twin/c_kinematics/include",
                    str(d / "trial.c"),
                    "motor/wrist_guard.c",
                    "-Lbuild",
                    "-lm6",
                    "-Lbuild/motor",
                    "-lm6_motor",
                    "-lm",
                    "-Wl,-rpath," + str(root / "build"),
                    "-o",
                    str(d / "trial"),
                ],
                check=True,
                cwd=root,
            )
            for s in (
                "low",
                "off",
                "timeout0",
                "cancel_prepare",
                "normal",
                "expired",
                "lost",
                "release",
                "wrong",
                "inspect",
                "trace_busy",
                "late",
                "badframe",
                "reset",
                "other_on",
                "stuck",
                "fd_missing",
                "post",
                *(("drift", "spike", "late_pm", "bad_pm") if response else ()),
            ):
                with self.subTest(s=s):
                    output = subprocess.check_output([d / "trial", s], cwd=d, timeout=4, text=True)
                    if s in ("normal", "stuck"):
                        lines = output.splitlines()
                        result, *rows = [json.loads(line) for line in lines
                                         if not line.startswith("LIVE ")]
                        snapshots = [json.loads(line[5:]) for line in lines
                                     if line.startswith("LIVE ")]
                        self.assertEqual({r["trial"] for r in snapshots}, {"hold", "jog"})
                        raw = {r["t_us"]: r for r in rows}
                        observed = []
                        for row in snapshots:
                            self.assertEqual(row["phase"], "active")
                            self.assertGreater(row["seq"], 0)
                            if row["trial"] == "jog":
                                sample = row["live"]
                                observed.append(wrist_feed.decode(sample, "jog",
                                    observed[-1]["ms"] if observed else 0))
                                point = raw[sample["us"]]
                                self.assertAlmostEqual(sample["xout_udeg"]/1e6,
                                    (point["xout_rad"]-point["xout0_rad"])*180/3.14159265, places=5)
                                self.assertAlmostEqual(sample["target_udeg"]/1e6,
                                    (point["target_code"]*25/65535-12.5-point["pm0_rad"])*180/3.14159265, places=4)
                        report = dict(trace=rows, wrist_result=result)
                        trace = wrist_feed.full_trace(report, "jog", result, observed)
                        self.assertEqual(len(trace), 160)
                        with self.assertRaises(ValueError):
                            wrist_feed.full_trace(report, "jog", result,
                                [dict(observed[0], xout_deg=0.70)])
                        with self.assertRaises(ValueError):
                            wrist_feed.full_trace(report, "jog", dict(result, phase="stopping"), observed)
                        self.assertEqual(len(rows), 160)
                        for row in rows:
                            self.assertEqual("pm_rad" in row, response)
                            if response:
                                self.assertEqual(row["pm_rad"], row["xout_rad"])
                        # Feed actual firmware JSON through the offline host decoder.
                        usb = Mock()
                        usb.port.in_waiting = 0
                        usb.command.side_effect = rows
                        records = []
                        for _ in rows:
                            records.append(wrist_trace.read_sample(usb, result, records))
                        peaks = wrist_trace.signed_peaks(records)
                        self.assertGreater(peaks["target_from_pm0"]["positive"], 0.12)
                        self.assertAlmostEqual(peaks["xout_from_xout0"]["positive"],
                                               result["peak_deg"], places=4)
                        self.assertEqual(peaks["mit_from_pm0"]["positive"] < 0.06, s == "stuck")
