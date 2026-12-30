"""Exercise the H723 app entry and shell with no board or site provider."""

import json
from pathlib import Path
import subprocess
import tempfile
import unittest


from m6 import ROOT


HARNESS = r"""
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "joint_app.h"
#define CONFIG_SHELL_CMD_BUFF_SIZE 256
#define SHELL_CMD_ARG_REGISTER(...)
#define BUILD_ASSERT(c) _Static_assert(c, "config")
#define IS_ENABLED(x) 0
#define ARG_UNUSED(x) ((void)(x))
#define __weak __attribute__((weak))
#define K_THREAD_DEFINE(name,size,func,...) static void (*name)(void*,void*,void*)=func
#define k_thread_start(t) t(NULL,NULL,NULL)
#define shell_print(sh, ...) ((void)(sh),printf(__VA_ARGS__))
struct shell {struct {size_t cmd_buff_len;} *ctx;};
typedef int atomic_t, atomic_val_t;
#define atomic_set(p,v) (*(p)=(v))
#define atomic_get(p) (*(p))
#define atomic_inc(p) ((*(p))++)
#define arch_nop() ((void)0)
#define k_msleep(ms) ((void)(ms))
#include "joint_app.c"
bool m6_joint_config_init(const kin_model_t *m) {return m!=NULL;}
bool m6_joint_config_limit(unsigned i,float *lo,float *hi) {
    if (i>=6) return false;
    *lo=(i==5 ? -110.f : -180.f)*RAD_PER_DEG;
    *hi=180.f*RAD_PER_DEG;
    return true;
}

/* Exercise the actual input driver. Only the Zephyr GPIO and IRQ are fake. */
static int aux;
static bool irq_failure, edge_on_read, cold_drives;
typedef unsigned gpio_port_pins_t;
struct device;
struct gpio_dt_spec { unsigned pin; };
struct gpio_callback {
    void (*fn)(const struct device *, struct gpio_callback *, gpio_port_pins_t);
};
#define GPIO_DT_SPEC_GET(node,prop) {2}
#define BIT(n) (1U<<(n))
#define gpio_is_ready_dt(spec) true
#define gpio_pin_configure_dt(spec,mode) 0
#define gpio_init_callback(cb,f,mask) (assert((mask)==4), (cb)->fn=(f))
#define gpio_add_callback_dt(spec,cb) 0
#define gpio_pin_interrupt_configure_dt(spec,mode) (irq_failure ? -EIO : 0)
#define gpio_pin_get_dt(spec) aux
#define k_cycle_get_64() 123456ULL
#define k_cyc_to_us_floor64(cycles) (cycles)
#define irq_lock() 0
#define irq_unlock(key) ((void)(key))
#include "stop_input.c"
static void edge(void) { callback.fn(NULL,&callback,BIT(pin.pin)); }
static int reads, fail_scans, reopen_calls;
static bool pending, tx_timeout, tx_failure, bus_off, offline_stuck;
static bool alarm, off_path, outside, changed;
m6_monitor_error m6_monitor_last_error(void) {
    if(pending && reopen_calls) return (m6_monitor_error){"can_pending",3,0};
    if(offline_stuck || (bus_off && reads <= fail_scans))
        return (m6_monitor_error){"can_bus_off",3,0};
    if(tx_failure && reads <= fail_scans)
        return (m6_monitor_error){"can_tx_error",3,0};
    if(fail_scans && reads <= fail_scans)
        return (m6_monitor_error){tx_timeout ? "can_tx_timeout" : "can_rx_timeout",3,0};
    return (m6_monitor_error){"drive",5,9};
}
bool m6_can_clear_errors(void) { return false; }  /* Persistent drive alarm in this fixture. */
bool m6_monitor_reopen(void) { ++reopen_calls; return !pending && !offline_stuck; }
bool m6_can_monitor(m6_cycle_input *out) {
    assert(state==LOCAL || state==MONITOR);
    ++reads;
    if (edge_on_read) { edge(); edge_on_read=false; }
    if (alarm || reads <= fail_scans) return false;
    const float q[6]={-92.91f,38.01f,59.95f,2.82f,63.57f,-89.29f};
    const float parked[6]={-92.66f,-1.98f,11.05f,20.62f,-8.05f,-104.2896f};
    for(int i=0;i<6;i++) {
        out->joint[i].output_rad=(off_path ? parked[i] : q[i])*RAD_PER_DEG;
        out->joint[i].axis.timeout_ticks=cold_drives ? 0 : 2000;
    }
    if (outside) out->joint[2].output_rad=121.f*RAD_PER_DEG;
    if (changed) out->joint[5].output_rad+=2.f*RAD_PER_DEG;
    out->now_us=123456+100000*(reads-1);
    return true;
}
static uint64_t now_us;
static unsigned probes;
static bool audit_edge, audit_loss, audit_motion;
uint64_t m6_can_now_us(void) { return ++now_us; }
bool m6_monitor_timing_cycle(m6_cycle_input *out, unsigned n) {
    assert(state==MONITOR && out==&in && n==probes++);
    if (audit_edge && n==4) edge();
    if (audit_loss && n==5) return false;
    if (audit_motion && n==8) out->joint[1].output_rad+=.01f;
    out->joint[4].sample.motor.velocity=n==110 ? .05128f : -.03663f;
    out->joint[4].output_rad=(63.57f+(n==110?.012f:0))*RAD_PER_DEG;
    out->joint[4].sample.motor.torque=n==110?-.035f:.003f;
    out->joint[4].sample.motor.motor_temperature=n==110?29:23;
    out->joint[4].sample.motor.mos_temperature=25;
    out->joint[1].sample.motor.velocity=n==115 ? .01221f : .00244f;
    now_us += n==46 ? 4999 : 4500;
    return true;
}
bool m6_joint_run(m6_session *s, const m6_joint_job *j, void (*wait)(uint64_t)) {
    (void)s; (void)j; (void)wait; abort();
}
int main(int argc, char **argv) {
    assert(argc==2);
    struct shell sh={0};
    sh.ctx=calloc(1,sizeof(*sh.ctx));
    sh.ctx->cmd_buff_len=strlen(argv[1])+3;
    if (!strcmp(argv[1],"cable")) {
        float q[6]={-92.61f, -1.98f, 11.02f, 20.64f, -8.07f, -104.2896f};
        for (int j=0; j<6; ++j) q[j]*=RAD_PER_DEG;
        assert(!stage_plan(q, m6_wrist_duration_ms(q,stage_deg), false));
        assert(m6_config_inside(5, 172.f*RAD_PER_DEG, 0));
        assert(m6_config_inside(5, -110.f*RAD_PER_DEG, 0));
        assert(!m6_config_inside(5, -110.1f*RAD_PER_DEG, 0));
        assert(!m6_config_inside(5, NAN, 0));
        assert(!m6_config_inside(5, -109.f*RAD_PER_DEG, 2*RAD_PER_DEG));
        m6_path p={.n=2};
        float pad[6]={0};
        assert(m6_config_path_inside(&p,pad));
        p.q[1][5]=-111.f*RAD_PER_DEG;
        assert(!m6_config_path_inside(&p,pad));
        q[5]=p.q[1][5];
        assert(!strcmp(stage_plan(q,m6_wrist_duration_ms(q,stage_deg),false),"joint_limit"));
        free(sh.ctx);
        return 0;
    }
    bool recovery=!strcmp(argv[1],"recovery"), stuck=!strcmp(argv[1],"stuck");
    alarm=recovery||stuck;
    off_path=!strcmp(argv[1],"parked");
    outside=!strcmp(argv[1],"outside");
    pending=!strcmp(argv[1],"pending");
    tx_timeout=!strcmp(argv[1],"late_tx");
    tx_failure=!strcmp(argv[1],"tx_failure");
    bus_off=!strcmp(argv[1],"bus_off");
    offline_stuck=!strcmp(argv[1],"offline_stuck");
    if (pending || tx_timeout || tx_failure || bus_off || offline_stuck || !strcmp(argv[1],"late_rx") ||
        !strcmp(argv[1],"lost") || !strcmp(argv[1],"late_alarm")) {
        fail_scans=!strcmp(argv[1],"lost") ? 10 : 2;
        alarm=!strcmp(argv[1],"late_alarm");
        arm_start();
        assert(state==MONITOR && session.phase==M6_SESSION_LOCKED);
        assert(reads==(pending || offline_stuck ? 1 : fail_scans==10 ? 5 : 3));
        assert(reopen_calls==(pending ? 1 : offline_stuck || fail_scans==10 ? 4 : 2));
        assert(boot_retries==(unsigned)reopen_calls);
        assert(boot_first_error.axis==3);
        if(pending || offline_stuck || fail_scans==10 || alarm) {
            assert(!boot_review.stamp && latch.reason && !watchdog_ok_mask);
        } else {
            assert(boot_review.stamp==323456 && !latch.reason && watchdog_ok_mask==63);
        }
        argv[1]="info";
        status(&sh,argc,argv);
        free(sh.ctx);
        return 0;
    }
    irq_failure=!strcmp(argv[1],"irq_failure");
    arm_start();
    assert(!reopen_calls && !boot_retries);
    assert(state==MONITOR && session.phase==M6_SESSION_LOCKED && reads==1);
    assert((latch.reason!=NULL)==alarm);
    assert(m6_aux_stopped() && m6_aux_events()==1);
    if (!strncmp(argv[1],"audit_",6)) {
        #define AUD(cmd) status(&sh,2,(char*[]){"m6",cmd})
        audit_edge=!strcmp(argv[1],"audit_edge");
        audit_loss=!strcmp(argv[1],"audit_loss");
        audit_motion=!strcmp(argv[1],"audit_motion");
        cold_drives=!strcmp(argv[1],"audit_reset");
        if (audit_edge || audit_loss || audit_motion || cold_drives) {
            assert(AUD("home-audit")<0 && !audit.token);
            assert(probes==(audit_edge?5:audit_loss?6:audit_motion?9:0));
            if (audit_loss) assert(latch.reason && !watchdog_ok_mask);
        } else {
            assert(!AUD("home-audit") && audit.token && probes==20);
            char cmd[48];
            snprintf(cmd,sizeof(cmd),"audit-next %llu",(unsigned long long)audit.token);
            if (!strcmp(argv[1],"audit_stale")) {
                now_us+=150000;
                assert(AUD(cmd)<0 && !audit.token && probes==20);
            } else if (!strcmp(argv[1],"audit_cancel")) {
                assert(!AUD("desk-stop") && !audit.token);
                assert(AUD(cmd)<0 && !audit.token && probes==20);
                assert(AUD("home-audit")<0 && !audit.token && probes==20);
            } else {
                assert(!AUD(cmd) && audit.token && probes==40);
                assert(AUD(cmd)<0 && !audit.token && probes==40);
            }
        }
        assert(!dry.last && m6_aux_stopped() && state==MONITOR);
        assert(session.phase==M6_SESSION_LOCKED);
        free(sh.ctx);
        return 0;
    }
    if (irq_failure) {
        assert(m6_aux_level()<0 && !m6_aux_ack(1));
        free(sh.ctx);
        return 0;
    }
    if (!strcmp(argv[1],"power_cut")) {
        #define QUERY(cmd) status(&sh,2,(char*[]){"m6",cmd})
        assert(!QUERY("ack-fault") && !desk_stopped());
        for (int i=0;i<19;++i) edge();
        assert(!aux && desk_stopped() && m6_aux_events()==20);
        assert(!m6_aux_ack(1) && QUERY("dry-home")<0);
        fail_scans=reads+1;
        assert(QUERY("inspect")<0 && !watchdog_ok_mask);
        assert(!QUERY("info") && QUERY("inspect")<0 && reads==fail_scans);
        assert(!reopen_calls && desk_stopped());
        fail_scans=reads+1;
        tx_timeout=true;
        assert(QUERY("probe-drives")<0 && reads==fail_scans);
        cold_drives=true;
        assert(!QUERY("probe-drives") && reads==fail_scans+1);
        assert(!QUERY("info") && desk_stopped() && !dry.last);
        assert(!watchdog_ok_mask && !strcmp(latch.reason,"can_rx_timeout"));
        assert(QUERY("inspect")<0 && reads==fail_scans+1);
        cold_drives=false;
        /* Power restored, but another short opening during the two scans
         * must invalidate the pending acknowledgement. */
        edge_on_read=true;
        assert(QUERY("ack-fault")<0 && desk_stopped() && m6_aux_events()==21);
        assert(!QUERY("ack-fault") && !desk_stopped() && !dry.last);
        assert(!latch.reason && state==MONITOR && session.phase==M6_SESSION_LOCKED);
        assert(!QUERY("info"));
        free(sh.ctx);
        return 0;
    }
    if (!strcmp(argv[1],"desk") || !strcmp(argv[1],"contact"))
        assert(m6_aux_ack(1));
    if(off_path || outside) argv[1]="home-boot";
    changed=true;
    if (!strcmp(argv[1],"contact")) {
        #define CMD(cmd) status(&sh,2,(char*[]){"m6",cmd})
        now_us=223455;
        assert(!CMD("dry-home") && dry.last);
        aux=1; edge();
        assert(m6_aux_diagnostics().high==1 && m6_aux_diagnostics().low==0);
        assert(desk_stopped() && CMD("dry-next 223456")<0 && !dry.last);
        assert(CMD("ack-fault")<0 && desk_stopped());
        aux=0;
        assert(CMD("dry-home")<0 && desk_stopped());
        assert(!CMD("ack-fault") && !desk_stopped());
        assert(CMD("dry-next 223456")<0);
        aux=-1;
        assert(CMD("ack-fault")<0 && desk_stopped());
        aux=0;
        assert(desk_stopped() && m6_aux_events()==3 && !m6_aux_ack(2));
        assert(!CMD("ack-fault") && !desk_stopped());
        aux=1; /* High level seen by polling, even without an interrupt. */
        assert(desk_stopped() && m6_aux_events()==4);
        aux=0;
        assert(desk_stopped() && !m6_aux_ack(3));
        assert(session.phase==M6_SESSION_LOCKED && state==MONITOR);
        free(sh.ctx);
        return 0;
    }
    if (!strcmp(argv[1],"desk")) {
        char next[48];
        #define DRY(cmd) status(&sh,2,(char*[]){"m6",cmd})
        #define NEXT() snprintf(next,sizeof(next),"dry-next %llu",(unsigned long long)dry.last)
        now_us=223455;
        assert(!DRY("dry-home") && dry.last==223456);
        NEXT();
        assert(!DRY(next) && dry.last==323456);
        assert(DRY(next)<0 && !dry.last); /* duplicate */
        now_us=423455;
        assert(!DRY("dry-home"));
        NEXT();
        now_us=dry.last+149999;
        assert(DRY(next)<0 && !dry.last);
        assert(DRY(next)<0);
        assert(!DRY("dry-home"));
        NEXT();
        assert(!DRY("dry-release") && !dry.last);
        assert(DRY(next)<0);
        assert(!DRY("dry-home"));
        NEXT();
        assert(!DRY("desk-stop") && desk_stopped() && !dry.last);
        assert(DRY(next)<0 && DRY("dry-home")<0);
        assert(!DRY("ack-fault") && !desk_stopped() && !dry.last);
        assert(DRY(next)<0);
        now_us=123455+100000*reads;
        assert(!DRY("dry-home"));
        NEXT();
        changed=false;
        assert(DRY(next)<0 && !dry.last);
        assert(!DRY("dry-home"));
        NEXT();
        assert(!DRY("inspect") && !dry.last && DRY(next)<0);
        assert(!DRY("dry-home"));
        NEXT();
        alarm=true;
        assert(DRY(next)<0 && latch.reason && !dry.last);
        assert(state==MONITOR && session.phase==M6_SESSION_LOCKED);
        free(sh.ctx);
        return 0;
    }
    if (!strcmp(argv[1],"window")) {
        unsigned ms=999;
        assert(watchdog_ok_mask==63);
        for (int i=0; i<=12; ++i) {
            in.now_us=123456+250000*i;
            assert(!strcmp(observe_stop(&ms), i==12 ? "observed_still" : "sampling"));
            assert(ms==(unsigned)(i*250));
        }
        in.now_us+=500001;
        assert(!strcmp(observe_stop(&ms),"sample_gap") && !ms);
        in.now_us+=250000;
        assert(!strcmp(observe_stop(&ms),"sampling") && !ms);
        assert(!strcmp(observe_stop(&ms),"sample_gap") && !ms);
        for (int i=0; i<6; ++i) {
            in.now_us+=250000;
            assert(!strcmp(observe_stop(&ms),"sampling") && !ms);
            in.now_us+=250000;
            in.joint[i].output_rad+=.12f*RAD_PER_DEG;
            assert(!strcmp(observe_stop(&ms),"moving") && !ms);
            in.now_us+=250000;
            in.joint[i].sample.motor.velocity=-.06f;
            assert(!strcmp(observe_stop(&ms),"moving") && !ms);
            in.joint[i].sample.motor.velocity=0;
            in.now_us+=250000;
            watchdog_ok_mask=63U^(1U<<i);
            assert(!strcmp(observe_stop(&ms),"watchdog_mismatch") && !ms);
            watchdog_ok_mask=63;
        }
        in.now_us+=250000;
        assert(!strcmp(observe_stop(&ms),"sampling") && !ms);
        alarm=true;
        assert(!disabled_scan() && !quiet.last);
        assert(state==MONITOR && session.phase==M6_SESSION_LOCKED);
        free(sh.ctx);
        return 0;
    }
    if (alarm) {
        alarm=stuck;
        argv[1]="ack-fault";
    }
    status(&sh,argc,argv);
    assert(reads==1+(!strcmp(argv[1],"inspect"))+(!strcmp(argv[1],"ack-fault"))*(stuck?1:2)
           +2*(!strcmp(argv[1],"timing"))+(!strcmp(argv[1],"home-preview")));
    assert(probes==(!strcmp(argv[1],"timing")?120:0));
    assert(state==MONITOR && session.phase==M6_SESSION_LOCKED);
    assert((latch.reason!=NULL)==stuck);
    free(sh.ctx);
}
"""


class JointAppTests(unittest.TestCase):
    def test_no_site_never_dispatches(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            for name in ("kernel.h", "shell/shell.h", "sys/atomic.h", "drivers/gpio.h"):
                header = d / "zephyr" / name
                header.parent.mkdir(parents=True, exist_ok=True)
                header.touch()
            (d / "app.c").write_text(HARNESS)
            exe = d / "app"
            subprocess.run(
                [
                    "cc",
                    "-std=c11",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-I" + tmp,
                    "-Ifirmware/src",
                    "-Icore",
                    "-Imotor",
                    "-I../../VectorSpin/src",
                    "-I../../digital_twin/c_kinematics/include",
                    str(d / "app.c"),
                    "-Lbuild",
                    "-lm6_six_axis",
                    "-lm6",
                    "-lm",
                    "-Wl,-rpath," + str(ROOT / "build"),
                    "-o",
                    str(exe),
                ],
                cwd=ROOT,
                check=True,
                timeout=15,
            )
            subprocess.run([exe, "window"], check=True, timeout=5)
            subprocess.run([exe, "irq_failure"], check=True, timeout=5)
            for case, reason in {
                "audit_edge": "audit_stop",
                "audit_loss": "drive",
                "audit_motion": "moving",
                "audit_stale": "audit_sequence",
                "audit_cancel": "audit_stop",
                "audit_reset": "watchdog_mismatch",
                "audit_replay": "audit_sequence",
            }.items():
                with self.subTest(case=case):
                    raw = subprocess.check_output([exe, case], timeout=5).decode()
                    frames = []
                    while raw:
                        row, offset = json.JSONDecoder().raw_decode(raw)
                        frames.append(row)
                        raw = raw[offset:]
                    self.assertEqual(frames[-1]["error"], reason)
                    self.assertFalse(
                        any(
                            r.get("actuation") or r.get("motion_permitted")
                            for r in frames
                        )
                    )
                    if case == "audit_replay":
                        self.assertEqual([r["next"] for r in frames[:-1]], [20, 40])
                        self.assertEqual(frames[0]["kind"], "home-audit")
                        self.assertEqual(frames[0]["q_deg"], frames[0]["origin_deg"])
                        self.assertTrue(any(frames[0]["gravity_nm"]))
                        self.assertLess(len(json.dumps(frames[0])), 1024)
            subprocess.check_output([exe, "contact"], timeout=5)
            raw = subprocess.check_output([exe, "power_cut"], timeout=5).decode()
            samples = []
            while raw:
                sample, offset = json.JSONDecoder().raw_decode(raw)
                samples.append(sample)
                raw = raw[offset:]
            lost, restored = samples[3], samples[-1]
            self.assertEqual((lost["reason"], lost["axis"]), ("can_rx_timeout", 3))
            self.assertEqual(lost["observed_disabled_mask"], 0)
            self.assertEqual(lost["watchdog_ok_mask"], 0)
            self.assertTrue(lost["aux_latched"])
            self.assertEqual(lost["aux_irq"], 19)
            self.assertEqual(lost["irq_low"], 19)
            self.assertEqual(lost["irq_high"], 0)
            self.assertEqual(lost["last_irq_us"], 123456)
            self.assertEqual(samples[5]["error"], "can_tx_timeout")
            self.assertEqual(samples[6]["timeout_ticks"], [0] * 6)
            self.assertEqual(samples[6]["observed_disabled_mask"], 63)
            self.assertEqual(samples[6]["fault"], 1)
            self.assertEqual(samples[7], lost)
            self.assertEqual(samples[8]["error"], "can_rx_timeout")
            self.assertEqual(samples[9]["error"], "aux_stop")
            self.assertFalse(restored["aux_latched"] or restored["fault"])
            self.assertEqual(restored["observed_disabled_mask"], 63)
            self.assertFalse(
                any(r.get("actuation") or r.get("motion_permitted") for r in samples)
            )
            raw = subprocess.check_output([exe, "desk"], timeout=6).decode()
            frames = []
            while raw:
                frame, offset = json.JSONDecoder().raw_decode(raw)
                frames.append(frame)
                raw = raw[offset:]
            self.assertEqual(frames[0]["elapsed_ms"], 0)
            self.assertEqual(frames[1]["elapsed_ms"], 100)
            self.assertEqual(frames[2]["error"], "dry_sequence")
            self.assertEqual(frames[4]["error"], "dry_timeout")
            self.assertIn("moving", [r.get("error") for r in frames])
            self.assertEqual(frames[-1]["error"], "drive")
            self.assertFalse(
                any(r.get("actuation") or r.get("motion_permitted") for r in frames)
            )
            subprocess.run([exe, "cable"], check=True, timeout=5)
            for case, retries, error in (
                ("late_tx", 2, "none"),
                ("tx_failure", 2, "none"),
                ("bus_off", 2, "none"),
                ("offline_stuck", 4, "can_bus_off"),
                ("late_rx", 2, "none"),
                ("lost", 4, "can_rx_timeout"),
                ("pending", 1, "can_pending"),
                ("late_alarm", 2, "drive"),
            ):
                with self.subTest(case=case):
                    info = json.loads(subprocess.check_output([exe, case], timeout=5))
                    self.assertEqual(info["boot_retries"], retries)
                    self.assertEqual(info["boot_first_axis"], 3)
                    self.assertEqual(
                        info["boot_first_error"],
                        {"late_tx": "can_tx_timeout", "tx_failure": "can_tx_error",
                         "bus_off": "can_bus_off", "offline_stuck": "can_bus_off"}.get(
                             case, "can_rx_timeout"),
                    )
                    self.assertEqual(info["reason"], error)
                    self.assertEqual(info["fault"], int(error != "none"))
                    self.assertEqual(
                        info["observed_disabled_mask"], 63 if error == "none" else 0
                    )
                    self.assertFalse(info["motion_permitted"] or info["local_job"])
            for command in (
                "info",
                "ack-fault",
                "recovery",
                "stuck",
                "ack-fault extra",
                "inspect",
                "inspect extra",
                "probe-drives",
                "probe-drives extra",
                "home-audit extra",
                "home-boot",
                "parked",
                "outside",
                "home-preview",
                "home-boot extra",
                "home-preview 1",
                "timing",
                "timing extra",
                "info extra",
                "enable",
                "arm",
                "step J6 +",
                "movej 0 0 0 0 0 0",
                "info" + " " * 256,
            ):
                with self.subTest(command=command):
                    reply = json.loads(
                        subprocess.check_output([exe, command], timeout=5)
                    )
                    if command == "info":
                        self.assertEqual(reply["state"], "monitor")
                        self.assertNotIn("motion_blocker", reply)
                        self.assertEqual(reply["stop_feedback"], "encoder")
                        self.assertEqual(reply["stop_window_ms"], 3000)
                        self.assertEqual(reply["max_gap_ms"], 500)
                        self.assertFalse(reply["power_feedback"])
                        self.assertTrue(reply["aux_latched"])
                        self.assertTrue(reply["drive_probe"])
                        self.assertTrue(reply["home_audit"])
                        self.assertEqual(reply["aux_irq"], 0)
                        self.assertLess(len(json.dumps(reply)), 1024)
                        self.assertFalse(reply["motion_permitted"])
                        self.assertEqual(reply["fault"], 0)
                        self.assertEqual(reply["boot_retries"], 0)
                        self.assertEqual(reply["boot_first_error"], "none")
                        self.assertFalse(reply["usb_motion"])
                        self.assertEqual(reply["observed_disabled_mask"], 63)
                    elif command == "probe-drives":
                        self.assertEqual(reply["error"], "no_can_timeout")
                        self.assertFalse(reply["ok"] or reply["actuation"])
                    elif command in ("ack-fault", "recovery"):
                        self.assertEqual(reply["cleared"], command == "recovery")
                        self.assertEqual(reply["fault"], 0)
                        self.assertFalse(
                            reply["motion_permitted"] or reply["actuation"]
                        )
                    elif command == "stuck":
                        self.assertFalse(reply["ok"])
                        self.assertEqual(
                            (reply["error"], reply["axis"], reply["drive_state"]),
                            ("drive", 5, 9),
                        )
                    elif command == "outside":
                        self.assertFalse(reply["ok"])
                        self.assertEqual(reply["error"], "limits_or_duration")
                        self.assertFalse(
                            reply["actuation"] or reply["motion_permitted"]
                        )
                    elif command in ("home-boot", "parked", "home-preview"):
                        from approach import SYNC_STAGE as STAGE

                        self.assertTrue(reply["ok"], reply)
                        self.assertEqual(reply["kind"], "MOVEJ")
                        self.assertFalse(
                            reply["actuation"] or reply["motion_permitted"]
                        )
                        current = command == "home-preview"
                        self.assertEqual(reply["source"], "live" if current else "boot")
                        self.assertEqual(
                            reply["sample_us"], 223456 if current else 123456
                        )
                        self.assertEqual(reply["period_ms"], 5)
                        self.assertEqual(
                            reply["samples"], 1 + reply["duration_ms"] // 5
                        )
                        self.assertAlmostEqual(
                            reply["q_deg"][5],
                            -104.2896 if command == "parked" else -89.29 + 2 * current,
                            places=4,
                        )
                        for start, mid, end, target in zip(
                            reply["q_deg"],
                            reply["mid_deg"],
                            reply["end_deg"],
                            STAGE,
                            strict=True,
                        ):
                            self.assertAlmostEqual(end, target, places=4)
                            self.assertAlmostEqual(mid, (start + end) / 2, delta=0.02)
                    elif command == "timing":
                        self.assertTrue(reply["status_only_proxy"])
                        self.assertFalse(
                            reply["actuation"] or reply["motion_permitted"]
                        )
                        self.assertEqual(reply["cycles"], 120)
                        self.assertEqual(reply["max_us"], 5000)
                        self.assertEqual(reply["overruns"], 1)
                        self.assertEqual(reply["over_0_01"], 120)
                        self.assertEqual(reply["over_preview"], 2)
                        self.assertEqual(reply["longest_preview_run"], 110)
                        self.assertEqual(reply["axis_over_0_01"], [0, 1, 0, 0, 120, 0])
                        self.assertEqual(reply["axis_over_preview"], [0, 1, 0, 0, 1, 0])
                        self.assertEqual(reply["peak_cycle"], [0, 116, 0, 0, 111, 0])
                        self.assertEqual(reply["max_temp_c"][4], 29)
                        self.assertAlmostEqual(reply["max_abs_nm"][4], 0.035, places=5)
                        self.assertAlmostEqual(
                            reply["peak_raw_rad_s"][4], 0.05128, places=5
                        )
                        for name in ("span_deg", "peak_step_deg"):
                            self.assertAlmostEqual(reply[name][4], 0.012, places=4)
                        self.assertLess(len(json.dumps(reply)), 1024)
                    elif command == "inspect":
                        from approach import SYNC_STAGE as STAGE, STATION

                        self.assertTrue(reply["wrist_first_path_ok"])
                        self.assertEqual(reply["duration_ms"], 34300)
                        self.assertEqual(reply["motion_timeout_ms"], 51450)
                        self.assertEqual(reply["timeout_ticks"], [2000] * 6)
                        self.assertEqual(reply["stop_state"], "sampling")
                        self.assertEqual(reply["quiet_ms"], 0)
                        self.assertFalse(reply["actuation"])
                        self.assertFalse(reply["motion_permitted"])
                        self.assertEqual(reply["observed_disabled_mask"], 63)
                        self.assertEqual(reply["zone_revision"], STATION)
                        self.assertEqual(len(reply["gravity_model_nm"]), 6)
                        for q, ref in zip(reply["stage_deg"], STAGE, strict=True):
                            self.assertAlmostEqual(q, ref, places=4)
                    else:
                        self.assertEqual(reply, {"ok": False, "error": "info_only"})
