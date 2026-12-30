"""Exercise the H723 transport using a host-only CAN queue and cycle clock."""

from pathlib import Path
import subprocess
import tempfile
import unittest


HARNESS = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#define M6_DESK_POS_VEL 1
#include "h723_can.h"

#define BUILD_ASSERT(c) _Static_assert((c), #c)
#define ARG_UNUSED(x) ((void)(x))
#define CONFIG_TIMER_HAS_64BIT_CYCLE_COUNTER 1
#define CONFIG_CAN_SHELL 0
#define CONFIG_MCU_OTA_CAN 0
#define CONFIG_MCU_COMM_TRANSPORT_CAN 0
#define IS_ENABLED(x) (x)
#define DT_NODELABEL(n) n
#define DT_PROP(node,prop) 1000000
#define DEVICE_DT_GET(node) (&node)
#define CAN_STD_ID_MASK 0x7ff
#define K_NO_WAIT 0
#define k_cyc_to_us_floor64(cycles) (cycles)

static const struct device { int tag; } fdcan2 = {2};
static struct { uint32_t TXBRP, TXBCR; } registers;
#define FDCAN2 (&registers)
struct can_frame { uint32_t id; uint8_t dlc, flags, data[8]; };
struct can_filter { uint32_t id, mask; uint8_t flags; };
struct k_msgq { struct can_frame frame; unsigned count; };
struct k_sem { unsigned count; };
#define CAN_MSGQ_DEFINE(name,n) static struct k_msgq name
#define K_SEM_DEFINE(name,initial,limit) static struct k_sem name = {initial}

static const char *scenario;
static bool is_case(const char *s) { return !strcmp(scenario,s); }
static unsigned filters, starts, stops, sends, tx_acks, received;
static unsigned recovery_waits;
enum can_state { CAN_STATE_STOPPED, CAN_STATE_BUS_OFF, CAN_STATE_ERROR_ACTIVE };
static int can_get_state(const struct device *d, enum can_state *state, void *cnt) {
    assert(d == &fdcan2 && !cnt && starts == stops+1);
    *state = (is_case("monitor_bus_off_stuck") ||
              (is_case("monitor_bus_off") && recovery_waits < 2))
             ? CAN_STATE_BUS_OFF : CAN_STATE_ERROR_ACTIVE;
    return 0;
}
static void k_msleep(int ms) {
    assert(ms == 1 && ++recovery_waits <= 10);
}
static uint64_t mock_time_us = UINT64_C(0x100000080), tx_due, rx_due, deadline;
static uint64_t stop_time_us;
static struct k_msgq *queue;
static void (*callback)(const struct device *, int, void *);
static void *cookie;
static const uint8_t request_data[8] = {1,0,0xcc};
static const uint8_t reply_data[8] = {1,0x10,0x23,0x45,0x67,0x89,25,42};
static bool six, enabled;
static unsigned restored, writes;
static unsigned targets, site_stops, watchdog_reads;
static uint8_t data[8];

/* Register + control emulator confined to this host process. Synthetic zero
 * position and no gravity. The adapter must never send a power command. */
static void drive(const struct can_frame *frame) {
    const uint8_t *p = frame->data;
    const int id = frame->id == 0x7ff ? p[0] : frame->id;
    assert(id >= 1 && id <= 6 && !frame->flags);
    if (frame->id == 0x7ff && frame->dlc == 4) {
        assert(p[1] == 0 && p[2] == 0x33);
        uint32_t v;
        switch (p[3]) {
        case M6_DM_ESC: v=id; break;
        case M6_DM_MASTER: v=0; break;
        case M6_DM_MODE: v=DM_MIT; break;
        case M6_DM_TIMEOUT:
            v=(is_case("group_zero_timeout") || is_case("monitor_zero")) && id==6 ? 0 : 2000;
            if (!strncmp(scenario,"monitor_restore",15)) {
                v=(restored & (1U << (id-1))) ? 2000 : 0;
                if (is_case("monitor_restore_conflict") && id==6) v=500;
                if (is_case("monitor_restore_readback")) v=0;
            }
            if (enabled) {
                assert(id == (int)(watchdog_reads++ % 6) + 1);
                if (is_case("group_reset_timeout") && id==6) v=0;
                if (is_case("group_changed_timeout") && id==1) v=1000;
            }
            break;
        case M6_DM_RATIO: v=dm_float_bits(id<=3 ? 40 : 10); break;
        case M6_DM_PMAX: v=dm_float_bits(12.5f); break;
        case M6_DM_VMAX: v=dm_float_bits(id<=3 ? 10 : 30); break;
        case M6_DM_TMAX: v=dm_float_bits(id<=3 ? 28 : 10); break;
        case M6_DM_XOUT: case M6_DM_PM: v=0; break;
        default: assert(0);
        }
        memcpy(data,p,4);
        for (unsigned k=0;k<4;k++) data[4+k]=(uint8_t)(v>>(8*k));
        return;
    }
    assert(frame->dlc==8);
    if (frame->id == 0x7ff) {
        if (p[2]==0x55) {
            assert(!enabled && !strncmp(scenario,"monitor_restore",15));
            assert(!memcmp(p,(uint8_t[8]){id,0,0x55,9,0xd0,7,0,0},8));
            assert(!(restored & (1U << (id-1))));
            restored |= 1U << (id-1);
            writes++;
            memcpy(data,p,8);
            return;
        }
        assert(!memcmp(p, (uint8_t[8]){id,0,0xcc}, 8));
    } else {
        assert(enabled && !site_stops && id == (int)(targets%6)+1);
        // PM=0 is halfway between two codes. All move types round the
        // command up on ties. Keep the independent feedback one count lower.
        assert(p[0] == 0x80 && p[1] == 0x00);
        ++targets;
    }
    memcpy(data,(uint8_t[8]){id | (enabled ? 0x10 : 0),0x7f,0xff,0x80,8,0,25,25},8);
    if (is_case("group_wrong_motor") && frame->id==3) data[0]=0x14;
    if (is_case("monitor_alarm") && id==3) data[0]=0x93;
    if (is_case("monitor_hot") && id==4) data[7]=65;
}

static bool device_is_ready(const struct device *d) {
    assert(d == &fdcan2);
    return !is_case("unavailable");
}
static int can_add_rx_filter_msgq(const struct device *d, struct k_msgq *q,
                                  const struct can_filter *filter) {
    assert(d == &fdcan2 && !filter->id && !filter->flags);
    assert(filter->mask == CAN_STD_ID_MASK && ++filters == 1);
    queue = q;
    return is_case("filter_error") ? -ENOSPC : 3;
}
static int can_start(const struct device *d) {
    assert(d == &fdcan2 && queue && ++starts == stops+1);
    return is_case("start_error") ? -EIO : 0;
}
static int can_stop(const struct device *d) {
    assert(d == &fdcan2 && ++stops == starts);
    if (is_case("group_tx_failure")) assert(site_stops==1);
    return is_case("stop_error") ? -EIO : 0;
}
static void k_sem_give(struct k_sem *s) { s->count = 1; }
static void k_sem_reset(struct k_sem *s) { s->count = 0; }
static void k_msgq_purge(struct k_msgq *q) { q->count = 0; }
static int k_sem_take(struct k_sem *s, int wait) {
    assert(wait == K_NO_WAIT);
    if (!s->count) return -EBUSY;
    s->count = 0;
    return 0;
}
static unsigned k_msgq_num_used_get(struct k_msgq *q) { return q->count; }
static int k_msgq_get(struct k_msgq *q, struct can_frame *out, int wait) {
    assert(wait == K_NO_WAIT && q == queue);
    if (!q->count) return -ENOMSG;
    *out = q->frame;
    --q->count;
    ++received;
    if (is_case("late_read")) mock_time_us = deadline;
    return 0;
}
static int can_send(const struct device *d, const struct can_frame *frame, int wait,
                    void (*done)(const struct device *, int, void *), void *arg) {
    assert(d == &fdcan2 && wait == K_NO_WAIT && done && starts==stops+1);
    if (six) drive(frame);
    else {
        assert(frame->id == CAN_STD_ID_MASK && !frame->flags && frame->dlc == 8);
        assert(!memcmp(frame->data,request_data,8));
    }
    ++sends;
    if (is_case("monitor_bus_off_stuck")) return -ENETUNREACH;
    if (is_case("send_error") || (is_case("group_tx_failure") && targets==3)) return -EAGAIN;
    registers.TXBRP = 0x40;
    callback = done;
    cookie = arg;
    tx_due = mock_time_us + 4;
    rx_due = mock_time_us + 9;
    if (is_case("monitor_cancel") || is_case("monitor_wedged"))
        tx_due=rx_due=0;
    if (is_case("monitor_rx_timeout") ||
        (is_case("monitor_partial_bus") && frame->data[0]==3)) rx_due=0;
    // Synthetic load only. Include all 19 request/response pairs, with
    // seven short register reads and twelve full-length exchanges.
    if (six && enabled) {
        tx_due = mock_time_us + (frame->dlc == 4 ? 85 : 115);
        rx_due = mock_time_us + (frame->dlc == 4 ? 212 : 248);
        if (is_case("group_late_rid") && watchdog_reads == 1 && !targets)
            rx_due = deadline + 10;
        if (is_case("group_late_tx") && targets == 6)
            tx_due = rx_due = deadline + 10;
        if (is_case("group_late_reply") && targets == 6)
            rx_due = deadline + 10;
    }
    if (is_case("tx_timeout") || is_case("stop_error")) tx_due = deadline + 10;
    if (is_case("rx_timeout")) rx_due = deadline + 10;
    if (is_case("inline_ack")) {
        tx_due = 0;
        registers.TXBRP = 0;
        ++tx_acks;
        done(d,0,arg);
    }
    return 0;
}

/* Deliver asynchronous events independently. RX alone must never confirm TX. */
static uint64_t k_cycle_get_64(void) {
    ++mock_time_us;
    if (registers.TXBCR && is_case("monitor_cancel") && !stops)
        registers.TXBRP=0;
    if (tx_due && mock_time_us >= tx_due) {
        tx_due = 0;
        registers.TXBRP = 0;
        ++tx_acks;
        callback(&fdcan2,is_case("monitor_bus_off") && starts == 1 ? -ENETUNREACH :
                 is_case("tx_error") ? -EIO : 0,cookie);
    }
    if (rx_due && mock_time_us >= rx_due) {
        rx_due = 0;
        queue->frame = (struct can_frame){
            .id = is_case("wrong_id") ? 1 : 0,
            .dlc = is_case("short") ? 7 : 8,
            .flags = is_case("flags") ? 1 : 0,
        };
        memcpy(queue->frame.data,six ? data : reply_data,8);
        queue->count = is_case("duplicate") ? 2 : 1;
    }
    return mock_time_us;
}

#include "h723_can.c"

static bool granted(void *arg, uint32_t epoch, uint32_t tool, uint32_t zone) {
    assert(!arg && epoch == 9 && tool == 1 && zone == 2);
    return true;
}
static void request_stop(void *arg) {
    assert(!arg);
    stop_time_us = mock_time_us;
    ++site_stops;
}

static int test_group(void) {
    six = true;
    assert(m6_can_start());
    m6_group group = {0};
    const m6_site site = {NULL,granted,request_stop};
    m6_cycle_input lease = {.epoch=9,.tool_revision=1,.zone_revision=2,
        .consent=true,.support_ok=true,.cell_ok=true,.permit_until_us=mock_time_us+70000};
    m6_commissioning cfg = {.epoch=9,.tool_revision=1,.zone_revision=2};
    cfg.cell.bounds=(m6_box){{-500,-500,-100},{500,500,500}};
    cfg.limits.stable_cycles=3;
    cfg.limits.settle_timeout_cycles=12;
    for (int j=0; j<6; ++j) {
        cfg.limits.speed_rad_s[j]=0.2f;
        cfg.limits.still_rad_s[j]=0.01f;
        cfg.limits.effort_nm[j]=1;
        cfg.limits.tracking_rad[j]=0.01f;
        cfg.limits.settle_rad[j]=0.001f;
        cfg.kp[j]=12;
        cfg.kd[j]=0.5f;
        cfg.encoder_disagreement_rad[j]=0.002f;
        cfg.max_feedforward_nm[j]=0.8f;
        cfg.max_effort_step_nm[j]=0.4f;
        cfg.max_temperature_c[j]=60;
    }
    bool passive=is_case("group_passive");
    if (passive) {
        lease.support_ok=false;
        cfg.retention=M6_PASSIVE_RETENTION;
        cfg.passive=(m6_passive_envelope){.epoch=9,.tool_revision=1,.zone_revision=2,.observe_us=30000};
        for(unsigned i=0;i<6;i++) {
            cfg.passive.min_rad[i]=-.1f;
            cfg.passive.max_rad[i]=.1f;
            cfg.passive.max_drift_rad[i]=.0008f;
        }
    }
    kin_model_t model;
    motion_model(&model,0);
    m6_move move={.kind=M6_MOVEJ,.duration_ms=1000};
    bool aligned=m6_can_align(&group,&cfg,&model,&move,&lease,&site,mock_time_us+50000);
    assert(!targets && !site_stops);
    if (is_case("group_zero_timeout")) {
        assert(!aligned && group.motion.phase==LIFT_STOP_REQUIRED);
        return 0;
    }
    assert(aligned && group.motion.phase==LIFT_HOLD);
    float ff[6]={0};
    m6_group_result report;
    uint64_t start=mock_time_us+5000;
    enabled=!is_case("group_disabled");
    if (is_case("group_stale_zone")) ++lease.zone_revision;
    if (is_case("group_late_tx") || is_case("group_late_reply") ||
        is_case("group_late_rid") ||
        is_case("group_expired") || is_case("group_no_budget") ||
        is_case("group_long_budget")) {
        // The site worker already used 200 us before CAN was called.
        mock_time_us=start+200;
        deadline=start+5000;
        lease.cycle_deadline_us=deadline;
        if (is_case("group_expired")) lease.cycle_deadline_us=mock_time_us;
        if (is_case("group_no_budget")) lease.cycle_deadline_us=0;
        if (is_case("group_long_budget")) lease.cycle_deadline_us=mock_time_us+5002;
        unsigned before=sends;
        assert(!m6_can_cycle(&group,&lease,false,ff,&report));
        assert(site_stops==1 && report.stop_requested);
        assert(group.motion.phase==LIFT_STOP_REQUIRED);
        if (is_case("group_late_tx") || is_case("group_late_reply")) {
            assert(stop_time_us==deadline && sends==before+19 && stops==1);
            assert(targets==6 && report.attempted_mask==63 && report.confirmed_mask==31);
            assert(report.reason==M6_BUS_EXCHANGE && report.axis==6);
            assert(registers.TXBCR==(is_case("group_late_tx") ? 0x40 : 0));
        } else if (is_case("group_late_rid")) {
            assert(stop_time_us==deadline && sends==before+1 && stops==1);
            assert(!targets && !report.attempted_mask && !report.confirmed_mask);
        } else {
            assert(sends==before && !targets && report.reason==M6_BUS_DEADLINE);
        }
        return 0;
    }
    if (is_case("group_reset_timeout") || is_case("group_changed_timeout")) {
        unsigned failed_axis = is_case("group_reset_timeout") ? 6 : 1;
        for (unsigned i=1; i <= failed_axis; ++i) {
            mock_time_us=start+5000*(i-1);
            lease.cycle_deadline_us=mock_time_us+5000;
            assert(m6_can_cycle(&group,&lease,false,ff,&report) == (i < failed_axis));
        }
        assert(targets == (failed_axis-1)*6 && watchdog_reads==failed_axis);
        assert(report.reason==M6_BUS_FEEDBACK && report.axis==failed_axis);
        assert(!report.attempted_mask && !report.confirmed_mask && site_stops==1);
        assert(report.stop_requested && group.motion.phase==LIFT_STOP_REQUIRED);
        return 0;
    }
    for (int j=0; j<=3; ++j) {
        mock_time_us=start+5000*j;
        lease.cycle_deadline_us=mock_time_us+5000;
        unsigned before=sends;
        bool ok=m6_can_cycle(&group,&lease,j==3,ff,&report);
        if (is_case("group_wrong_motor") || !enabled || is_case("group_stale_zone") ||
            is_case("group_tx_failure")) {
            assert(!ok && report.stop_requested && site_stops==1);
            assert(group.motion.phase==LIFT_STOP_REQUIRED);
            if (is_case("group_tx_failure")) {
                assert(stops==1 && report.reason==M6_BUS_EXCHANGE && targets==3);
                assert(!m6_can_cycle(&group,&lease,false,ff,&report));
                assert(site_stops==1 && targets==3);
            } else if (is_case("group_wrong_motor")) {
                assert(targets==3 && report.attempted_mask==7 && report.confirmed_mask==3);
                assert(report.reason==M6_BUS_FEEDBACK && report.axis==3);
            } else assert(!targets);
            return 0;
        }
        assert(ok && !site_stops && report.confirmed_mask==63);
        assert(sends==before+19 && mock_time_us<lease.cycle_deadline_us);
        assert(group.motion.permit_until_us==lease.permit_until_us);
    }
    assert(group.motion.phase==LIFT_TRACK && targets==24);
    mock_time_us=start+20000;
    lease.cycle_deadline_us=mock_time_us+5000;
    if (is_case("group_motion_expired") || is_case("group_motion_during_scan")) {
        unsigned before=sends;
        bool during=is_case("group_motion_during_scan");
        group.motion.motion_deadline_us=mock_time_us+(during ? 125 : 0);
        assert(!m6_can_cycle(&group,&lease,false,ff,&report));
        assert(sends==before+(during?1U:0U) && targets==24 && !report.attempted_mask);
        assert(site_stops==1 && report.stop_requested);
        assert(!m6_can_cycle(&group,&lease,false,ff,&report));
        assert(site_stops==1 && targets==24 && group.motion.phase==LIFT_STOP_REQUIRED);
        return 0;
    }
    lease.consent=false;
    assert(!m6_can_cycle(&group,&lease,false,ff,&report));
    assert(site_stops==1 && report.stop_requested && targets==24);
    enabled=false;
    m6_stop_check stop={0};
    assert(m6_stop_begin(&stop,&group,mock_time_us,mock_time_us+40000));
    unsigned before=sends;
    if (is_case("group_no_inhibit")) {
        assert(!m6_can_stop_observe(&stop,&group,&lease,false,true));
        assert(stop.state==M6_STOP_UNCONFIRMED && sends==before);
        return 0;
    }
    for(int i=1;i<=6;++i) {
        mock_time_us=stop.began_us+5000*i;
        assert(m6_can_stop_observe(&stop,&group,&lease,true,!passive)==(i==6));
    }
    assert(stop.state==M6_STOP_CONFIRMED && sends==before+72 && targets==24);
    return 0;
}

int main(int argc, char **argv) {
    assert(argc == 2);
    scenario = argv[1];
    if (!strncmp(scenario,"monitor_",8)) {
        six=true;
        m6_cycle_input snap;
        assert(!m6_can_monitor(NULL) && !started);
        assert(!m6_monitor_timing_cycle(&snap,0) && !sends);
        if (!strncmp(scenario,"monitor_restore",15)) {
            restored=2;
            assert(m6_can_monitor(&snap) && !writes);
            enabled=is_case("monitor_restore_on");
            bool ok=m6_monitor_restore_watchdogs();
            assert(ok==is_case("monitor_restore"));
            if (ok) {
                assert(restored==63 && writes==5 && m6_can_monitor(&snap));
                assert(m6_monitor_restore_watchdogs() && writes==5);
            } else {
                assert(writes==(unsigned)is_case("monitor_restore_readback"));
                assert(!online);
            }
            assert(!targets && !owner && monitor_only);
            return 0;
        }
        if (is_case("monitor_bus_off") || is_case("monitor_bus_off_stuck")) {
            assert(!m6_can_monitor(&snap) && !online && sends==1 && stops==1);
            assert(!strcmp(m6_monitor_last_error().reason,"can_bus_off"));
            if (is_case("monitor_bus_off_stuck")) {
                assert(!m6_monitor_reopen() && recovery_waits==10 && !online);
                assert(sends==1 && stops==2 && !strcmp(m6_monitor_last_error().reason,"can_bus_off"));
            } else {
                rx_due=0;
                assert(m6_monitor_reopen() && recovery_waits==2 && sends==1);
                assert(m6_can_monitor(&snap) && sends==73 && !m6_monitor_last_error().reason);
            }
            assert(!targets && !writes && !owner && !site_stops);
            return 0;
        }
        if (is_case("monitor_partial_bus")) {
            unsigned state,mode,ticks;
            int reg;
            assert(!m6_can_monitor(&snap) && m6_monitor_last_error().axis==3);
            assert(!m6_monitor_probe_axis(0,&state,&mode,&ticks,&reg));
            assert(!m6_monitor_probe_axis(7,&state,&mode,&ticks,&reg));
            for (unsigned i=1;i<=6;i++) {
                assert(m6_monitor_probe_axis(i,&state,&mode,&ticks,&reg)==(i!=3));
                if (i==3) assert(reg==M6_DM_STATUS && !online);
                else assert(!state && mode==DM_MIT && ticks==2000);
            }
            assert(!targets && !owner && monitor_only && m6_monitor_last_error().axis==3);
            assert(!m6_monitor_timing_cycle(&snap,0));
            return 0;
        }
        if (is_case("monitor_cancel") || is_case("monitor_wedged") ||
            is_case("monitor_rx_timeout")) {
            uint64_t t=mock_time_us;
            assert(!m6_can_monitor(&snap) && sends==1 && stops==1 && !targets);
            assert(mock_time_us-t < 101020);
            assert(!strcmp(m6_monitor_last_error().reason,
                is_case("monitor_rx_timeout") ? "can_rx_timeout" : "can_tx_timeout"));
            if (is_case("monitor_wedged")) {
                assert(!m6_monitor_reopen() && starts==1 && sends==1);
                assert(!strcmp(m6_monitor_last_error().reason,"can_pending"));
            } else {
                scenario="monitor_recovered";
                assert(m6_monitor_reopen() && m6_can_monitor(&snap));
                assert(starts==2 && filters==1 && sends==73 && !targets);
            }
            return 0;
        }
        if (is_case("monitor_timing") || is_case("monitor_timing_on") ||
            is_case("monitor_timing_reset")) {
            assert(m6_can_monitor(&snap) && sends==72);
            for(unsigned n=0; n<120; ++n) {
                assert(m6_monitor_timing_cycle(&snap,n));
                assert(sends==72+(n+1)*19 && !targets && !snap.consent);
            }
            if (is_case("monitor_timing_on")) {
                enabled=true;
                assert(!m6_monitor_timing_cycle(&snap,0) && !online && !targets);
                assert(!strcmp(m6_monitor_last_error().reason,"enabled"));
            } else if (is_case("monitor_timing_reset")) {
                scenario="monitor_zero";
                assert(!m6_monitor_timing_cycle(&snap,5) && !online && !targets);
                assert(!strcmp(m6_monitor_last_error().reason,"watchdog_changed"));
            } else assert(m6_can_monitor(&snap) && !targets && !site_stops);
            return 0;
        }
        if (is_case("monitor_control")) {
            assert(m6_can_start() && !m6_can_monitor(&snap) && !m6_monitor_reopen() && !sends);
            return 0;
        }
        if (is_case("monitor_alarm") || is_case("monitor_hot")) {
            assert(!m6_can_monitor(&snap) && !online && stops==1);
            m6_monitor_error e=m6_monitor_last_error();
            if (is_case("monitor_alarm")) assert(e.axis==3 && e.drive_state==9 && !strcmp(e.reason,"drive"));
            else assert(e.axis==4 && !strcmp(e.reason,"temperature"));
            registers.TXBRP=1;
            assert(!m6_monitor_reopen());
            registers.TXBRP=0;
            scenario="monitor_recovered";
            assert(m6_monitor_reopen() && m6_can_monitor(&snap));
            assert(!m6_monitor_last_error().reason && starts==2 && filters==1 && !targets);
            return 0;
        }
        enabled=is_case("monitor_on");
        if (enabled) {
            assert(!m6_can_monitor(&snap) && !online && stops==1);
            enabled=false;
            assert(!m6_can_monitor(&snap) && sends==9);
        } else {
            assert(m6_can_monitor(&snap) && m6_can_monitor(&snap));
            if (is_case("monitor_zero")) assert(snap.joint[5].axis.timeout_ticks==0);
            assert(sends==144 && snap.joint[4].axis.sign==-1 && !snap.consent);
        }
        assert(monitor_only && !owner && !m6_can_start() && !targets && !site_stops);
        return 0;
    }
    if (!strncmp(scenario,"group_",6)) return test_group();
    const struct m6_dm_frame request = {.id=0x7ff,.len=8,.data={1,0,0xcc}};
    struct m6_dm_frame response = {0};
    deadline = mock_time_us + 100;
    if (is_case("before_start")) {
        assert(!transfer(&request,&response,deadline) && !sends);
        return 0;
    }
    if (is_case("unavailable") || is_case("filter_error") || is_case("start_error")) {
        assert(!m6_can_start());
        assert(!transfer(&request,&response,deadline) && !sends);
        assert(filters == !is_case("unavailable") && starts == is_case("start_error"));
        scenario = "success";
        assert(!m6_can_start());
        return 0;
    }
    assert(m6_can_start() && filters == 1 && starts == 1);
    if (is_case("restart")) {
        assert(!m6_can_start() && starts == 1 && filters == 1);
        return 0;
    }
    if (is_case("invalid_request")) {
        struct m6_dm_frame invalid = request;
        assert(!transfer(NULL,&response,deadline));
        assert(!transfer(&request,NULL,deadline));
        invalid.flags = 1;
        assert(!transfer(&invalid,&response,deadline));
        invalid.flags = 0;
        invalid.len = 9;
        assert(!transfer(&invalid,&response,deadline));
        assert(!sends);
        return 0;
    }
    if (is_case("success") || is_case("inline_ack")) {
        for (unsigned i=1; i<=2; ++i) {
            memset(&response,0xaa,sizeof(response));
            assert(transfer(&request,&response,deadline));
            assert(sends == i && tx_acks == i && received == i && !stops);
            assert(!response.flags && !response.id && response.len == 8);
            assert(!memcmp(response.data,reply_data,8));
        }
        return 0;
    }
    if (is_case("expired")) deadline = mock_time_us;
    if (is_case("stale")) queue->count = 1;
    assert(!transfer(&request,&response,deadline));
    assert(!response.len);
    assert(sends == !(is_case("expired") || is_case("stale")));
    assert(stops == 1);
    if (is_case("tx_timeout") || is_case("stop_error")) {
        assert(!tx_acks && mock_time_us >= deadline && registers.TXBCR == 0x40);
    }
    if (is_case("rx_timeout")) assert(tx_acks && !received && mock_time_us >= deadline);
    if (is_case("tx_error")) assert(tx_acks && !received);
    /* Late events and a fresh deadline cannot unlock a failed transport. */
    unsigned attempts = sends;
    while (mock_time_us < deadline + 15) k_cycle_get_64();
    queue->count = 0;
    scenario = "success";
    assert(!transfer(&request,&response,mock_time_us+100));
    assert(!m6_can_start() && starts == 1 && sends == attempts && stops == 1);
    return 0;
}
"""


class H723CanTest(unittest.TestCase):
    def test_transport(self):
        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            for name in ("soc.h", "zephyr/drivers/can.h", "zephyr/kernel.h"):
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
                    "-ffunction-sections",
                    "-Wl,--gc-sections",
                    "-I" + tmp,
                    "-Ifirmware/src",
                    "-Icore",
                    "-Imotor",
                    "-I../../VectorSpin/src",
                    "-I../../digital_twin/c_kinematics/include",
                    str(d / "test.c"),
                    "-Lbuild",
                    "-lm6_six_axis",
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
                timeout=15,
            )
            for scenario in (
                "monitor_disabled",
                "monitor_cancel",
                "monitor_wedged",
                "monitor_rx_timeout",
                "monitor_bus_off",
                "monitor_bus_off_stuck",
                "monitor_partial_bus",
                "monitor_timing",
                "monitor_timing_on",
                "monitor_timing_reset",
                "monitor_on",
                "monitor_control",
                "monitor_alarm",
                "monitor_hot",
                "monitor_zero",
                "monitor_restore",
                "monitor_restore_conflict",
                "monitor_restore_on",
                "monitor_restore_readback",
                "group_hold_stop",
                "group_passive",
                "group_disabled",
                "group_zero_timeout",
                "group_reset_timeout",
                "group_changed_timeout",
                "group_stale_zone",
                "group_wrong_motor",
                "group_tx_failure",
                "group_no_inhibit",
                "group_late_tx",
                "group_late_reply",
                "group_late_rid",
                "group_expired",
                "group_motion_expired",
                "group_motion_during_scan",
                "group_no_budget",
                "group_long_budget",
                "before_start",
                "unavailable",
                "filter_error",
                "start_error",
                "restart",
                "invalid_request",
                "success",
                "inline_ack",
                "expired",
                "stale",
                "send_error",
                "tx_error",
                "tx_timeout",
                "rx_timeout",
                "late_read",
                "wrong_id",
                "flags",
                "short",
                "duplicate",
                "stop_error",
            ):
                with self.subTest(scenario=scenario):
                    subprocess.run([d / "test", scenario], cwd=d, check=True, timeout=1)
