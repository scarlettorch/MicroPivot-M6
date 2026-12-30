"""Run the jog app and its actual CAN transport against a synthetic drive bus."""

from pathlib import Path
import subprocess
import tempfile
import unittest

from tests.test_wrist_firmware import CODE

# Share Zephyr clock, CAN mailbox and device mocks with the wrist transport.
MOCKS = CODE[CODE.index("#define CONFIG_TIMER") : CODE.index('#include "arm_can.c"')]
MOCKS = MOCKS.replace(
    "struct shell {int x;};",
    """
struct shell_ctx {unsigned cmd_buff_len;};
static struct shell_ctx ctx;
struct shell {struct shell_ctx *ctx;};
""",
).replace("struct shell tty;", "struct shell tty={&ctx};")

HARNESS = (
    r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "arm_can.h"
#define CONFIG_SHELL_CMD_BUFF_SIZE 256
#define M6_JOG 1
#define ARRAY_SIZE(a) (sizeof(a)/sizeof(*(a)))
#define SHELL_CMD_ARG_REGISTER(...)
#define mcu_base_app_comm_ready() true
"""
    + MOCKS
    + r"""
#include "arm_can.c"
#include "jog_app.c"
/* Simulated Flash limits for the legacy synthetic drive fixture. */
#define TEST_J6_CENTER (-73.061f)
bool m6_joint_config_init(const kin_model_t *m) {return m != NULL;}
bool m6_joint_config_limit(unsigned i,float *lo,float *hi) {
    if (i>=6) return false;
    *lo=i==5 ? (TEST_J6_CENTER-20.f)*RAD_PER_DEG : model.joints[i].minimum;
    *hi=i==5 ? (TEST_J6_CENTER+20.f)*RAD_PER_DEG : model.joints[i].maximum;
    return true;
}

enum { NORMAL, STUCK, LOST, STOP, WRONG, RESET, BADFRAME, OTHER, DELAY, FD_MISSING, MISMATCH,
       PASSIVE_SPEED, PAIRED_LAG, REAL_GAP, STATUS_GAP, BAD_ACK, ENTRY_GAP, FROZEN_OUTPUT, J5_REPLAY,
       FREEZE_MIDWAY, LOSE_MIDWAY, SPEED_REPEAT, SPEED_HIGH, SPEED_MOVE, SPEED_TORQUE,
       SPEED_ECHO, SPEED_LAST };
static unsigned mode,selected,enabled,disabled,targets;
static bool on;
static uint32_t timeout_ticks[6];
static unsigned writes;
static unsigned live_xout;
static float pm[6];
static float wrist_offset;
static float home_offsets[6];
static bool home_sim;
struct measured_axis {
    float q_deg, pm_rad, mit_rad, speed, effort;
    unsigned motor_c, mos_c;
};
static struct measured_axis measured[6];
static float play_deg;
static uint64_t next;
static int cmd(char *s) {
    char *args[]={"m6",s};
    ctx.cmd_buff_len=strlen(s)+3;
    return cmd_jog(&tty,2,args);
}
static void advance(uint32_t us) {
    now+=us;
    if(phase!=RUN || cancelled || now<next || (mode==LOST && on) ||
       (mode==LOSE_MIDWAY && targets>=1000 && on)) return;
    next=now+16000;
    if(on && mode==STOP) {cmd("estop");return;}
    char line[60];
    snprintf(line,sizeof(line),"pulse %u %u",lease.token,lease.seq+!(on && mode==WRONG));
    assert(!cmd(line));
}
static int can_send(const struct device *d,const struct can_frame *tx,int wait,callback cb,void *arg) {
    assert(sched_lock==1 && d==&fake && wait==0 && !tx->flags && !replies.waiting);
    unsigned id=tx->id==0x7ff?tx->data[0]:tx->id;
    assert(id>=1 && id<=6);
    if(tx->id!=0x7ff && memcmp(tx->data,(uint8_t[]){255,255,255,255,255,255,255},7)) assert(trial_allowed());
    now+=280;
    cb(d,0,arg);
    replies.rx=(struct can_frame){.dlc=8};
    replies.waiting=true;
    uint8_t *p=replies.rx.data;
    if(tx->id!=0x7ff) {
        assert(id==selected && tx->dlc==8);
        if(!memcmp(tx->data,(uint8_t[]){255,255,255,255,255,255,255},7)){
            if(tx->data[7]==0xfd) {
                disabled++; on=false;
                if(mode==FD_MISSING) replies.waiting=false;
            } else {
                assert(tx->data[7]==0xfc && !on && trial_allowed());
                on=true; enabled++;
            }
        } else if(on) {
            ++targets;
            if(mode!=STUCK) pm[id-1]=(tx->data[0]*256+tx->data[1])*25.f/65535-12.5f;
        } else assert(!tx->data[4] && !tx->data[5]);
    } else if(tx->dlc==4) {
        assert(!tx->data[1] && tx->data[2]==0x33);
        memcpy(p,tx->data,4);
        uint32_t raw=0;
        switch(p[3]){
        case M6_DM_ESC: raw=id;break;
        case M6_DM_MASTER:break;
        case M6_DM_MODE:raw=DM_MIT;break;
        case M6_DM_TIMEOUT:raw=(mode==RESET && on)?0:timeout_ticks[id-1];break;
        case M6_DM_RATIO:raw=dm_float_bits(id<=3?40:10);break;
        case M6_DM_PMAX:raw=dm_float_bits(12.5f);break;
        case M6_DM_VMAX:raw=dm_float_bits(id<=3?10:30);break;
        case M6_DM_TMAX:raw=dm_float_bits(id<=3?28:10);break;
        case M6_DM_XOUT:case M6_DM_PM:
            if(mode==DELAY && on) {replies.waiting=false;return 0;}
            raw=dm_float_bits(pm[id-1]+(mode==MISMATCH && on && p[3]==M6_DM_PM?.01f:0));
            if(id==5 && p[3]==M6_DM_XOUT) {
                if(mode==ENTRY_GAP && on && targets==155) wrist_offset-=.13f;
                raw=dm_float_bits(pm[4]-wrist_offset*RAD_PER_DEG);
            }
            if(home_sim && p[3]==M6_DM_XOUT)
                raw=dm_float_bits(pm[id-1]+m6_dm_reference[id-1].sign*home_offsets[id-1]*RAD_PER_DEG);
            if(mode==J5_REPLAY && p[3]==M6_DM_XOUT) {
                const struct measured_axis *a=&measured[id-1];
                int sign=m6_dm_reference[id-1].sign;
                float travel=sign*(pm[id-1]-a->pm_rad);
                // A positive approach consumes the specified play before
                // moving the output. Preserve this offset through shutdown.
                float dq=fmaxf(0,travel-play_deg*RAD_PER_DEG);
                raw=dm_float_bits(sign*(a->q_deg*RAD_PER_DEG+dq));
            }
            if (on && id==selected && p[3]==M6_DM_XOUT) {
                ++live_xout;
                if(mode==FROZEN_OUTPUT)
                    raw=dm_float_bits(m6_dm_reference[id-1].sign*plan.q0[id-1]);
                if(mode==FREEZE_MIDWAY && targets>=1000)
                    raw=dm_float_bits(-(plan.q0[4]+jog_delta(&plan,999*JOG_TICK_MS)));
                if (mode==PAIRED_LAG || mode==REAL_GAP) {
                    // Same-tick lag below threshold. Adding one MIT position
                    // code from the next tick would spuriously exceed it.
                    float lag=mode==REAL_GAP ? .46f : .44f;
                    raw=dm_float_bits(fminf(plan.q0[id-1],pm[id-1]+lag*RAD_PER_DEG));
                }
            }
            break;
        default:assert(0);
        }
        memcpy(p+4,&raw,4);return 0;
    } else if(tx->data[2]==0x55) {
        assert(!on && phase==IDLE && tx->dlc==8 && !timeout_ticks[id-1]);
        assert(!memcmp(tx->data+1,(uint8_t[]){0,0x55,9,0xd0,7,0,0},7));
        writes++;
        timeout_ticks[id-1]=2000;
        memcpy(p,tx->data,8);
        return 0;
    } else assert(tx->dlc==8 && tx->data[2]==0xcc);
    uint16_t pos=(uint16_t)((pm[id-1]+12.5f)/25*65535+0.5f);
    if(mode==STATUS_GAP && on && tx->id==0x7ff && id==selected && targets==100)
        pos-=22;
    memcpy(p,(uint8_t[]){id|((on && id==selected)?16:0),pos>>8,pos,128,8,0,27,27},8);
    if(mode==J5_REPLAY) {
        // Until the first control target use the measured MIT position,
        // including its quantization difference from the PM register.
        const struct measured_axis *a=&measured[id-1];
        if(!targets || id!=selected) {
            pos=lroundf((a->mit_rad+12.5f)/25*65535);
            p[1]=pos>>8;p[2]=pos;
            unsigned v=lroundf((1+a->speed/(id<=3?10:30))*2047.5f);
            unsigned t=lroundf((1+a->effort/(id<=3?28:10))*2047.5f);
            p[3]=v>>4;p[4]=(v<<4)|(t>>8);p[5]=t;
        }
        p[6]=a->mos_c;p[7]=a->motor_c;
    }
    if(mode==BAD_ACK && on && tx->id!=0x7ff && targets==100) p[6]=55;
    if(on && mode==BADFRAME && targets==2) p[0]=0x10;
    if(on && mode==OTHER && id!=selected) p[0]|=16;
    if(on && mode==PASSIVE_SPEED && id==5) {
        /* J5 has a reversed sign. On the failing cycle 2044 maps to
         * +0.05128 rad/s; the preceding code 2045 is still inside 0.05. */
        unsigned v=targets==212 ? 2044 : 2045;
        p[3]=v>>4;
        p[4]=((v&15)<<4)|(p[4]&15);
    }
    if(on && id==5 && mode>=SPEED_REPEAT) {
        bool peak=mode==SPEED_LAST ? targets==jog_duration(&plan)/8 :
            targets==180 || (mode==SPEED_REPEAT && targets==181) || (mode==SPEED_ECHO && targets==242);
        if(peak) {
            unsigned v=mode==SPEED_HIGH?2043:2044;
            p[3]=v>>4;p[4]=((v&15)<<4)|(p[4]&15);
            if(mode==SPEED_TORQUE) p[5]=60;
        }
        if(mode==SPEED_MOVE && targets==181) p[2]+=4;
    }
    return 0;
}
static void trial(int direction,unsigned level) {
    char line[60];
    phase=IDLE; on=false;
    enabled=disabled=targets=0;
    live_xout=0;
    snprintf(line,sizeof(line),"prepare %u %c %u",selected,direction==1?'+':'-',level);
    assert(!cmd(line) && phase==READY && !enabled);
    const unsigned duration = level==0?240:level==1?((selected<=3 || selected==5)?3920:2720):
                              level==2?4720:7120;
    assert(jog_duration(&plan)==duration);
    float last_kp=plan.kp;
    for(unsigned ms=0;ms<duration;ms+=JOG_TICK_MS){
        float kp=jog_kp(&plan,ms);
        assert(kp>=last_kp && kp-last_kp<=.5f && kp<=270.f);
        if(level!=1 || (selected!=2 && selected!=3) ||
           ms<=JOG_HOLD_MS+plan.ramp_ms+JOG_DWELL_MS) assert(kp==plan.kp);
        if(level==1 && (selected==2 || selected==3) && ms>=duration-JOG_END_MS)
            assert(kp==270.f && jog_delta(&plan,ms)==0);
        last_kp=kp;
    }
    snprintf(line,sizeof(line),"pulse %u 1",lease.token);
    assert(!cmd(line) && phase==RUN && !enabled);
    next=now+16000;
    execute();
    assert(enabled==1 && disabled==1 && !on && !trial_allowed());
    assert(!cmd("result"));
    assert(strstr(out,"\"drive_trace\":true") && strstr(out,"\"gap_limit_deg\":0.45000"));
    for(unsigned i=0;i<result.cycles;++i) {
        assert(history[i].replies==3);
        assert(history[i].drive[1]==history[i].motor[selected-1]);
    }
    if(mode==STUCK) {
        /* With the relaxed 0.65 N m wrist budget a fully blocked half-degree
         * step completes with no displacement. The host roundtrip check flags
         * it; effort rejection still fires at the two-degree level below. */
        assert(phase==DONE && result.disabled);
        assert(result.cycles==jog_duration(&plan)/JOG_TICK_MS);
        assert(fabsf(result.out_deg)<.03f && fabsf(result.pm_deg)<.03f);
        assert(fabsf(result.last)<.03f && !cmd("state"));
    } else if(mode==PAIRED_LAG) {
        assert(phase==DONE && result.disabled && result.cycles==890);
        assert(live_xout==890 && result.gap_deg>.43f && result.gap_deg<.45f);
        bool stale_trip=false;
        for(unsigned i=1;i<recorded;i++)
            stale_trip |= fabsf(history[i].motor[5]-history[i-1].output[5])>.45f;
        assert(stale_trip && strstr(out,"\"paired_xout\":true"));
    } else if(mode==NORMAL) {
        assert(phase==DONE && result.disabled && result.cycles==jog_duration(&plan)/JOG_TICK_MS);
        float expected=plan.degrees*direction;
        assert(fabsf(result.out_deg-expected)<.03f && fabsf(result.pm_deg-expected)<.03f);
        assert(fabsf(result.last)<.03f && !cmd("state"));
    } else {
        assert(phase==FAULT && result.disabled==(mode!=FD_MISSING));
        if(mode==REAL_GAP || mode==STATUS_GAP) {
            assert(!strcmp(result.reason,"encoders") && result.axis==6);
            const struct trace_tick *last=&history[recorded-1];
            assert(last->mask==32 && fabsf(last->motor[5]-last->output[5])>.45f);
            assert(last->replies==(mode==REAL_GAP?1:2));
            if(mode==STATUS_GAP) assert(fabsf(last->drive[0]-last->drive[1])>.45f);
        }
        if(mode==FROZEN_OUTPUT) {
            assert(!strcmp(result.reason,"encoders") && result.axis==selected);
            assert(result.gap_deg>.45f && result.gap_deg<.5f);
            assert(result.cycles*JOG_TICK_MS<JOG_HOLD_MS+plan.ramp_ms);
            const struct trace_tick *last=&history[recorded-1];
            assert(last->mask==(1U<<(selected-1)) && !last->output[selected-1]);
        }
        if(mode==BAD_ACK) {
            assert(!strcmp(result.reason,"temperature") && targets==100);
            assert(live_xout==99 && !history[99].mask);
            assert(history[99].replies==1 && !cmd("trace 99") && strstr(out,"\"drive\":["));
        }
        if(mode==BADFRAME)assert(!strcmp(result.reason,"target_reply"));
        assert(cmd("prepare 5 + 1") && enabled==1);
        assert(cmd("set-timeout-100ms") && writes==5);
        if(mode==FD_MISSING) assert(cmd("ack-fault"));
        else assert(!cmd("ack-fault") && phase==IDLE && enabled==1);
    }
}
static void approach(unsigned id, unsigned level, bool glide) {
    selected=id;
    targets=0;
    char line[64];
    snprintf(line,sizeof(line),"%s %u + %u",glide?"profile":"advance",id,level);
    assert(!cmd(line) && phase==READY && plan.advance && !on);
    assert(plan.glide==glide);
    const unsigned big[]={0,1960,1960,2760,4360,5960};
    const unsigned small[]={0,1960,2760,4360,0,0,16000};
    unsigned duration=glide?(id<=3?big[level]:small[level]):level==1?1760:level==2?2160:2800;
    assert(jog_duration(&plan)==duration);
    float last=0;
    unsigned last_pos=0, last_change=0, uniform_steps=0;
    for(unsigned ms=0;ms<duration;ms+=JOG_TICK_MS){
        float a=jog_delta(&plan,ms)/RAD_PER_DEG;
        assert(a>=last-.0001f && a-last<=.012f && a<=plan.degrees+.0001f);
        if(glide){
            float rate=jog_rate(&plan,ms);
            assert(rate>=0 && rate<= (id<=3?.022f:level==6?.012f:.011f));
            if(ms<=JOG_HOLD_MS || ms>=duration-JOG_END_MS)assert(rate==0);
            if(ms>JOG_HOLD_MS && ms<duration-JOG_END_MS){
                float diff=(jog_delta(&plan,ms+1)-jog_delta(&plan,ms-1))*500;
                assert(fabsf(rate-diff)<(level==6?.00004f:.00002f));
            }
            struct dm_feedback fb={.state=1,.position=plan.pm0[id-1]+(id==5?-1:1)*jog_delta(&plan,ms)};
            uint8_t data[8];
            assert(jog_pack(&plan,&axes[id-1].axis,&fb,JOG_TRACK,ms,data,NULL));
            unsigned code=data[2]*16+(data[3]>>4);
            float range=axes[id-1].axis.mapping.velocity;
            float v=((int)(2*code)-4095)*range/4095;
            assert(fabsf(v-(id==5?-rate:rate))<range/4095+.00001f);
            if(!rate)assert(code==2048);
            if(level==6) {
                assert(jog_blend_ms(&plan)==800);
                if(rate>0)assert(code==2047);
                if(ms>=1040 && ms<=duration-JOG_END_MS-800) {
                    assert(fabsf(rate-.68306f*RAD_PER_DEG)<.00001f);
                    unsigned pos=data[0]*256+data[1];
                    if(last_pos && pos!=last_pos){
                        assert(pos+1==last_pos);
                        if(last_change){
                            assert(ms-last_change>=24 && ms-last_change<=40);
                            uniform_steps+=(ms-last_change)==32;
                        }
                        last_change=ms;
                    }
                    last_pos=pos;
                }
            }
            assert(a-last<=(id<=3?.01001f:level==6?.00548f:.00501f));
            if(ms<=JOG_HOLD_MS)assert(a==0);
            if(ms>=duration-JOG_END_MS)assert(fabsf(a-plan.degrees)<.0001f);
            if(ms>=JOG_HOLD_MS && ms<=duration-JOG_END_MS){
                float b=jog_delta(&plan,duration-JOG_END_MS+JOG_HOLD_MS-ms)/RAD_PER_DEG;
                assert(fabsf(a+b-plan.degrees)<.00001f);
            }
        }
        last=a;
    }
    if(level==6)assert(uniform_steps>415);
    assert(fabsf(last-plan.degrees)<.001f);
    snprintf(line,sizeof(line),"pulse %u 1",lease.token);
    assert(!cmd(line) && phase==RUN);
    next=now+16000;
    execute();
    assert(!on && result.disabled);
    if(mode==NORMAL) {
        assert(phase==DONE && result.cycles*8==duration);
        assert(fabsf(result.last-plan.degrees)<.03f);
        assert(!cmd("state"));
        assert(recorded==result.cycles && !cmd("trace 0") && strstr(out,"\"mask\":63"));
        assert(cmd("trace 00") && cmd("trace 0x01") && cmd("trace -1") && cmd("trace 9999999999"));
        snprintf(line,sizeof line,"trace %u",recorded);
        assert(cmd(line));
        snprintf(line,sizeof line,"trace %u",recorded-1);
        assert(!cmd(line) && history[recorded-1].mask==63 &&
               fabsf(history[recorded-1].output[id-1]-result.last)<.01f);
    } else {
        if(mode==PASSIVE_SPEED) {
            assert(phase==FAULT && result.disabled && result.axis==5);
            assert(!strcmp(result.reason,"velocity") && result.speed_axis==5);
            assert(result.cycles==211 && recorded==212 && targets==212);
            assert(history[211].mask==0x1c && history[210].mask==63);
            assert(fabsf(history[211].velocity[4]-.05128f)<.00001f);
            assert(fabsf(history[210].velocity[4]-.03663f)<.00001f);
            unsigned old=enabled;
            assert(cmd("profile 3 + 3"));
            /* A late heartbeat returns the terminal result for the host. */
            assert(!cmd("pulse 1 1") && strstr(out,"\"phase\":\"fault\"") && !on && old==enabled);
            assert(phase==FAULT && targets==212 && result.disabled);
        }
        if(mode==OTHER){
            assert(recorded>0 && !cmd("trace 0"));
            assert(history[0].mask!=63 && history[0].mask!=0);
        }
        assert(phase==FAULT && !cmd("ack-fault"));
        assert(cmd("trace 0"));
    }
}
static void wrist_home(void) {
    selected=6;
    mode=NORMAL;
    const float start[]={-92.96f,34.29f,47.99f,5.21f,-6.13f,-89.82f};
    for(unsigned i=0;i<6;++i) pm[i]=start[i]*RAD_PER_DEG*(i==4?-1:1);
    assert(cmd("wrist-home 2") && cmd("profile 6 - 3") && cmd("advance 6 - 3"));
    for(unsigned i=0;i<6;++i) {
        float original=pm[i];
        pm[i]+=.3f*RAD_PER_DEG;
        assert(cmd("wrist-home") && !on);
        pm[i]=original;
    }
    assert(!cmd("wrist-home") && phase==READY && plan.advance && !plan.glide);
    assert(plan.direction==-1 && plan.index==5 && jog_duration(&plan)==3760);
    struct jog_plan single;
    assert(jog_plan_init(&single,5,-1,3));
    for(unsigned ms=0;ms<3760;ms+=JOG_TICK_MS) {
        float a=jog_delta(&plan,ms), b=jog_delta(&single,ms);
        assert(fabsf(a-(ms<=3440?b:-2.f*RAD_PER_DEG))<1.e-6f);
    }
    unsigned old=enabled;
    char line[64];
    snprintf(line,sizeof(line),"pulse %u 1",lease.token);
    assert(!cmd(line) && phase==RUN && !on);
    next=now+16000;
    execute();
    assert(!on && phase==DONE && result.disabled && result.cycles==470);
    assert(enabled==old+1 && fabsf(result.last+2)<.03f);
    assert(cmd("wrist-home") && enabled==old+1 && !on);
    pm[5]=-91.56f*RAD_PER_DEG;
    /* The old trim plus its allowed error would cross the harness bound. */
    assert(cmd("wrist-home") && cmd("wrist-trim") && !on && enabled==old+1);
    pm[5]=-92.44f*RAD_PER_DEG;
    pm[0]+=.4f*RAD_PER_DEG;
    assert(cmd("profile 5 + 1") && !on);
    pm[0]-=.4f*RAD_PER_DEG;
    /* With no offset, the cumulative difference is 0.76458 degrees. */
    assert(!cmd("profile 5 + 1") && !on);
    assert(!cmd("estop") && !on);
    wrist_offset=JOG_J5_ORIGIN_DEG;
    pm[4]+=wrist_offset*RAD_PER_DEG;
    approach(5,1,true);
    assert(result.entry_peak < .03f);
    /* A fixed offset does not imply stalled motion. Both channels must
       independently follow the commanded change on a half-degree leg. */
    wrist_offset-=.33f;
    assert(!cmd("profile 5 + 1"));
    assert(!jog_check(&plan,4,&(struct dm_feedback){.position=pm[4],.state=1},plan.q0[4],true,0));
    struct dm_feedback motor={.position=pm[4]-.13f*RAD_PER_DEG,.state=1};
    assert(!jog_check(&plan,4,&motor,plan.q0[4],true,0));
    /* Opposite 0.25 degree errors still fit the reference band. */
    motor.position=pm[4]-.50f*RAD_PER_DEG;
    assert(!jog_check(&plan,4,&motor,plan.q0[4],true,.25f*RAD_PER_DEG));
    motor.position=pm[4]-.4f*RAD_PER_DEG;
    assert(!strcmp(jog_check(&plan,4,&motor,plan.q0[4],true,.4f*RAD_PER_DEG),"tracking"));
    motor.position=pm[4];
    assert(!strcmp(jog_check(&plan,4,&motor,plan.q0[4],true,.4f*RAD_PER_DEG),"tracking"));
    for (int sign=-1;sign<=1;sign+=2) {
        float base=JOG_J5_ORIGIN_DEG*RAD_PER_DEG-plan.q0[4];
        assert(jog_entry_aligned(&plan,plan.q0[4],base+sign*1.999f*RAD_PER_DEG));
        assert(!jog_entry_aligned(&plan,plan.q0[4],base+sign*2.001f*RAD_PER_DEG));
    }
    assert(!cmd("estop") && !on);
    assert(cmd("profile 5 + 6") && !on); /* wrong starting angle */
    assert(cmd("profile 3 + 6") && cmd("profile 5 - 6") && cmd("advance 5 + 6"));
    float parked=(5.68f+wrist_offset)*RAD_PER_DEG;
    pm[4]=parked;
    approach(5,6,true);
    assert(recorded==2000 && result.cycles==TRACE_N && result.last>9.98f);
    assert(!cmd("info") && strstr(out,"\"entry_active\":true") &&
           strstr(out,"\"entry_gap_log_only\":true") && out[strlen(out)-1]=='}');
    assert(cmd("profile 5 + 6") && !on);
    pm[4]=(3.54f+wrist_offset)*RAD_PER_DEG;
    approach(5,6,true);
    assert(result.cycles==2000 && !cmd("info") && strstr(out,"\"entry_track_deg\":2.00000")
           && strstr(out,"\"progress_ms\":512") && out[strlen(out)-1]=='}');
    assert(strstr(out,"\"confirm_ms\":1024") && strstr(out,"\"sweep_ms\":16000"));
    assert(strstr(out,"\"window_limit_deg\":2.00000"));
    assert(cmd("profile 5 + 6") && !on);
    pm[4]=(2.76f+wrist_offset)*RAD_PER_DEG;
    approach(5,6,true);
    assert(cmd("profile 5 + 6") && !on);
    pm[4]=(1.75f+wrist_offset)*RAD_PER_DEG;
    approach(5,6,true);
    assert(result.cruise_ticks==1730 && result.cycles==2000);
    assert(cmd("profile 5 + 6") && !on);
    pm[4]=(.28f+wrist_offset)*RAD_PER_DEG;
    approach(5,6,true);
    assert(!cmd("info") && strstr(out,"\"window_signed\":true") &&
           strstr(out,"\"entry_active\":true") && out[strlen(out)-1]=='}');
    assert(result.cycles==2000 && jog_j5_entry(&plan));
    assert(cmd("profile 5 + 6") && !on);
    pm[4]=(-4.30f+wrist_offset)*RAD_PER_DEG;
    approach(5,6,true);
    assert(result.cycles==2000 && jog_j5_entry(&plan));
    assert(cmd("profile 5 + 6") && !on);
    pm[4]=(-14.26f+wrist_offset)*RAD_PER_DEG;
    assert(cmd("profile 5 + 6") && strstr(out,"sweep_complete") && !on);
    /* A fresh controller can start from this measured parked pose. */
    phase=IDLE;
    assert(!cmd("info") && strstr(out,"\"min_progress_deg\":0.01000"));
    approach(5,6,true);
    assert(result.cycles==2000 && jog_j5_entry(&plan));
    assert(!cmd("info") && strstr(out,"\"min_progress_deg\":0.01000") && out[strlen(out)-1]=='}');
    assert(cmd("profile 5 + 6") && !on);
    float prev_j4=pm[3];
    pm[4]=(8.82f+wrist_offset)*RAD_PER_DEG;
    assert(cmd("profile 5 + 6") && !on);
    pm[3]=2.27f*RAD_PER_DEG;
    assert(cmd("profile 5 + 1") && !on);
    approach(5,6,true);
    assert(result.cycles==2000 && result.disabled && result.last>9.98f);
    assert(cmd("profile 5 + 6") && !on);
    pm[4]=parked;
    assert(cmd("profile 5 + 6") && cmd("profile 5 + 1") && !on);
    pm[3]=prev_j4;
    struct jog_plan sweep;
    assert(jog_glide_init(&sweep,4,6));
    sweep.q0[4]=-3.54f*RAD_PER_DEG;
    sweep.pm0[4]=(3.54f+JOG_J5_ORIGIN_DEG)*RAD_PER_DEG;
    assert(jog_track_limit(&sweep)==2.f);
    for(int sign=-1;sign<=1;sign+=2) {
        const float ref=5.f*RAD_PER_DEG;
        motor.position=sweep.pm0[4]-ref;
        assert(!jog_check(&sweep,4,&motor,sweep.q0[4]+ref+sign*1.999f*RAD_PER_DEG,true,ref));
        motor.position=sweep.pm0[4]-ref-sign*2.001f*RAD_PER_DEG;
        assert(!strcmp(jog_motor_check(&sweep,4,&motor,true,ref),"tracking"));
        motor.position=sweep.pm0[4]-ref-sign*.15f*RAD_PER_DEG;
        assert(!strcmp(jog_check(&sweep,4,&motor,sweep.q0[4]+ref+sign*2.001f*RAD_PER_DEG,true,ref),"tracking"));
    }
    /* A bias on one reading must not mask stalled/reversed output or motor motion. */
    history[0]=(struct trace_tick){0};
    history[64]=(struct trace_tick){.ref=.32f,.drive={0,0,.31f}};
    history[64].output[4]=.68f;
    assert(!sweep_progress(64));
    history[64].output[4]=-.1f;
    assert(!sweep_progress(64)); /* no short-window minimum */
    history[64].output[4]=.85f;
    assert(!sweep_progress(64));
    history[64].output[4]=.8088f;
    history[64].drive[2]=.42318f;
    history[64].ref=.39364f;
    assert(!sweep_progress(64));
    history[64].output[4]=2.f;
    history[64].drive[2]=2.f;
    assert(!sweep_progress(64));
    history[64].output[4]=2.0001f;
    assert(!strcmp(sweep_progress(64),"rapid_motion"));
    history[64].output[4]=1.9999f;
    history[64].drive[2]=2.0001f;
    assert(!strcmp(sweep_progress(64),"rapid_motion"));
    history[64].output[4]=.32f;
    history[64].drive[2]=0;
    assert(!sweep_progress(64)); /* no short-window minimum */
    /* At 15672 ms the output had advanced 0.05482 deg in 1024 ms. */
    history[0]=(struct trace_tick){0};
    history[64]=(struct trace_tick){0};
    history[128]=(struct trace_tick){.ref=.43169f,.drive={0,0,.46169f}};
    history[128].output[4]=.05482f;
    assert(!sweep_progress(128));
    for(int which=0;which<2;which++){
        float *v=which ? &history[128].drive[2] : &history[128].output[4];
        *v=.00999f;
        assert(!strcmp(sweep_progress(128),"no_progress"));
        *v=.01f;
        assert(!sweep_progress(128));
    }
    /* Earlier J5 stop: 0.03832 deg net in the short window,
       0.05525 deg span, 0.22947 deg net across a full 1024 ms. */
    for (int i=0;i<=128;i++) history[i]=(struct trace_tick){0};
    history[0].output[4]=4.35353f;
    history[0].drive[2]=4.03806f;
    history[0].ref=4.02734f;
    history[64].ref=4.37707f;
    history[64].output[4]=4.54468f;
    history[64].drive[2]=4.44019f;
    for(int i=65;i<=128;i++) history[i].output[4]=4.583f;
    history[128].ref=4.7268f;
    history[128].drive[2]=4.62710f;
    assert(!sweep_progress(128));
    history[64].output[4]=4.583f;
    assert(!sweep_progress(128)); /* short stall with longer progress */
    history[64].output[4]=4.5917f;
    assert(!sweep_progress(128)); /* brief rebound */
    history[0].output[4]=4.583f;
    assert(!strcmp(sweep_progress(128),"no_progress"));
    history[0].output[4]=4.71f;
    assert(!strcmp(sweep_progress(128),"no_progress"));
    history[0].output[4]=4.35353f;
    history[0].drive[2]=4.62710f;
    assert(!strcmp(sweep_progress(128),"no_progress"));
    history[0].drive[2]=4.75f;
    assert(!strcmp(sweep_progress(128),"no_progress"));
    for(int which=0;which<2;which++){
        for(int sign=-1;sign<=1;sign+=2){
            history[0]=(struct trace_tick){0};
            history[64]=(struct trace_tick){.ref=.1f};
            float *v=which ? &history[64].drive[2] : &history[64].output[4];
            *v=sign*2.f;
            assert(!sweep_progress(64));
            *v=sign*2.0001f;
            assert(!strcmp(sweep_progress(64),"rapid_motion"));
        }
    }
    unsigned faults[]={FROZEN_OUTPUT,FREEZE_MIDWAY,STUCK,LOSE_MIDWAY,STOP};
    for(unsigned i=0;i<ARRAY_SIZE(faults);i++){
        pm[4]=parked;
        mode=faults[i];
        targets=0;
        assert(!cmd("profile 5 + 6"));
        snprintf(line,sizeof(line),"pulse %u 1",lease.token);
        assert(!cmd(line) && phase==RUN);
        next=now+16000;
        execute();
        assert(!on && phase==FAULT && result.disabled && result.cycles<1130);
        if(mode==FROZEN_OUTPUT || mode==FREEZE_MIDWAY){
            assert(!strcmp(result.reason,"no_progress") && result.max_lag<=(mode==FREEZE_MIDWAY?.71f:.36f));
            assert((result.cycles>1000)==(mode==FREEZE_MIDWAY));
            assert(result.cycles<=(mode==FREEZE_MIDWAY?1128:142));
        }
        if(mode==LOSE_MIDWAY)assert(result.cycles>=999 && result.cycles<1010);
        if(mode==STUCK)assert(!strcmp(result.reason,"command_effort") && result.cycles<200);
        assert(cmd("profile 5 + 6") && !on);
        mode=NORMAL;
        assert(!cmd("ack-fault") && !on);
    }
    wrist_offset=JOG_J5_ORIGIN_DEG-2.04f;
    pm[4]=(5.6f+wrist_offset)*RAD_PER_DEG;
    assert(cmd("profile 5 + 1") && !on);
    wrist_offset=JOG_J5_ORIGIN_DEG-1.90f;
    pm[4]=(5.6f+wrist_offset)*RAD_PER_DEG;
    mode=ENTRY_GAP;
    targets=0;
    assert(!cmd("profile 5 + 1"));
    snprintf(line,sizeof(line),"pulse %u 1",lease.token);
    assert(!cmd(line) && phase==RUN);
    next=now+16000;
    execute();
    assert(!on && phase==FAULT && result.disabled && result.axis==5);
    assert(!strcmp(result.reason,"cumulative_encoders") && result.gap_deg<.15f);
    assert(result.entry_peak>2.f && result.cycles==154 && history[154].mask==16);
    assert(!cmd("info") && strstr(out,"entry_peak_deg") && strstr(out,"cumulative_encoders"));
    assert(strstr(out,"\"entry_limit_deg\":2.00000") && strstr(out,"\"entry_track_deg\":0.35000"));
    assert(cmd("profile 5 + 1") && cmd("ack-fault") && phase==FAULT && !on);
}

// Independent simulated controllers, one per input row. No USB or CAN driver.
// Only the starting samples are measured. The active motor follows the
// encoded position exactly, with synthetic velocity and effort replies.
static int replay_j5(unsigned level) {
    mode=J5_REPLAY;
    selected=5;
    while(scanf("%f",&play_deg)==1) {
        assert(!on && play_deg>=0 && play_deg<=.5f);
        phase=IDLE;
        result=(struct result){0};
        enabled=disabled=targets=recorded=0;
        for(unsigned i=0;i<6;++i) {
            struct measured_axis *a=&measured[i];
            if(scanf("%f%f%f%f%f%u%u",&a->q_deg,&a->pm_rad,&a->mit_rad,
                     &a->speed,&a->effort,&a->motor_c,&a->mos_c)!=7) return 2;
            pm[i]=a->pm_rad;
            timeout_ticks[i]=2000;
        }
        struct jog_plan start;
        assert(jog_glide_init(&start,4,level));
        start.q0[4]=measured[4].q_deg*RAD_PER_DEG;
        printf("%d %d ",jog_entry_aligned(&start,start.q0[4],pm[4]),
               jog_entry_aligned(&start,start.q0[4],measured[4].mit_rad));
        if(cmd(level==6?"profile 5 + 6":"profile 5 + 1")) {
            assert(!on && !enabled && phase==IDLE);
            puts(out);
            continue;
        }
        char line[64];
        snprintf(line,sizeof(line),"pulse %u 1",lease.token);
        assert(!cmd(line) && phase==RUN);
        next=now+16000;
        execute();
        assert(!on && result.disabled && !writes && enabled==1 && disabled==1);
        assert(!cmd("info"));
        puts(out);
    }
    return feof(stdin)?0:2;
}

static void brake_checks(void) {
    struct jog_plan p;
    assert(jog_glide_init(&p,4,6));
    p.pm0[4]=-.248186f;
    /* The last STATUS frame of the J5 run, at 8896 ms. */
    struct dm_feedback fb={.state=1,.position=31855.f/65535*25-12.5f,
        .velocity=2038.f/4095*60-30,.torque=.12943f};
    struct jog_effort reject;
    uint8_t b[8],rest[8];
    struct m6_dm_axis *a=&axes[4].axis;
    assert(jog_pack(&p,a,&fb,JOG_TRACK,8904,b,&reject));
    assert(!reject.limit_nm && b[0]*256+b[1]==31859 && b[2]*16+(b[3]>>4)==2047);
    float velocity=fb.velocity;
    fb.velocity=0;
    assert(jog_pack(&p,a,&fb,JOG_TRACK,8904,rest,&reject) && !memcmp(b,rest,8));
    fb.velocity=velocity;
    fb.torque=p.effort_limit;
    assert(!jog_pack(&p,a,&fb,JOG_TRACK,8904,b,&reject));
    assert(!strcmp(jog_motor_check(&p,4,&fb,true,jog_delta(&p,8904)),"effort"));
    fb.torque=0;
    fb.velocity=-.161f;
    assert(!jog_pack(&p,a,&fb,JOG_TRACK,8904,b,&reject));
    assert(!strcmp(jog_motor_check(&p,4,&fb,true,jog_delta(&p,8904)),"velocity"));
    /* All six jog axes and both motor directions. Only velocity damping
       may extend the command budget, even on the highest gain profiles. */
    for(unsigned j=0;j<6;j++) {
        struct jog_plan test;
        struct m6_dm_axis *axis=&axes[j].axis;
        for(int dir=-1;dir<=1;dir+=2){
            assert(jog_plan_init(&test,j,dir,1));
            struct dm_feedback moving={.state=1};
            uint8_t raw[8];
            moving.position=axis->sign*jog_delta(&test,640);
            assert(jog_pack(&test,axis,&moving,JOG_TRACK,640,raw,NULL));
            float want=(raw[0]*256+raw[1])*(25.f/65535.f)-12.5f;
            float sign=axis->sign*dir;
            moving.position=want+sign*.85f*test.effort_limit/test.kp;
            moving.velocity=sign*.14f;
            assert(jog_pack(&test,axis,&moving,JOG_TRACK,640,b,&reject));
            assert(!memcmp(b,raw,8));
            moving.torque=-sign*test.effort_limit;
            assert(!jog_pack(&test,axis,&moving,JOG_TRACK,640,b,&reject));
            moving.torque=0;
            moving.position=want-sign*2.3f*test.effort_limit/test.kp;
            assert(!jog_pack(&test,axis,&moving,JOG_TRACK,640,b,&reject));
            assert(reject.limit_nm==test.effort_limit);
            moving.velocity=0;
            assert(!jog_pack(&test,axis,&moving,JOG_TRACK,640,b,&reject));
        }
    }
    /* An opposing velocity alone cannot relax position/blocked-load checks. */
    float pos=31859.f*(25.f/65535.f)-12.5f;
    for(int sign=-1;sign<=1;sign+=2) {
        fb.position=pos+sign*.006f;
        fb.velocity=sign*.12f;
        assert(!jog_pack(&p,a,&fb,JOG_TRACK,8904,b,&reject));
        assert(reject.limit_nm==p.effort_limit);
        fb.velocity=0;
        assert(!jog_pack(&p,a,&fb,JOG_TRACK,8904,b,&reject));
        fb.position=pos+sign*.012f;
        fb.velocity=-sign*.12f;
        assert(!jog_pack(&p,a,&fb,JOG_TRACK,8904,b,&reject));
        fb.position=pos+sign*.002f;
        fb.velocity=sign*.14f;
        assert(jog_pack(&p,a,&fb,JOG_TRACK,8904,b,&reject));
        fb.position=pos+sign*.0045f;
        fb.velocity=sign*.05f;
        assert(!jog_pack(&p,a,&fb,JOG_TRACK,8904,b,&reject));
    }
}

static int replay_home(bool interactive) {
    setbuf(stdout,NULL);
    home_sim=true;
#ifdef M6_J6_CHECK
    assert(!cmd("info") && strstr(out,"\"j6_check\":true") && !enabled && !writes);
    selected=6;
#else
    assert(!cmd("info") && strstr(out,"\"home_steps\":true"));
#endif
    for(unsigned j=0;j<6;j++) {
        float q;
        assert(scanf("%f %f",&q,&home_offsets[j])==2);
        pm[j]=m6_dm_reference[j].sign*(q-home_offsets[j])*RAD_PER_DEG;
        timeout_ticks[j]=2000;
    }
    assert(cmd("homestp 1 + 1") && cmd("homestp 6 + 1") && cmd("homestp 3 - 3"));
    assert(cmd("homestp 2 + 4") && cmd("homestp 4 + 3") && cmd("homestp 5 + 6") && !enabled);
    if (interactive) {
        char line[80];
        while(fgets(line,sizeof(line),stdin)) {
            line[strcspn(line,"\r\n")]=0;
            if(!line[0]) continue;
#ifndef M6_J6_CHECK
            if(!strncmp(line,"homestp ",8)) {
                selected=line[8]-'0';
                targets=0;
            }
#endif
            cmd(line);
            if(phase==RUN) {
#ifdef M6_J6_CHECK
                assert(selected==6 && plan.index==5 && !enabled && !writes && !plan.advance);
#endif
                next=now+16000;
                execute();
                assert(!on && result.disabled==(mode!=FD_MISSING) && !cmd("info"));
#ifdef M6_J6_CHECK
                assert(enabled==1 && disabled==1 && !writes && !trial_allowed());
#endif
            }
            puts(out);
        }
        assert(!on && enabled==disabled);
        return 0;
    }
    unsigned level,failure;
    while(scanf("%u%u%u",&selected,&level,&failure)==3) {
        const unsigned cases[]={NORMAL,STOP,FROZEN_OUTPUT,STUCK,PASSIVE_SPEED,SPEED_REPEAT,
                                SPEED_HIGH,SPEED_MOVE,SPEED_TORQUE,SPEED_ECHO,SPEED_LAST};
        assert(failure<ARRAY_SIZE(cases));
        mode=cases[failure];
        targets=0;
        char line[64];
        snprintf(line,sizeof(line),"homestp %u + %u",selected,level);
        if(cmd(line)) {assert(!on);puts(out);return 2;}
        assert(!on && phase==READY && plan.home_leg && plan.index==selected-1);
        puts(out);
        snprintf(line,sizeof(line),"pulse %u 1",lease.token);
        assert(!cmd(line) && phase==RUN);
        next=now+16000;
        execute();
        assert(!on && result.disabled && !cmd("info"));
        puts(out);
        if(phase!=DONE) {
            assert(phase==FAULT && cmd("homestp 2 + 1") && !on);
            return 1;
        }
        assert(!cmd("state"));
        puts(out);
    }
    return 0;
}

int main(int argc, char **argv) {
    arm_start();
#ifdef M6_J6_CHECK
    if(argc==2 && !strcmp(argv[1],"--j6-loss")) {mode=LOST;return replay_home(true);}
    if(argc==2 && !strcmp(argv[1],"--j6-stop")) {mode=STOP;return replay_home(true);}
    if(argc==2 && !strcmp(argv[1],"--j6-no-fd")) {mode=FD_MISSING;return replay_home(true);}
#endif
    if(argc==2 && !strcmp(argv[1],"--j5-replay")) return replay_j5(1);
    if(argc==2 && !strcmp(argv[1],"--j5-sweep")) return replay_j5(6);
    if(argc==2 && !strcmp(argv[1],"--home")) return replay_home(false);
    if(argc==2 && !strcmp(argv[1],"--home-usb")) return replay_home(true);
    assert(argc==1);
    assert(!cmd("info") && strstr(out,"\"gap_limit_deg\":0.45000") && !enabled);
    assert(strstr(out,"\"brake_factor\":3") && strstr(out,"\"j5_brake_nm\":0.96000"));
    assert(strstr(out,"\"park_j4_deg\":2.27000") && strstr(out,"\"park_j5_deg\":-8.82000"));
    assert(strstr(out,"\"entry_limit_deg\":2.00000") && strstr(out,"\"entry_track_deg\":0.35000"));
    assert(!cmd("axis 3") && !writes && !enabled);
    assert(cmd("axis 0") && cmd("axis 7") && cmd("axis 3x"));
    assert(!cmd("timeout-status") && !writes && !enabled);
    assert(cmd("prepare 1 + 1") && !writes && !enabled);
    timeout_ticks[5]=1700;
    assert(cmd("set-timeout-100ms") && !writes && !enabled);
    timeout_ticks[5]=2000;
    assert(!cmd("set-timeout-100ms") && writes==5 && !enabled);
    assert(!cmd("set-timeout-100ms") && writes==5 && !enabled);
    assert(cmd("prepare 2 - 1") && !enabled && phase==IDLE);
    pm[5]=TEST_J6_CENTER*RAD_PER_DEG;
    assert(!cmd("prepare 2 - 1") && cmd("set-timeout-100ms") && !enabled && phase==IDLE);
    assert(!cmd("state") && !enabled);
    brake_checks();
    assert(cmd("prepare 7 + 1") && cmd("prepare 1 + 4") && cmd("prepare 1 + 1x"));
    assert(!cmd("prepare 1 + 1") && !cmd("estop") && !enabled && phase==IDLE);
    assert(!cmd("prepare 1 + 1"));
    now+=2100000;
    assert(!cmd("pulse 1 1") && !enabled && phase==IDLE);
    for(selected=1;selected<=6;selected++)
        for(unsigned level=0;level<=3;level++)
            for(int dir=-1;dir<=1;dir+=2) trial(dir,level);
    selected=5;
    mode=STUCK;
    trial(-1,1);
    for(mode=LOST;mode<=MISMATCH;mode++) trial(-1,1);
    assert(cmd("advance 3 + 1") && !on);
    pm[0]=pm[5]=-92*RAD_PER_DEG;
    assert(cmd("advance 1 + 1") && cmd("advance 6 + 1") && cmd("advance 3 - 1"));
    assert(cmd("advance 3 + 0") && cmd("advance 3 + 4") && cmd("advance 3 + 1x"));
    mode=NORMAL;
    for(unsigned id=2;id<=5;id++)
        for(unsigned level=1;level<=3;level++) approach(id,level,false);
    pm[2]=116.8f*RAD_PER_DEG;
    assert(cmd("advance 3 + 1") && !on);
    pm[2]=1.f*RAD_PER_DEG;
    for(mode=STUCK;mode<=WRONG;mode++)approach(3,2,false);
    assert(cmd("profile 1 + 1") && cmd("profile 6 + 1") && cmd("profile 3 - 2"));
    assert(cmd("profile 3 + 0") && cmd("profile 3 + 6") && cmd("profile 2 + 12"));
    assert(cmd("profile 4 + 3") && cmd("profile 5 + 4") && cmd("profile 3 + 5 ") && !on);
    mode=NORMAL;
    for(unsigned id=2;id<=5;id++) {
        for(unsigned level=1;level<=(id<=3?5:id==4?2:3);level++){
            pm[1]=8*RAD_PER_DEG;pm[2]=16*RAD_PER_DEG;pm[3]=-RAD_PER_DEG;pm[4]=-13*RAD_PER_DEG;
            approach(id,level,true);
            assert(result.cruise_ticks==(plan.ramp_ms-1200)/JOG_TICK_MS);
        }
    }
    pm[2]=111.2f*RAD_PER_DEG;
    assert(cmd("profile 3 + 5") && !on);
    pm[2]=16*RAD_PER_DEG;
    for(mode=STUCK;mode<=DELAY;mode++)approach(3,4,true);
    mode=MISMATCH;approach(3,5,true);
    mode=PASSIVE_SPEED;approach(3,3,true);
    selected=6;
    for(mode=PAIRED_LAG;mode<=BAD_ACK;mode++) {
        pm[5]=TEST_J6_CENTER*RAD_PER_DEG;
        trial(-1,3);
    }
    mode=FROZEN_OUTPUT;
    for(selected=1;selected<=6;selected++) {
        for(int dir=-1;dir<=1;dir+=2) {
            memset(pm,0,sizeof(pm));
            pm[5]=TEST_J6_CENTER*RAD_PER_DEG;
            trial(dir,1);
        }
    }
    wrist_home();
}
"""
)


def build_mock(d, *, j6_check=False):
    root = Path(__file__).resolve().parents[1]
    for name in (
        "app.h",
        "soc.h",
        "zephyr/drivers/can.h",
        "zephyr/kernel.h",
        "zephyr/random/random.h",
        "zephyr/shell/shell.h",
    ):
        (d / name).parent.mkdir(parents=True, exist_ok=True)
        (d / name).touch()
    (d / "trial.c").write_text(HARNESS)
    subprocess.run(
        [
            "cc",
            "-std=c11",
            "-Wall",
            "-Werror",
            *(["-DM6_J6_CHECK=1"] if j6_check else []),
            "-I" + str(d),
            "-Ifirmware/src",
            "-Icore",
            "-Imotor",
            "-I../../VectorSpin/src",
            "-I../../digital_twin/c_kinematics/include",
            str(d / "trial.c"),
            "motor/wrist_guard.c",
            "motor/fixture.c",
            "motor/jog.c",
            "motor/dm.c",
            "../../VectorSpin/src/damiao_protocol.c",
            "core/lift_codes.c",
            "core/motion.c",
            "core/workcell.c",
            "../../digital_twin/c_kinematics/src/arm_kinematics.c",
            "-lm",
            "-o",
            str(d / "trial"),
        ],
        check=True,
        cwd=root,
    )
    return d / "trial"


class JogTests(unittest.TestCase):
    def test_jog(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            subprocess.run([str(build_mock(d))], check=True, timeout=15, cwd=d)
