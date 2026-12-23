"""编译真实台架轨迹，用理想跟踪、卡滞和中断验证状态机。"""
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess

root = Path(__file__).resolve().parents[1]
source = root / "chassis/application/debug_mode"
code = r"""
#include "recovery_path.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static RecoveryLeg m[2];
static unsigned now;
static void follow(void) {
    for (int i=0;i<2;i++) {
        m[i].l=rec_target[i].l;
        m[i].a=rec_target[i].a;
    }
}
static int tick(int sw) {return RecoveryStep(now++,sw,OK_REC,m);}
static void begin(float l,float a,float r,float b) {
    m[0]=(RecoveryLeg){l,a,0,0};m[1]=(RecoveryLeg){r,b,0,0};
    assert(!tick(REC_UP));
    assert(rec_state==PARKED);
    assert(tick(REC_DOWN) && rec_state==RETRACT);
}
static void park(int reverse) {
    assert(tick(REC_UP) && rec_state==PARK_RELEASE);
    for(int t=0;t<16000;t++) {
        int active=tick(reverse?REC_DOWN:REC_UP);
        if(!active) break;
        for(int i=0;i<2;i++) {
            if(rec_state==PARK_RELEASE) {
                assert(rec_progress>=0 && rec_progress<=1);
                assert(fabsf(rec_target[i].l-m[i].l)<=0.0002001f);
            }
            assert(fabsf(rec_target[i].a-m[i].a)<=0.006201f);
        }
        follow();
    }
    assert(rec_state==(reverse?WAIT_ARM:PARKED));
    if(reverse) assert(!tick(REC_DOWN));
}
int main(void) {
    m[0].l=m[1].l=0.38f;
    assert(!tick(REC_DOWN) && rec_state==WAIT_ARM);
    // 两腿反馈更新速率不一致，验证公共进度仍能收敛。
    begin(0.38f,-1.570796f,0.29f,-2.0f);
    for(int t=0;t<8001 && rec_state==RETRACT;t++) {
        assert(tick(REC_DOWN));
        for(int i=0;i<2;i++) {
            float k=i?0.05f:0.2f;
            m[i].a+=k*(rec_target[i].a-m[i].a);
            m[i].l+=k*(rec_target[i].l-m[i].l);
        }
    }
    assert(rec_state==HOLD);
    follow();
    park(0);
    int worst=0;
    for(int i=0;i<=24;i++) for(int j=0;j<=20;j++) {
        begin(0.106f+i*0.012f,-j*0.15f,0.38f-i*0.011f,-1.57f);
        float offset[2];
        for(int k=0;k<2;k++)offset[k]=fmaxf(0,m[k].l*cosf(m[k].a)-REC_HEIGHT);
        int t=0;
        while(rec_state==RETRACT && t++<8001) {
            assert(tick(REC_DOWN));
            for(int k=0;k<2;k++) {
                assert(fabsf(rec_target[k].l-m[k].l)<=0.000601f);
                assert(fabsf(rec_target[k].a-m[k].a)<=0.006201f);
                // 初始几何偏差仅在起点存在，随公共进度消除。
                float bound=REC_HEIGHT+offset[k]*(1-rec_progress);
                assert(rec_target[k].l*cosf(rec_target[k].a)<=bound+1e-6f);
            }
            follow();
        }
        assert(rec_state==HOLD);
        if(t>worst)worst=t;
        for(int t=0;t<30;t++)assert(tick(REC_DOWN)&&rec_state==HOLD);
        park(i==0);
    }
    printf("525 cycles OK; ideal max %d ticks\n",worst);
    for(int t=0;t<900;t+=25) {
        begin(0.38f,-2.4f,0.25f,0.8f);
        for(int k=0;k<t;k++) {assert(tick(REC_DOWN));follow();}
        park(1);
    }
    begin(0.38f,-1.57f,0.38f,-1.57f);
    for(int t=0;t<2000;t++)assert(tick(REC_DOWN));
    assert(rec_state==HOLD && rec_progress==1);
    assert(!tick(0) && rec_state==FAULT && rec_fault==LINK_LOST_REC);
    assert(!tick(REC_DOWN));
    begin(0.38f,-1.57f,0.38f,-1.57f);
    assert(!RecoveryStep(now++,REC_DOWN,JOINT_OFFLINE,m));
    assert(!tick(REC_DOWN));
    begin(0.38f,-1.57f,0.38f,-1.57f);
    m[1].l=NAN;
    assert(!tick(REC_DOWN) && rec_fault==BAD_POSE);
    // 复现实车左侧初始几何偏差，反馈不动也应推进参考。
    begin(0.380f,-1.2668f,0.3805f,-1.2977f);
    assert(tick(REC_DOWN) && rec_target[0].a>m[0].a && rec_target[1].a>m[1].a);
    for(int t=0;t<9000;t++)assert(tick(REC_DOWN));
    assert(rec_state==HOLD && rec_fault==OK_REC);
    m[0].l=0.359f;
    assert(tick(REC_UP));
    for(int t=0;t<9000;t++)assert(tick(REC_UP));
    assert(rec_state==PARK_RELEASE && rec_target[0].l==REC_LONG);
    assert(fabsf(REC_LONG*cosf(rec_target[0].a)-(REC_HEIGHT-rec_ground_gap))<1e-5f);
    m[0].l=0.360f;
    assert(!tick(REC_UP) && rec_state==PARKED);
    puts("uninterrupted references, release, link, joint and NaN checks OK");
}
"""
with TemporaryDirectory() as tmp:
    main = Path(tmp) / "main.c"
    main.write_text(code, encoding="utf8")
    exe = Path(tmp) / "run.exe"
    subprocess.run(["gcc", "-std=c11", "-Wall", "-Werror", "-I", source,
                    main, source / "recovery_path.c", "-lm", "-o", exe], check=True)
    subprocess.run([exe], check=True)
