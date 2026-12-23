"""用正式状态机与轨迹源码检查低位切入、升腿及停车。无需板卡。"""
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess

app = Path(__file__).resolve().parents[1] / "chassis/application"
src = app / "chassis"
def read(name):
    return (src/name).read_text(encoding="utf-8-sig")

def body(name):
    return "\n".join(line for line in read(name).splitlines() if not line.startswith("#include"))

lqr = read("LQR.c")
code = r"""
#include <stdint.h>
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "balance.h"
#include "chassis_recovery.h"
#include "chassis_friction.h"
#include "chassis_ground.h"
#define PI 3.14159265359f
#define LIMIT_MIN_MAX(x,l,h) x=fmaxf(l,fminf(h,x))
#define CHASSIS_ZERO_FORCE 0
#define STEP_LEG_READY 1
struct { int phase; } step_leg_motion[2];
static float WrapPi(float x){return remainderf(x,2*PI);}
static float ChaseReferenceSpeed(float a,float b,float c,float d){return 0;}
static int grf_reset;
static void GRF_RestartAirDelay(void){grf_reset++;}
static void GRF_ClearAirState(void){}
volatile LegFrictionPlan_s plan_l,plan_r;
volatile float leg_len_cmd_ramp=0.25f;
float switch_length_step;
ten_balance_observation ten_balance_observe;
ten_balance_target ten_targets;
volatile uint8_t lqr_k_band=5;
typedef enum {CHASSIS_PARK_RUN,CHASSIS_PARK_REQUEST,CHASSIS_PARK_LINK_LOST} chassis_park_cmd_e;
""" + lqr[lqr.index("static const float band_edge"):lqr.index("static float (*const K_sets")] + """
static void schedule(float L_avg){
""" + lqr[lqr.index("    while (lqr_k_band <"):lqr.index("    float (*K)[10]")] + "}\n"
code += body("chassis_park.h")+"\n"+body("chassis_park.c")+"\n"+body("chassis_recovery.c")
code += r"""
static void pose(float l,float a){
    ten_balance_observe.l_leg_length=ten_balance_observe.r_leg_length=l;
    ten_balance_observe.l_theta=ten_balance_observe.r_theta=a;
}
static void tick(void) {
    Recovery_Update(0,0,ten_balance_observe.l_theta,ten_balance_observe.r_theta,1);
}
int main(void){
    Recovery_RestartDetect();
    pose(.38f,-1.27f);
    for(int i=0;i<50;i++)tick();
    assert(prone_rec_state==PRS_PUSH && rec_ground_rise && rec_state==PLAN);
    RecoveryLeg m[2]={{.38f,-1.27f,0,0},{.38f,-1.30f,0,0}};
    assert(RecoveryPath_Start(RETRACT,0,m));
    for(int t=1;t<2000 && rec_state!=HOLD;t++)RecoveryPath_Advance(t,m);
    assert(rec_state==HOLD);
    tick(); assert(prone_rec_state==PRS_PUSH);
    pose(.106f,-.5f);tick();assert(prone_rec_state==PRS_PUSH);
    pose(.106f,.02f);tick();
    assert(prone_rec_state==PRS_LQR_RAMP && grf_reset==1 && lqr_k_band==0);
    assert(ten_targets.l_theta_target==-.05f && ten_targets.r_theta_target==-.05f);
    assert(rec2_ramp>0 && rec2_ramp<.003f);
    for(int i=1;i<400;i++){assert(ten_targets.l_leg_length_target==REC_HEIGHT);tick();}
    assert(prone_rec_state==PRS_DONE && rec2_ramp==1);
    tick();assert(fabsf(ten_targets.l_leg_length_target-.1062f)<1e-6f);
    assert(rec6_anchor && !lift_top && ten_targets.l_theta_target==-.05f);
    rec_theta_offset_rad = -.04f;
    tick();
    assert(ten_targets.l_theta_target==-.04f && ten_targets.r_theta_target==-.04f);
    rec_theta_offset_rad = -.05f;
    for(int i=0;i<740;i++)tick();
    assert(!rec_ground_rise && ten_targets.l_theta_target==0 && ten_targets.r_theta_target==0);
    // 到顶后俯仰尚未回正，仍保持起立参考，重锚当拍释放。
    rec_ground_rise=1; rec6_anchor=0; ten_balance_observe.phi=.15f;
    tick();
    assert(lift_top && !rec6_anchor && ten_targets.r_theta_target==-.05f);
    ten_balance_observe.phi=0;
    tick();
    assert(rec6_anchor && !rec_ground_rise && ten_targets.l_theta_target==0 && ten_targets.r_theta_target==0);
    assert(lift_top && rec6_anchor && ten_targets.l_leg_length_target==.25f);
    schedule(.125f);assert(lqr_k_band==1);
    schedule(.150f);assert(lqr_k_band==2);
    schedule(.400f);assert(lqr_k_band==7);
    schedule(.100f);assert(lqr_k_band==0);
    ChassisParkInput_s in={.command=CHASSIS_PARK_REQUEST,.length={.25f,.25f},
                           .can_balance=1,.feedback_ready=1};
    ChassisParkReference_s ref;
    for(int t=0;t<800;t++){
        in.now_ms=t;ChassisPark_Update(&in,&ref);
        if(chassis_park_state==CHASSIS_PARK_RELEASING)break;
        assert(chassis_park_state==CHASSIS_PARK_RETRACTING);
        for(int j=0;j<2;j++)in.length[j]=ref.length[j];
    }
    assert(chassis_park_state==CHASSIS_PARK_RELEASING && in.length[0]==REC_HEIGHT);
    for(int j=0;j<2;j++)m[j]=(RecoveryLeg){REC_HEIGHT,0,0,0};
    assert(RecoveryPath_Start(PARK_RELEASE,0,m));
    int done=0;
    for(int t=1;t<2500&&!done;t++){
        done=RecoveryPath_Advance(t,m);
        for(int j=0;j<2;j++) {m[j].l=rec_target[j].l;m[j].a=rec_target[j].a;}
    }
    assert(done && m[0].l>=.36f && m[1].l>=.36f);
    Recovery_RestartDetect();pose(.11f,0);
    for(int i=0;i<50;i++)tick();
    assert(prone_rec_state==PRS_QUICK && !rec_ground_rise);
    Recovery_RestartDetect();pose(.25f,0);
    for(int i=0;i<50;i++)tick();
    assert(prone_rec_state==PRS_DONE && !rec_ground_rise);
    Recovery_RestartDetect();
    for(int i=0;i<50;i++)Recovery_Update(1.4f,0,0,0,1);
    assert(prone_rec_state==PRS_FLIP && !rec_ground_rise);
    puts("S0/S3, actual takeover, 400 ms ramp, lift, bands, park, folded/upright/flip OK");
}
"""
with TemporaryDirectory() as tmp:
    p=Path(tmp)/"formal.c"
    p.write_text(code,encoding="utf8")
    exe=p.with_suffix(".exe")
    subprocess.run(["gcc","-std=c11","-Wall","-Werror","-I",src,p,
                    app/"debug_mode/recovery_path.c","-lm","-o",exe],check=True)
    subprocess.run([exe],check=True)
