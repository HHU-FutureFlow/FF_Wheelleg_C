import test_dm_motor as motor
from test_dm_motor import root

def run(code, paths):
    original = motor.stubs
    try:
        motor.stubs = original.replace('Kd,DeadBand;', 'Kd,DeadBand,Derivative_LPF_RC,Last_Measure;')
        motor.run('#define PID_DerivativeFilter 64\n'+code, paths)
    finally:
        motor.stubs = original

def exercise(bench):
    for axis,board in [('pitch','gimbal'),('yaw','chassis')]:
        app=root/board/'application'
        code = r'''
static int hcan1,hcan2,remote=1,alive=1;
static float rate=0.5f;
static int stopped=1;
#define RobotCMDPitchStopped() stopped
static unsigned tick;
#define DWT_GetTimeline_ms() tick
#define DaemonIsOnline(x) alive
#define RobotCMDPitchPermitted() remote
static float RobotCMDPitchRate(void){ return rate; }
static int ChassisYawCommand(float *p,uint8_t *park){ *park=stopped; *p=rate; return remote; }
#include "dm4310_config.h"
const DMMotorRange_s dm4310_range={12.5f,30,10};
const uint8_t dm4310_calibrated=1; // simulated controller only
'''
        code += '#define GIMBAL_BENCH '+str(int(bench))+'\n'
        if axis=='pitch':
            code += '#include "pitch_filter.c"\n'
        if axis=='pitch':
            code += r"""
#define HAL_GetTick() tick
#define __get_PRIMASK() 0u
#define __disable_irq() ((void)0)
#define __set_PRIMASK(mask) ((void)(mask))
#include "pitch_imu.c"
#if GIMBAL_BENCH
#include "pitch_alignment.c"
#endif
"""
        if axis=='yaw':
            # 从固件头文件提取同一 WrapPi 实现，主机桩不加载 STM32 头。
            lib = (root/'chassis/modules/algorithm/user_lib.h').read_text(encoding='utf8')
            start = lib.index('static inline float LowPassStep(')
            code += lib[start:lib.index('}', start)+1] + '\n'
            start = lib.index('static inline float WrapPi(')
            code += lib[start:lib.index('}', start)+1] + '\n'
            code += r"""
#define __get_PRIMASK() 0u
#define __disable_irq() ((void)0)
#define __set_PRIMASK(mask) ((void)(mask))
#include "yaw_position.c"
#include "gimbal_imu_rx.h"
volatile uint8_t gimbal_imu_online=1;
uint8_t gimbal_imu_restarted;
volatile float yaw_imu_angle;
#if GIMBAL_BENCH
volatile uint8_t yaw_angle_source=1,yaw_speed_source=1;
volatile uint16_t gimbal_imu_seq;
volatile float yaw_imu_angle_deg,yaw_imu_speed,yaw_imu_speed_filtered;
#include "yaw_alignment.c"
#else
volatile float yaw_imu_angle_deg,yaw_imu_speed_filtered;
#endif
"""
        if bench:
            code += 'static int vision_ok;\n'
            code += ('uint8_t VisionPitchTarget(float *t){*t=.04f;return vision_ok;}\n' if axis=='pitch'
                     else 'uint8_t VisionYawTarget(float f,float *t){*t=.04f;return vision_ok;}\n')
            code += '#include "gimbal_wave.c"\n#include "AX_ident.c"\n#include "AX_test.c"\n'
        code += r'''
#include "AX_compensation.c"
#include "gimbal_AX.c"
static int fresh=1;
static float imu_pitch=0;
static void step(void){
 tick+=2;
#if defined(TEST_PITCH) && !GIMBAL_BENCH
 if(fresh)PitchImuPublish(-imu_pitch,0,1);
#endif
 GimbalNAMEControl();
}
int main(void){
 GimbalNAMEInit();
 DMMotorInstance *m=AX_motor;
'''
        if axis=='yaw':
            code += r'''
#if GIMBAL_BENCH
 m->measure.init_flag=1;
 m->measure.position=m->measure.total_position=yaw_zero_angle;
 m->measure.velocity=.1f;
 yaw_imu_angle_deg=60; yaw_imu_speed=.9f; yaw_imu_speed_filtered=.3f;
 for(int a=0;a<=1;a++)for(int s=0;s<=1;s++){
    yaw_angle_source=a; yaw_speed_source=s;
    yaw_bench_run=0; step();
    yaw_bench_run=1; step();step();step();
    assert(fabsf(yaw_target_angle-a*PI/3)<1e-5f);
    yaw_imu_angle_deg=66; step();
    float ref=-a*yaw_angle_kp*PI/30, v=s?.3f:.1f;
    assert(fabsf(yaw_feedback_angle_deg-a*66)<1e-4f);
    assert(fabsf(yaw_angle_err_deg+6*a)<1e-4f);
    assert(fabsf(yaw_feedback_speed_deg-v*57.29578f)<1e-4f);
    assert(fabsf(yaw_speed_ref-ref)<1e-5f);
    assert(fabsf(yaw_speed_ref_deg-ref*57.29577951f)<1e-3f);
    assert(fabsf(yaw_pid_torque-yaw_speed_kp*(ref-v))<1e-5f);
    yaw_imu_angle_deg=60;
 }
 yaw_bench_run=0; step(); assert(yaw_angle_err_deg==0);
 yaw_angle_source=yaw_speed_source=0;
 m->measure.velocity=0; step();
#endif
 // 台架解锁保持当前位置，正式版按最短偏角回正。两版都须跨车尾及 25 rad 量程边界。
 for(int dir=-1;dir<=1;dir+=2){
    YawPositionReset();
    remote=0;stopped=1;rate=0;m->measure.init_flag=1;
    float begin=yaw_zero_angle+dir*PI/2;
    m->measure.position=m->measure.total_position=begin;
    step();assert(yaw_position_valid && yaw_history_valid && yaw_net_turns==0);
    assert(fabsf(yaw_relative_angle-dir*PI/2)<1e-5f);
#if GIMBAL_BENCH
    yaw_bench_run=1;
#else
    stopped=0;remote=1;
    yaw_imu_angle=dir*(2*PI+.2f);
    step();
    assert(fabsf(yaw_target_angle-(yaw_imu_angle-dir*PI/2))<1e-5f);
    assert(m->stop_flag==MOTOR_STOP && yaw_rate_ff_output==0);
#endif
    step();step();step();
#if GIMBAL_BENCH
    assert(fabsf(m->pid_ref)<1e-5f);
#else
    assert(dir*m->pid_ref<0 && fabsf(m->pid_ref)<=3 && yaw_rate_ff_output==0);
    gimbal_imu_online=0;step();assert(m->stop_flag==MOTOR_STOP);
    yaw_imu_angle=dir*.4f;gimbal_imu_online=1;step();step();
    assert(yaw_target_angle==yaw_imu_angle && !yaw_rate_ff_output);
    remote=0;step();assert(m->stop_flag==MOTOR_STOP);
    remote=1; yaw_imu_angle=dir*1.5f;step();step();
    assert(yaw_target_angle==yaw_imu_angle && !yaw_rate_ff_output);
    yaw_imu_speed_filtered=NAN;step();assert(m->stop_flag==MOTOR_STOP);
    yaw_imu_speed_filtered=0;step();step();assert(yaw_target_angle==yaw_imu_angle);
    gimbal_imu_restarted=1; yaw_imu_angle=dir*2.f;step();
    assert(m->stop_flag==MOTOR_STOP && yaw_target_angle==yaw_imu_angle);
    gimbal_imu_restarted=0;
#endif
    rate=dir;
    for(int i=1;i<=10000;i++){
        float total=begin+dir*i*.002f;
        m->measure.total_position=total;
        m->measure.position=total-25*roundf(total/25);
        step();
        assert(yaw_position_valid && m->stop_flag!=MOTOR_STOP);
        assert(fabsf(yaw_actual_angle-dir*(PI/2+i*.002f))<1e-4f);
        assert(fabsf(yaw_relative_angle)<=PI+.0001f);
    }
    assert(yaw_net_turns==dir*3 && fabsf(yaw_net_angle-dir*20)<1e-4f);
#if GIMBAL_BENCH
    assert(fabsf(yaw_target_angle-dir*PI/2)<1e-4f);
    yaw_bench_run=0;
#else
    assert(dir*yaw_target_angle>21);
#endif
    remote=0;step();assert(yaw_history_valid && yaw_net_turns==dir*3);
    alive=0;step();assert(!yaw_position_valid && !yaw_history_valid);
    alive=1;m->measure.position=yaw_zero_angle-.3f;
    m->measure.total_position=m->measure.position+25;
    step();assert(yaw_position_valid && !yaw_history_valid);
    assert(fabsf(yaw_relative_angle+.3f)<1e-4f);
    m->measure.total_position+=2;step();assert(!yaw_position_valid);
    step();assert(yaw_position_valid);
 }
#if !GIMBAL_BENCH
 // 机械偏角越过半圈时，回正目标仍在最近的 IMU 分支，不能追赶另一整圈。
 for(int dir=-1;dir<=1;dir+=2){
    YawPositionReset();remote=0;stopped=1;rate=0;
    m->measure.position=m->measure.total_position=yaw_zero_angle+dir*(PI+.02f);
    yaw_imu_angle=dir*12.5f;step();
    stopped=0;remote=1;step();
    assert(fabsf(yaw_target_angle-yaw_imu_angle-dir*(PI-.02f))<1e-5f);
    const float hold=yaw_target_angle;
    yaw_imu_angle+=.2f;step();step();assert(yaw_target_angle==hold);
 }
#endif
 YawPositionReset();stopped=0;remote=1;rate=.5f;
 m->measure.init_flag=0;
'''
        code += r'''
 step();assert(m->stop_flag==MOTOR_STOP);
 m->measure.init_flag=1;m->measure.position=m->measure.total_position=AX_zero_angle;
#if GIMBAL_BENCH
 for(int i=0;i<5;i++)step();
 assert(m->stop_flag==MOTOR_STOP);
 PITCH_FEEDBACK_TEST
 remote=0;rate=0;AX_bench_run=1;
 for(int i=0;i<5;i++)step();
 assert(m->stop_flag!=MOTOR_STOP && fabsf(AX_target_angle)<1e-5f);
 AX_vision_enable=1;step();assert(m->stop_flag==MOTOR_STOP);
 vision_ok=1;step();step();step();
 assert(m->stop_flag!=MOTOR_STOP && fabsf(AX_target_angle-.04f)<1e-5f);
 AX_wave_enable=1;step();assert(AX_test_conflict && m->stop_flag==MOTOR_STOP);
 AX_wave_enable=0;step();step();assert(m->stop_flag!=MOTOR_STOP);
 vision_ok=0;step();assert(m->stop_flag==MOTOR_STOP);
 AX_vision_enable=0;
 AX_bench_run=0;step();assert(m->stop_flag==MOTOR_STOP);
 AX_bench_run=1;
 // 单独验证补偿项前记录已整定的台架默认值，再置零隔离各项。
 CHECK_DEFAULTS
#ifndef TEST_PITCH
 assert(yaw_rate_ff_enable==1 && yaw_rate_ff_gain==.39f && yaw_rate_ff_max==5 && yaw_rate_ff_lpf_hz==200);
 assert(yaw_ff_velocity==.04f && yaw_ff_inertia==.04f && yaw_ff_accel_enable);
 yaw_ff_velocity=yaw_ff_inertia=0;
 yaw_rate_ff_gain=0; yaw_rate_ff_max=2; yaw_rate_ff_lpf_hz=15;
 assert(!YawRateFFUpdate(50,1));
 assert(!YawRateFFUpdate(51,1) && yaw_rate_ff_filtered>0 && yaw_rate_ff_output==0);
 YawRateFFReset();
 yaw_rate_ff_gain=.5f;
 yaw_rate_ff_enable=1;
 assert(!YawRateFFUpdate(100,1));
 float pulse=YawRateFFUpdate(102,1);
 assert(fabsf(pulse-(1-expf(-2*PI*15*.002f)))<1e-5f && yaw_rate_ff_raw>990);
 assert(YawRateFFUpdate(102,1)<pulse);
 assert(!YawRateFFUpdate(-4,0));
 for(int i=1;i<=80;i++)YawRateFFUpdate(-4-.002f*i,0);
 assert(fabsf(yaw_rate_ff_output+.5f)<.001f);
 assert(!YawRateFFUpdate(NAN,0) && !YawRateFFUpdate(1,0));
 yaw_rate_ff_enable=0;assert(!YawRateFFUpdate(2,0));
 yaw_angle_ff_gain=0; yaw_leso_enable=0; yaw_leso_gain=0;
 assert(YawAngleFeedforward(0,1,1)==0);
 yaw_angle_ff_gain=.5f;
 assert(fabsf(YawAngleFeedforward(0,1,1)-.5f*(yaw_ff_pos_cos+yaw_ff_pos_cos2))<1e-6f);
 assert(fabsf(YawAngleFeedforward(PI/2,-1,1)-.5f*(yaw_ff_neg_sin-yaw_ff_neg_cos2))<1e-6f);
 assert(!YawAngleFeedforward(0,1,0) && !YawAngleFeedforward(0,0,1));
 yaw_angle_ff_gain=0;
 yaw_leso_enable=1;
 assert(!YawLesoUpdate(1,1,1));
 for(int i=0;i<400;i++){
    YawLesoRecord(.5f,.3f);
    assert(!YawLesoUpdate(1,1,1));
 }
 assert(fabsf(yaw_leso_disturbance+.2f)<1e-4f);
 yaw_leso_torque_max=.15f; yaw_leso_gain=1;
 assert(fabsf(YawLesoUpdate(1,1,1)-.15f)<1e-5f);
 assert(!YawLesoUpdate(1,0,1) && !yaw_leso_disturbance);
 assert(!YawLesoUpdate(1,0,0) && !initialized);
 assert(!YawLesoUpdate(NAN,1,1) && !initialized);
 yaw_leso_enable=0; yaw_leso_gain=0;
#endif
 AX_ff_friction=0; AX_ff_kick_torque=0;
 AX_ff_g_sin=AX_ff_g_cos=0;
#else
#ifdef TEST_PITCH
 assert(pitch_angle_kp==10 && pitch_speed_kp==.5f && pitch_speed_ki==.021f && pitch_speed_kd==.0021f);
 assert(pitch_angle_max_speed==2 && pitch_sign==-1 && pitch_zero_angle==-2.682f);
 assert(pitch_torque_max==2 && pitch_limit_min==-.56119f && pitch_limit_max==.62520f);
 assert(pitch_ff_inertia==0 && pitch_brake_inertia==.0118f && pitch_brake_load==.47f);
 assert(pitch_ff_g_cos==-.15f && pitch_ff_g_sin==-.15f && pitch_ff_friction==.255f);
 stopped=0;rate=0;imu_pitch=8;
 step();assert(pitch_target_angle==0 && m->stop_flag==MOTOR_STOP);
 step();assert(m->pid_ref>0 && m->pid_ref<=2);
 fresh=0;tick+=10;step();assert(m->stop_flag==MOTOR_STOP);
 fresh=1;imu_pitch=12;step();step();assert(fabsf(pitch_target_angle-12*PI/180)<1e-5f);
 remote=0;step();remote=1;imu_pitch=-4;step();step();
 assert(fabsf(pitch_target_angle+4*PI/180)<1e-5f);
 for(int dir=-1;dir<=1;dir+=2){
    m->measure.total_position=dir>0?-3.3072f:-2.12081f;
    m->measure.velocity=-dir*.5f;step();
    assert(pitch_limit_brake && dir*m->pid_ref>0 && fabsf(m->pid_ref)<=2);
    m->measure.velocity=0;rate=dir;step();
    assert(dir*m->pid_ref>=0); // 到端点后不得继续外推
    rate=-dir;
    for(int j=0;j<40;j++)step();
    assert(dir*m->pid_ref>0); // 允许往行程内退回
    rate=0;
 }
 imu_pitch=NAN;step();assert(m->stop_flag==MOTOR_STOP);
 m->measure.velocity=0;m->measure.total_position=pitch_zero_angle;
 remote=0;stopped=1;step();stopped=0;remote=1;imu_pitch=0;rate=.5f;
#endif
 for(int i=0;i<50;i++)step();
 assert(m->stop_flag!=MOTOR_STOP&&isfinite(m->pid_ref)&&AX_target_angle>0);
 rate=0;float target=AX_target_angle;
 step();assert(AX_target_angle==target);
 rate=-1;step();assert(AX_target_angle<target);
 remote=0;step();assert(m->stop_flag==MOTOR_STOP);
 remote=1;
#endif
#if GIMBAL_BENCH
 NAMECompReset();
 assert(NAMEComp(.1f,.2f,.5f)==0);
 AX_reverse_torque=.2f;
 assert(fabsf(NAMEComp(0,0,-.5f)+.2f)<1e-5f);
 AX_reverse_torque=0; AX_brake_gain=.5f;
 assert(fabsf(NAMEComp(0,1,0)+.5f)<1e-5f);
 AX_brake_extra_max=.1f;
 assert(fabsf(NAMEComp(0,1,0)+.1f)<1e-5f);
 AX_brake_extra_max=AX_brake_gain=0;
 AX_ff_inertia=.01f;NAMECompReset();
 assert(NAMEComp(0,0,1)>0);
 AX_ff_inertia=0; NAMECompReset();
 AX_wave_enable=1; AX_wave_type=1; AX_wave_loop=0;
 AX_wave_speed_amp=0.4f; AX_wave_angle_amp=0.15f;
 AX_ramp_test=1;step();
 assert(AX_test_conflict && m->stop_flag==MOTOR_STOP);
 AX_ramp_test=0;
 for(int i=0;i<5;i++)step();
 assert(AX_wave_running && !AX_test_conflict && m->stop_flag!=MOTOR_STOP);
 assert(AX_debug_ff==0 && fabsf(SPEED_REF-0.4f)<1e-5f);
 const float first=m->pid_ref;
 AX_speed_kp*=2;step();assert(fabsf(m->pid_ref-2*first)<1e-5f);
 AX_ff_velocity=1;step();assert(fabsf(AX_debug_ff-AX_sign*0.4f)<1e-5f);
 AX_ff_velocity=0; AX_wave_speed_amp=50; AX_speed_kp=5;step();
#ifdef TEST_PITCH
 assert(fabsf(SPEED_REF-2.f)<1e-4f && fabsf(m->pid_ref-AX_sign*7)<1e-5f);
 pitch_angle_max_speed=50;step();
#else
 assert(fabsf(yaw_speed_ref-8.f)<1e-4f);
 yaw_speed_max=50;step();
#endif
 assert(fabsf(SPEED_REF-20.94f)<1e-4f && fabsf(m->pid_ref-AX_sign*7)<1e-5f);
 AX_wave_loop=1; step();assert(m->stop_flag==MOTOR_STOP);
 step();step();assert(fabsf(AX_target_angle-0.15f)<1e-4f);
#ifndef TEST_PITCH
 yaw_rate_ff_enable=1; step();assert(!yaw_rate_ff_output);
 yaw_wave_angle_amp=.16f;step();
 assert(yaw_rate_ff_output>0 && fabsf(yaw_speed_ref-(yaw_angle_kp*.16f+yaw_rate_ff_output))<1e-4f);
 yaw_speed_max=5; yaw_wave_angle_amp=1;step();
 assert(yaw_speed_ref==5 && yaw_rate_ff_output>0);
 yaw_wave_angle_amp=.15f; yaw_speed_max=50;
#endif
 AX_bench_run=0;step();assert(!AX_wave_running && m->stop_flag==MOTOR_STOP);
#ifndef TEST_PITCH
 assert(!yaw_rate_ff_output); yaw_rate_ff_enable=0;
#endif
 tick+=4600;
 for(int i=1;i<=60;i++){
    float total=AX_zero_angle+AX_sign*CENTER*i/60;
    m->measure.total_position=total;
    m->measure.position=total-25*roundf(total/25);
    step();
 }
 AX_bench_run=1;
 step();step();step();
 assert(fabsf(AX_target_angle-CENTER-0.15f)<1e-4f);
 AX_wave_period=0;step();assert(m->stop_flag==MOTOR_STOP);
 AX_wave_period=2;AX_wave_type=2;step();step();step();
 assert(AX_wave_running && fabsf(AX_wave_value-CENTER)<0.005f);
 AX_wave_type=0;step();step();step();assert(AX_wave_running);
 AX_wave_enable=0;AX_ramp_test=1;step();assert(m->stop_flag==MOTOR_STOP);
 step();step();assert(!AX_wave_running);
 AX_ramp_test=0; NAMECompReset();
 assert(NAMEComp(.1f,.2f,.5f)==0);
 AX_reverse_torque=.2f;
 assert(fabsf(NAMEComp(0,0,-.5f)+.2f)<1e-5f);
 AX_reverse_torque=0; AX_brake_gain=.5f;
 assert(fabsf(NAMEComp(0,1,0)+.5f)<1e-5f);
 AX_brake_extra_max=.1f;
 assert(fabsf(NAMEComp(0,1,0)+.1f)<1e-5f);
 AX_brake_extra_max=AX_brake_gain=0;
 AX_ff_inertia=.01f;NAMECompReset();
 assert(NAMEComp(0,0,1)>0);
 AX_ff_inertia=0; NAMECompReset();
 AX_wave_enable=1; AX_wave_type=1;
 AX_wave_loop=0; AX_wave_speed_amp=1;
 step();step();step();
 BRAKE_TEST
#endif
 alive=0;step();assert(m->stop_flag==MOTOR_STOP);
 puts("NAME gates and reference OK");
}
'''
        if axis == 'pitch':
            code = '#define TEST_PITCH 1\n' + code
        code = code.replace('CHECK_DEFAULTS', 'assert(yaw_angle_kp==9.f && yaw_speed_kp==.74f && yaw_speed_ki==.18f && yaw_speed_kd==.0005f && yaw_speed_i_max==1.f && yaw_speed_max==8.f && yaw_wave_enable==0 && yaw_wave_loop==1 && yaw_wave_type==0 && yaw_wave_angle_amp==.1f && yaw_wave_speed_amp==.5f && yaw_wave_period==.125f && yaw_ff_friction==.27f && yaw_ff_kick_torque==.05f && yaw_angle_ff_gain==.3f && yaw_leso_enable==1 && yaw_leso_wo==60 && yaw_leso_gain==.62f && yaw_torque_max==7 && yaw_leso_torque_max==.5f);' if axis=='yaw' else '')
        code = code.replace('CENTER','0.1f' if axis=='pitch' else '15.0f')
        code = code.replace('SPEED_REF','pitch_debug_speed_ref' if axis=='pitch' else 'yaw_speed_ref')
        code = code.replace('PITCH_FEEDBACK_TEST', r"""
 assert(!pitch_bench_run && !pitch_wave_enable && pitch_wave_loop==1 && pitch_wave_type==0);
 assert(pitch_wave_speed_amp==.3f && pitch_wave_angle_amp==.15f && pitch_wave_period==1);
 assert(pitch_angle_kp==10 && !pitch_angle_ki && !pitch_angle_kd && pitch_angle_max_speed==2);
 assert(pitch_speed_kp==.5f && pitch_speed_ki==.021f && pitch_speed_kd==.0021f);
 assert(pitch_speed_i_max==2 && pitch_speed_d_tau==.001f);
 assert(pitch_ff_enable && pitch_ff_g_sin==-.15f && pitch_ff_g_cos==-.15f && pitch_ff_friction==.255f);
 assert(fabsf(PitchComp(0,0,.3f)-.105f)<1e-5f);
 PitchCompReset();
 assert(pitch_sign==-1 && pitch_imu_sign==-1 && pitch_angle_source==1 && pitch_speed_source==1);
 assert(!pitch_imu_online && pitch_zero_angle==-2.682f);
 pitch_bench_run=1;step();assert(!pitch_bench_run && m->stop_flag==MOTOR_STOP);
 for(int i=0;i<160;i++){PitchImuPublish(-5,0,1);step();}
 assert(pitch_align_valid && fabsf(pitch_plot_imu_deg)<.001f);
 assert(fabsf(PitchImuPublish(-5,-.2f,1)-5)<.001f);
 step();assert(pitch_imu_online && pitch_imu_speed==.2f && pitch_feedback_angle_deg==5);
 pitch_imu_zero_deg=2;step();assert(pitch_imu_angle_deg==7);
 pitch_imu_zero_deg=0;
 remote=0;rate=0;
 for(int a=0;a<=1;a++)for(int b=0;b<=1;b++){
    pitch_angle_source=a;pitch_speed_source=b;pitch_bench_run=0;
    m->measure.total_position=pitch_zero_angle-.1f;
    m->measure.velocity=0;
    PitchImuPublish(-10,0,1);step();
    pitch_bench_run=1;
    for(int i=0;i<5;i++){PitchImuPublish(-10,0,1);step();}
    assert(m->stop_flag!=MOTOR_STOP);
    assert(fabsf(pitch_target_angle-(a?10/PITCH_DEG_PER_RAD:.1f))<1e-4f);
    PitchImuPublish(-9,-.2f,1);step();
    assert(fabsf(pitch_debug_speed_ref-(a?10/PITCH_DEG_PER_RAD:0))<1e-4f);
    assert(b ? pitch_feedback_speed_deg>1 : fabsf(pitch_feedback_speed_deg)<.001f);
    if(a && !b)assert(m->pid_ref<0);
    pitch_speed_source=!b;step();assert(!pitch_bench_run && m->stop_flag==MOTOR_STOP);
 }
 pitch_angle_source=pitch_speed_source=1;
 for(int dir=-1;dir<=1;dir+=2){
    m->measure.total_position=dir>0?-3.3072f:-2.12081f;
    m->measure.velocity=-dir;
    pitch_bench_run=0;PitchImuPublish(0,0,1);step();
    assert(fabsf(pitch_actual_angle-(dir>0?.62520f:-.56119f))<1e-5f);
    pitch_bench_run=1;
    for(int i=0;i<5;i++){PitchImuPublish(0,0,1);step();}
    assert(pitch_limit_brake && m->pid_ref*dir>0);
 }
 tick+=10;step();assert(!pitch_imu_online && !pitch_bench_run && m->stop_flag==MOTOR_STOP);
 PitchImuPublish(0,0,1);step();assert(m->stop_flag==MOTOR_STOP);
 pitch_bench_run=1;PitchImuPublish(0,0,0);step();assert(!pitch_bench_run);
 assert(isnan(PitchImuPublish(NAN,0,1)));
 pitch_angle_source=pitch_speed_source=0;
 m->measure.total_position=pitch_zero_angle;m->measure.velocity=0;step();
 assert(!pitch_imu_online && !pitch_align_valid);
""" if axis=='pitch' else '')
        code = code.replace('BRAKE_TEST', """
 for(int dir=-1;dir<=1;dir+=2){
    m->measure.velocity=pitch_sign*dir;
    m->measure.total_position=pitch_zero_angle+pitch_sign*(dir>0?pitch_limit_max:pitch_limit_min);
    step();assert(pitch_limit_brake && m->pid_ref*pitch_sign*dir<0);
 }
""" if axis=='pitch' else '')
        run(code.replace('AX',axis).replace('NAME',axis.title()),[app/'gimbal',app/'debug_mode',root/board/'modules/algorithm'])

if __name__=='__main__':
    exercise(False)
