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
static unsigned tick;
#define DWT_GetTimeline_ms() tick
#define DaemonIsOnline(x) alive
#define RobotCMDPitchPermitted() remote
#define RobotCMDPitchRate() rate
static int ChassisYawCommand(float *p){ *p=rate; return remote; }
#include "dm4310_config.h"
const DMMotorRange_s dm4310_range={12.5f,30,10};
const uint8_t dm4310_calibrated=1; // simulated controller only
'''
        code += '#define GIMBAL_BENCH '+str(int(bench))+'\n'
        if axis=='pitch':
            code += '#include "pitch_filter.c"\n#include "pitch_feedforward.c"\n'
        if axis=='pitch' and bench:
            code += r"""
#define HAL_GetTick() tick
#define __get_PRIMASK() 0u
#define __disable_irq() ((void)0)
#define __set_PRIMASK(mask) ((void)(mask))
#include "pitch_imu.c"
#include "pitch_alignment.c"
"""
        if axis=='yaw':
            # 从固件头文件提取同一 WrapPi 实现，主机桩不加载 STM32 头。
            lib = (root/'chassis/modules/algorithm/user_lib.h').read_text(encoding='utf8')
            start = lib.index('static inline float WrapPi(')
            code += lib[start:lib.index('}', start)+1] + '\n'
            code += r"""
#define __get_PRIMASK() 0u
#define __disable_irq() ((void)0)
#define __set_PRIMASK(mask) ((void)(mask))
#include "yaw_position.c"
#if GIMBAL_BENCH
#include "gimbal_imu_rx.h"
volatile uint8_t yaw_angle_source=1,yaw_speed_source=1,gimbal_imu_online=1;
volatile uint16_t gimbal_imu_seq;
volatile float yaw_imu_angle_deg,yaw_imu_speed;
#include "yaw_alignment.c"
#endif
"""
        if bench:
            code += '#include "gimbal_wave.c"\n#include "AX_compensation.c"\n#include "AX_ident.c"\n#include "AX_test.c"\n'
        code += r'''
#include "gimbal_AX.c"
static void step(void){tick+=2;GimbalNAMEControl();}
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
 yaw_imu_angle_deg=60; yaw_imu_speed=.3f;
 for(int a=0;a<=1;a++)for(int s=0;s<=1;s++){
    yaw_angle_source=a; yaw_speed_source=s;
    yaw_bench_run=0; step();
    yaw_bench_run=1; step();step();step();
    assert(fabsf(yaw_target_angle-a*PI/3)<1e-5f);
    yaw_imu_angle_deg=66; step();
    float ref=-a*yaw_angle_kp*PI/30, v=s?.3f:.1f;
    assert(fabsf(yaw_feedback_angle_deg-a*66)<1e-4f);
    assert(fabsf(yaw_feedback_speed_deg-v*57.29578f)<1e-4f);
    assert(fabsf(yaw_speed_ref-ref)<1e-5f);
    assert(fabsf(yaw_pid_torque-yaw_speed_kp*(ref-v))<1e-5f);
    yaw_imu_angle_deg=60;
 }
 yaw_bench_run=0; yaw_angle_source=yaw_speed_source=0;
 m->measure.velocity=0; step();
#endif
 // 任意方位冷启动，解锁时保持当前位置。正反方向跨车尾及 25 rad 量程边界。
 for(int dir=-1;dir<=1;dir+=2){
    YawPositionReset();
    remote=0;rate=0;m->measure.init_flag=1;
    float begin=yaw_zero_angle+dir*PI/2;
    m->measure.position=m->measure.total_position=begin;
    step();assert(yaw_position_valid && yaw_history_valid && yaw_net_turns==0);
    assert(fabsf(yaw_relative_angle-dir*PI/2)<1e-5f);
#if GIMBAL_BENCH
    yaw_bench_run=1;
#else
    remote=1;
#endif
    step();step();step();
    assert(fabsf(m->pid_ref)<1e-5f);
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
 YawPositionReset();remote=1;rate=.5f;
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
 AX_bench_run=0;step();assert(m->stop_flag==MOTOR_STOP);
 AX_bench_run=1;
 // 单独验证补偿项前记录已整定的台架默认值，再置零隔离各项。
 CHECK_DEFAULTS
 AX_ff_friction=0; AX_ff_kick_torque=0;
 AX_ff_g_sin=AX_ff_g_cos=0;
#else
#ifdef TEST_PITCH
 assert(pitch_angle_kp==4 && pitch_speed_kp==1.2f && !pitch_speed_ki && !pitch_speed_kd);
 assert(pitch_angle_max_speed==2 && pitch_sign==1);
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
 AX_wave_speed_amp=0.4f;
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
#endif
 assert(fabsf(SPEED_REF-20.94f)<1e-4f && fabsf(m->pid_ref-AX_sign*7)<1e-5f);
 AX_wave_loop=1; step();assert(m->stop_flag==MOTOR_STOP);
 step();step();assert(fabsf(AX_target_angle-0.15f)<1e-4f);
 AX_bench_run=0;step();assert(!AX_wave_running && m->stop_flag==MOTOR_STOP);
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
        code = code.replace('CHECK_DEFAULTS', 'assert(yaw_angle_kp==12.f && yaw_ff_friction==.33f && yaw_ff_kick_torque==.05f);' if axis=='yaw' else '')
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
        run(code.replace('AX',axis).replace('NAME',axis.title()),[app/'gimbal',app/'debug_mode'])

if __name__=='__main__':
    exercise(False)
