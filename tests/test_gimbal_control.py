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
 // 任意方位冷启动，解锁时保持当前位置。正反方向跨车尾及 25 rad 量程边界。
 for(int dir=-1;dir<=1;dir+=2){
    YawPositionReset();
    remote=0;rate=0;m->measure.init_flag=1;
    float begin=yaw_zero_angle+dir*PI/2;
    m->measure.position=m->measure.total_position=begin;
    step();assert(yaw_position_valid && yaw_history_valid && yaw_net_turns==0);
    assert(fabsf(yaw_relative_angle-dir*PI/2)<1e-5f);
    remote=1;step();step();step();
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
    assert(dir*yaw_target_angle>21);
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
 step();assert(m->stop_flag==MOTOR_STOP);
#endif
 for(int i=0;i<50;i++)step();
 assert(m->stop_flag!=MOTOR_STOP&&isfinite(m->pid_ref)&&AX_target_angle>0);
 rate=0;float target=AX_target_angle;
 step();assert(AX_target_angle==target);
 rate=-1;step();assert(AX_target_angle<target);
 remote=0;step();assert(m->stop_flag==MOTOR_STOP);
 remote=1;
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
 AX_wave_enable=1; AX_wave_type=1;
 AX_wave_speed_amp=0.4f;
 AX_ramp_test=1;step();
 assert(AX_test_conflict && m->stop_flag==MOTOR_STOP);
 AX_ramp_test=0;
 for(int i=0;i<5;i++)step();
 assert(AX_wave_running && !AX_test_conflict && m->stop_flag!=MOTOR_STOP);
 assert(AX_debug_ff==0 && fabsf(SPEED_REF-0.4f)<1e-5f);
 const float first=m->pid_ref;
 AX_speed_kp*=2;step();assert(fabsf(m->pid_ref-2*first)<1e-5f);
 AX_ff_velocity=1;step();assert(fabsf(AX_debug_ff-0.4f)<1e-5f);
 AX_ff_velocity=0; AX_wave_speed_amp=50; AX_speed_kp=5;step();
 assert(fabsf(SPEED_REF-20.94f)<1e-4f && fabsf(m->pid_ref-7)<1e-5f);
 AX_wave_loop=1; step();assert(m->stop_flag==MOTOR_STOP);
 step();step();assert(fabsf(AX_target_angle-0.15f)<1e-4f);
 remote=0;step();assert(!AX_wave_running && m->stop_flag==MOTOR_STOP);
 tick+=4600;
 for(int i=1;i<=60;i++){
    float total=AX_zero_angle+CENTER*i/60;
    m->measure.total_position=total;
    m->measure.position=total-25*roundf(total/25);
    step();
 }
 remote=1;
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
        code = code.replace('CENTER','0.1f' if axis=='pitch' else '15.0f')
        code = code.replace('SPEED_REF','pitch_debug_speed_ref' if axis=='pitch' else 'yaw_speed_ref')
        code = code.replace('BRAKE_TEST', """
 for(int dir=-1;dir<=1;dir+=2){
    m->measure.velocity=dir;
    m->measure.total_position=pitch_zero_angle+(dir>0?pitch_limit_max:pitch_limit_min);
    step();assert(pitch_limit_brake && m->pid_ref*dir<0);
 }
""" if axis=='pitch' else '')
        run(code.replace('AX',axis).replace('NAME',axis.title()),[app/'gimbal',app/'debug_mode'])

if __name__=='__main__':
    exercise(False)
