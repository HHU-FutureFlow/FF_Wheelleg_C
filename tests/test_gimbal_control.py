from test_dm_motor import run, root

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
const DMMotorRange_s dm4310_range={12.5f,45,54};
const uint8_t dm4310_calibrated=1; // simulated controller only
'''
        code += '#define GIMBAL_BENCH '+str(int(bench))+'\n'
        if axis=='pitch':
            code += '#include "pitch_filter.c"\n#include "pitch_feedforward.c"\n'
        if bench:
            code += '#include "AX_ident.c"\n#include "AX_test.c"\n'
        code += r'''
#include "gimbal_AX.c"
static void step(void){tick+=2;GimbalNAMEControl();}
int main(void){
 GimbalNAMEInit();
 DMMotorInstance *m=AX_motor;
'''
        if axis=='yaw':
            code += 'yaw_limit_min=-1; yaw_limit_max=1; yaw_angle_kp=4; yaw_speed_kp=1;'
        code += r'''
 step();assert(m->stop_flag==MOTOR_STOP);
 m->measure.init_flag=1;m->measure.total_position=AX_zero_angle;
#if GIMBAL_BENCH
 step();assert(m->stop_flag==MOTOR_STOP);AX_pid_enable=1;
#endif
 for(int i=0;i<50;i++)step();
 assert(m->stop_flag!=MOTOR_STOP&&isfinite(m->pid_ref)&&AX_target_angle>0);
 rate=0;float target=AX_target_angle;
 step();assert(AX_target_angle==target);
 rate=-1;step();assert(AX_target_angle<target);
 remote=0;step();assert(m->stop_flag==MOTOR_STOP);
 remote=1;
#if GIMBAL_BENCH
 assert(!AX_pid_enable);
 AX_pid_enable=1;AX_speed_test=1;AX_step_test=1;step();
 assert(!AX_pid_enable && AX_test_conflict && m->stop_flag==MOTOR_STOP);
 AX_step_test=0;AX_pid_enable=1;
 for(int i=0;i<5;i++)step();
 assert(m->stop_flag!=MOTOR_STOP);
 AX_speed_test=0;AX_ramp_test=1;step();assert(m->stop_flag==MOTOR_STOP);
#endif
 alive=0;step();assert(m->stop_flag==MOTOR_STOP);
 puts("NAME gates and reference OK");
}
'''
        run(code.replace('AX',axis).replace('NAME',axis.title()),[app/'gimbal',app/'debug_mode'])

if __name__=='__main__':
    exercise(False)
