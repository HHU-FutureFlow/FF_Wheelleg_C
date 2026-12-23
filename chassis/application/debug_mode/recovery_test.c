#include "recovery_test.h"
#include "chassis.h"
#include "chassis_actuators.h"
#include "chassis_command.h"
#include "chassis_friction.h"
#include "chassis_gas_spring.h"
#include "chassis_recovery.h"
#include "chassis_utils.h"
#include "controller.h"
#include "VMC.h"
#include "user_lib.h"
#include <math.h>
#include <float.h>

volatile RecoveryLink rec_link;
volatile uint8_t rec_can_online;
volatile uint8_t rec_output_enabled;
volatile uint8_t rec_joint_online[4], rec_joint_status[4];
volatile uint32_t rec_imu_tick;
static ChassisActuators_s motors;
static DMMotorInstance *joint[4]; // 与 chassis_dbg 一致，右前、右后、左前、左后
static LegVelState_s velocity[2];

static void Stop(void)
{
    rec_output_enabled = 0;
    four_control_datas = (four_control_data){0};
    for (unsigned j=0; j<4; ++j)
    {
        DMMotorStop(joint[j]);
        DMMotorSetRef(joint[j],0);
        chassis_dbg.joint_T_cmd[j] = 0;
        chassis_dbg.joint_T_base[j] = chassis_dbg.fric_ff[j] = 0;
        chassis_dbg.joint_ref_speed[j] = 0;
    }
}

// 仅统计底盘消费到的完整快照。序号缺口包含发送失败和快照覆盖。
static uint8_t Receive(uint32_t now)
{
    static Chassis_Ctrl_Cmd_s cmd;
    static uint32_t last;
    uint8_t first = ChassisCommandReceive(&cmd);
    rec_link.compatible = cmd.chassis_speed_buff == 0x52454331 &&
                          cmd.chassis_mode == CHASSIS_ZERO_FORCE;
    uint32_t seq = cmd.step_window_request;
    uint8_t reset = 0;
    if (rec_link.compatible && (first || !rec_link.rx_count || seq != rec_link.sequence))
    {
        uint32_t delta = seq-rec_link.sequence;
        if (!first && rec_link.rx_count && rec_link.online)
        {
            if (delta > 0x7fffffffu) { ++rec_link.restarts; reset = 1; }
            else rec_link.missed += delta-1;
        }
        rec_link.sequence = seq;
        ++rec_link.rx_count;
        last = now;
    }
    rec_link.age_ms = rec_link.rx_count ? now-last : UINT32_MAX;
    rec_link.online = rec_link.compatible && rec_link.age_ms < 100 && !reset;
    rec_link.rc_online = rec_link.online && cmd.rc_forward == 1;
    uint8_t sw = rec_link.rc_online ? cmd.park_command : 0;
    rec_link.sw0 = sw == REC_UP ? 1 : sw == REC_DOWN ? 2 : 0;
    return sw;
}

static RecoveryFault Observe(uint32_t now)
{
    RecoveryFault error = OK_REC;
    for (unsigned j=0; j<4; ++j)
    {
        chassis_dbg.leg_pos[j] = joint[j]->measure.total_position;
        chassis_dbg.leg_vel[j] = joint[j]->measure.velocity;
        rec_joint_online[j] = joint[j]->measure.init_flag && DaemonIsOnline(joint[j]->motor_daemon);
        rec_joint_status[j] = joint[j]->measure.state;
        if (!rec_joint_online[j]) error = JOINT_OFFLINE;
        else if (!error && rec_joint_status[j] != 1) error = JOINT_ERROR;
    }
    if (error)
    {
        velocity[0]=velocity[1]=(LegVelState_s){0};
        return error;
    }
    float pitch = chassis_IMU_data->Pitch*DEGREE_2_RAD;
    float gyro = chassis_IMU_data->Gyro[0];
    uint32_t imu_tick = rec_imu_tick;
    if (!imu_tick || (int32_t)(now-imu_tick) > 10 || !isfinite(pitch) ||
        !isfinite(gyro) || !isfinite(chassis_IMU_data->Roll)) return IMU_ERROR;

    const DM_Motor_Measure_s rf=joint[0]->measure, rb=joint[1]->measure;
    const DM_Motor_Measure_s lf=joint[2]->measure, lb=joint[3]->measure;
    r_Alpha_beta_calculate(rf.total_position,rb.total_position,rf.velocity,rb.velocity,&r_leg);
    l_Alpha_beta_calculate(-lf.total_position,-lb.total_position,-lf.velocity,-lb.velocity,&l_leg);
    LegPose pose[2] = {LLegPose(&l_leg), RLegPose(&r_leg)};
    for (unsigned i=0; i<2; ++i)
    {
        float angle = pose[i].theta-pitch;
        if (!isfinite(angle) || !isfinite(pose[i].length)) return BAD_POSE;
        // 后上方跨 ±π 仍在同一摆动分支，前下方折叠位直接回零。
        if (rec_output_enabled)
            angle = rec_actual[i].a + WrapPi(angle-rec_actual[i].a);
        else
            angle = WrapAngleFrom(angle, -4.71238898f);
        float w = i ? r_leg_theta_rate_calculate(&r_leg) : l_leg_theta_rate_calculate(&l_leg);
        rec_actual[i]=(RecoveryLeg){pose[i].length,angle,LegVelEst(pose[i].length,&velocity[i],0),w-gyro};
    }
    return OK_REC;
}

static int Output(const RecoveryRef old[2], int reanchor)
{
    float command[4];
    for (unsigned i=0; i<2; ++i) GasSpring_Estimate(i,rec_actual[i].l,rec_actual[i].v);
    if (!GroundJointCommands(old,reanchor,command)) return 0;
    // 四路全部合法才允许写入，轮电机不进入此路径。
    for (unsigned j=0; j<4; ++j)
    {
        chassis_dbg.joint_T_cmd[j]=command[j];
        DMMotorSetRef(joint[j],command[j]);
        DMMotorEnable(joint[j]);
    }
    rec_output_enabled=1;
    return 1;
}

void RecoveryTestInit(void)
{
    chassis_IMU_data=INS_Init();
    ChassisCommandInit();
    ChassisActuatorsInit(&motors);
    DJIMotorStop(motors.l_wheel_motor);
    DJIMotorStop(motors.r_wheel_motor);
    joint[0]=motors.r_front_8009_motor;
    joint[1]=motors.r_behind_8009_motor;
    joint[2]=motors.l_front_8009_motor;
    joint[3]=motors.l_behind_8009_motor;
    for (unsigned j=0; j<4; ++j) DMMotorSetCtrlMode(joint[j],DM_CTRL_TORQUE);
    Stop();
}

void RecoveryTestUpdate(uint32_t now)
{
    DJIMotorStop(motors.l_wheel_motor);
    DJIMotorStop(motors.r_wheel_motor);
    uint8_t sw=Receive(now);
    chassis_dbg.wheel_pos[0]=motors.l_wheel_motor->measure.total_angle;
    chassis_dbg.wheel_pos[1]=motors.r_wheel_motor->measure.total_angle;
    chassis_dbg.wheel_vel[0]=motors.l_wheel_motor->measure.speed_aps;
    chassis_dbg.wheel_vel[1]=motors.r_wheel_motor->measure.speed_aps;
    RecoveryFault error=Observe(now);
    RecoveryRef old[2]={rec_target[0],rec_target[1]};
    RecoveryState before=rec_state;
    if (!RecoveryStep(now,sw,error,rec_actual)) { Stop(); return; }
    if (!Output(old,before!=rec_state)) { RecoveryFail(BAD_OUTPUT); Stop(); }
}
