#include "robot_def.h"
#include "debug_mode.h"

#if RECOVERY_BENCH
#include "recovery_test.h"
#include "cmsis_os.h"
void DebugModeInit(void) { RecoveryTestInit(); }
void DebugModeTask(void) { RecoveryTestUpdate(osKernelSysTick()); }
#elif GIMBAL_BENCH
#include "chassis_command.h"
#include "gimbal_yaw.h"
#include "gimbal_imu_rx.h"
#include "vision_target_rx.h"
#include "mouse_yaw_rx.h"
#include "yaw_home.h"
#include "yaw_calib_rx.h"
#include "yaw_alignment.h"
#include "yaw_test.h"

extern volatile float yaw_target_angle_deg, yaw_actual_angle_deg;

void DebugModeInit(void)
{
    ChassisCommandInit();
    GimbalYawInit();
    GimbalImuRxInit();
    VisionTargetRxInit();
    MouseYawRxInit();
    YawHomeInit();
    YawCalibRxInit();
}

void DebugModeTask(void)
{
    static Chassis_Ctrl_Cmd_s cmd;
    ChassisCommandReceive(&cmd);
    GimbalImuRxUpdate();
    YawCalibRxUpdate();
    GimbalYawControl();
    YawAlignmentUpdate(VisionBenchEnabled(), yaw_target_angle_deg, yaw_actual_angle_deg,
                       yaw_actual_speed, yaw_position_valid);
}
#else
#include "debug_mode.h"

#include "cmsis_os.h"
#include "friction_test.h"
#include "robot_def.h"

#if !defined(CHASSIS_BOARD) || CHASSIS_USE_N630_VESC
#error "Bench firmware requires CHASSIS_BOARD and C620 wheel drives"
#endif

void DebugModeInit(void)
{
    ChassisActuators_s motors;
    ChassisActuatorsInit(&motors);
    FrictionTestInit(&motors);
}

void DebugModeTask(void)
{
    FrictionTestUpdate(osKernelSysTick());
}

#endif
