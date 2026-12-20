#include "robot_def.h"
#include "debug_mode.h"

#if GIMBAL_BENCH
#include "chassis_command.h"
#include "gimbal_yaw.h"

void DebugModeInit(void)
{
    ChassisCommandInit();
    GimbalYawInit();
}

void DebugModeTask(void)
{
    static Chassis_Ctrl_Cmd_s cmd;
    ChassisCommandReceive(&cmd);
    GimbalYawControl();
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
