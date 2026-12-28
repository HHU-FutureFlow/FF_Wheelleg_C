#include "debug_mode.h"
#include "robot_cmd.h"
#include "gimbal_pitch.h"
#include "gimbal_imu_tx.h"
#include "vision_target_tx.h"
#include "mouse_bench.h"
#include "imu_yaw_zero_rx.h"
#include "yaw_calib_tx.h"

// 云台台架保留正常遥控和板间发送。每轴只有一个 2 ms 控制入口。
void DebugModeInit(void)
{
    RobotCMDInit();
    GimbalPitchInit();
    GimbalImuTxInit();
    VisionTargetTxInit();
    MouseBenchInit();
    ImuYawZeroRxInit();
    YawCalibTxInit();
}

void DebugModeTask(void)
{
    GimbalPitchControl();
}
