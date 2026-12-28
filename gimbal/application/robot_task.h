/* 注意该文件应只用于任务初始化,只能被robot.c包含*/
#pragma once

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

#include "robot.h"
#include "robot_def.h"
#include "ins_task.h"
#include "motor_task.h"
#include "referee_task.h"
#include "master_process.h"
#include "daemon.h"
#include "HT04.h"
#include "dmmotor.h"
#include "buzzer.h"

#include "bsp_log.h"

#if WHEELLEG_DEBUG_MODE
#include "debug_mode.h"
#elif defined(ONE_BOARD) || defined(CHASSIS_BOARD)
#include "chassis.h"
#endif

#if defined(GIMBAL_BOARD) && !RECOVERY_BENCH
#include "gimbal_pitch.h"
#include "gimbal_imu_tx.h"
#include "pitch_imu.h"
#if GIMBAL_BENCH
#include "sp_protocol.h"
#include "vision_target_tx.h"
#include "imu_yaw_zero_rx.h"
#include "yaw_calib_tx.h"
#endif

// 速度滤波、陷波与前馈均按 2 ms 设计。
static void StartPitchTask(void const *argument)
{
    (void)argument;
    TickType_t wake = xTaskGetTickCount();
    for (;;)
    {
#if GIMBAL_BENCH
        DebugModeTask();
#else
        GimbalPitchControl();
#endif
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(2));
    }
}
#endif

osThreadId insTaskHandle;
osThreadId robotTaskHandle;
osThreadId motorTaskHandle;
osThreadId daemonTaskHandle;
osThreadId uiTaskHandle;
osThreadId chassisTaskHandle;

void StartINSTASK(void const *argument);
void StartMOTORTASK(void const *argument);
void StartDAEMONTASK(void const *argument);
void StartROBOTTASK(void const *argument);
void StartUITASK(void const *argument);
void StartCHASSISTASK(void const *argument);

/**
 * @brief 初始化机器人任务,所有持续运行的任务都在这里初始化
 *
 */
void OSTaskInit()
{
#if !WHEELLEG_DEBUG_MODE || GIMBAL_BENCH
    // BMI088 校准和失败重试会忙等。期间让遥控、0x312 和电机任务先运行。
    osThreadDef(instask, StartINSTASK, osPriorityBelowNormal, 0, 1024);
    insTaskHandle = osThreadCreate(osThread(instask), NULL);

#endif
#if !GIMBAL_BENCH && !RECOVERY_BENCH
    osThreadDef(motortask, StartMOTORTASK, osPriorityNormal, 0, 256);
    motorTaskHandle = osThreadCreate(osThread(motortask), NULL);
#endif

    osThreadDef(daemontask, StartDAEMONTASK, osPriorityNormal, 0, 128);
    daemonTaskHandle = osThreadCreate(osThread(daemontask), NULL);

#if !WHEELLEG_DEBUG_MODE || GIMBAL_BENCH || RECOVERY_BENCH
    osThreadDef(robottask, StartROBOTTASK, osPriorityNormal, 0, 1024);
    robotTaskHandle = osThreadCreate(osThread(robottask), NULL);
#endif

    /* 平衡底盘必须 1 kHz：LQR 的延迟裕度和控制周期强相关。
     * 200 Hz(5ms) 下额外链路延迟只要 2ms 就发散，1 kHz 能容忍 8ms。
     * 详见 lqr_sim/delay_check.py 与 README.md。 */
#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
#if WHEELLEG_DEBUG_MODE
    /* 保留台架姿态观测的额外栈空间。普通底盘沿用已验证配置。 */
    osThreadDef(chassistask, StartCHASSISTASK, osPriorityAboveNormal, 0, 2048);
#else
    osThreadDef(chassistask, StartCHASSISTASK, osPriorityAboveNormal, 0, 1024);
#endif
    chassisTaskHandle = osThreadCreate(osThread(chassistask), NULL);
#endif

/* 双板尚未接入裁判系统，未注册 UI 数据源时不启动刷新线程。 */
#if !WHEELLEG_DEBUG_MODE && defined(ONE_BOARD)
    osThreadDef(uitask, StartUITASK, osPriorityNormal, 0, 512);
    uiTaskHandle = osThreadCreate(osThread(uitask), NULL);

#endif
#if defined(GIMBAL_BOARD) && !RECOVERY_BENCH
    osThreadDef(pitchtask, StartPitchTask, osPriorityAboveNormal, 0, 512);
    if (osThreadCreate(osThread(pitchtask), NULL) == NULL)
        Error_Handler();
#endif
#if !RECOVERY_BENCH
    DMMotorControlInit();
#endif
}

__attribute__((noreturn)) void StartINSTASK(void const *argument)
{
#if defined(GIMBAL_BOARD) && !RECOVERY_BENCH
    (void)argument;
    const attitude_t *att = INS_Init();
#if GIMBAL_BENCH
    SPProtocolInit();
#endif
#if !GIMBAL_BENCH
    // 完成校准后恢复正式版的姿态解算优先级。
    osThreadSetPriority(osThreadGetId(), osPriorityAboveNormal);
#endif
    TickType_t wake = xTaskGetTickCount();
    TickType_t last_tx = wake;
    for (;;)
    {
#if GIMBAL_BENCH
        ImuYawZeroRxStep();
#endif
        INS_Task();
        // 云台板绕 Z 旋转 90°。实测抬头时 Roll 和 Y 陀螺读数均减小。
        const float pitch_deg = PitchImuPublish(att->Roll, att->Gyro[Y], BMI088LastReadValid());
        const TickType_t now = xTaskGetTickCount();
        if (now - last_tx >= pdMS_TO_TICKS(2))
        {
            last_tx = now;
            GimbalImuTxSend(att->Yaw, att->Gyro[Z], pitch_deg);
        }
#if GIMBAL_BENCH
        VisionTargetUpdate(att->Pitch, att->Yaw, att->Gyro[Z], pitch_deg, att->Gyro[Y]);
        YawCalibTxStep(BMI088LastReadValid());
#else
        VisionSend();
#endif
        // 调度延误后不补发历史帧，保留最新的真实采样。
        if (now != wake)
            wake = now;
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1));
    }
#else
    static float ins_start;
    static float ins_dt;
    INS_Init(); // 确保BMI088被正确初始化.
    LOGINFO("[freeRTOS] INS Task Start");
    for (;;)
    {
        // 1kHz
        ins_start = DWT_GetTimeline_ms();
        INS_Task();
        ins_dt = DWT_GetTimeline_ms() - ins_start;
        if (ins_dt > 1)
            LOGERROR("[freeRTOS] INS Task is being DELAY! dt = [%f]", &ins_dt);
        VisionSend(); // 解算完成后发送视觉数据,但是当前的实现不太优雅,后续若添加硬件触发需要重新考虑结构的组织
        osDelay(1);
    }
#endif
}

__attribute__((noreturn)) void StartMOTORTASK(void const *argument)
{
    static float motor_dt;
    static float motor_start;
    LOGINFO("[freeRTOS] MOTOR Task Start");
    for (;;)
    {
        motor_start = DWT_GetTimeline_ms();
        MotorControlTask();
        motor_dt = DWT_GetTimeline_ms() - motor_start;
        if (motor_dt > 1)
            LOGERROR("[freeRTOS] MOTOR Task is being DELAY! dt = [%f]", &motor_dt);
        osDelay(1);
    }
}

__attribute__((noreturn)) void StartDAEMONTASK(void const *argument)
{
    static float daemon_dt;
    static float daemon_start;
    BuzzerInit();
    LOGINFO("[freeRTOS] Daemon Task Start");
    for (;;)
    {
        // 100Hz
        daemon_start = DWT_GetTimeline_ms();
        DaemonTask();
        BuzzerTask();
        daemon_dt = DWT_GetTimeline_ms() - daemon_start;
        if (daemon_dt > 10)
            LOGERROR("[freeRTOS] Daemon Task is being DELAY! dt = [%f]", &daemon_dt);
        osDelay(10);
    }
}

__attribute__((noreturn)) void StartROBOTTASK(void const *argument)
{
    static float robot_dt;
    static float robot_start;
    LOGINFO("[freeRTOS] ROBOT core Task Start");
    // 200Hz-500Hz,若有额外的控制任务如平衡步兵可能需要提升至1kHz
    for (;;)
    {
        robot_start = DWT_GetTimeline_ms();
        RobotTask();
        robot_dt = DWT_GetTimeline_ms() - robot_start;
        if (robot_dt > 5)
            LOGERROR("[freeRTOS] ROBOT core Task is being DELAY! dt = [%f]", &robot_dt);
        osDelay(5);
    }
}

/* 平衡底盘专用:1 kHz 跑 ChassisTask
 * 为什么单独开一个任务而不是把 RobotTask 提到 1kHz:
 *   RobotTask 里还有 GimbalTask/ShootTask/RobotCMDTask,一起提速会白吃 CPU 和抖动;
 *   只有平衡环对延迟敏感,所以只把这一个摘出来。 */
#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
__attribute__((noreturn)) void StartCHASSISTASK(void const *argument)
{
    static float chassis_dt;
    static float chassis_start;
    LOGINFO("[freeRTOS] CHASSIS Task Start (1kHz)");
    for (;;)
    {
        chassis_start = DWT_GetTimeline_ms();
#if WHEELLEG_DEBUG_MODE
        DebugModeTask();
#else
        ChassisTask();
#endif
        chassis_dt = DWT_GetTimeline_ms() - chassis_start;
        if (chassis_dt > 1)
            LOGERROR("[freeRTOS] CHASSIS Task is being DELAY! dt = [%f]", &chassis_dt);
        osDelay(1);
    }
}
#endif

__attribute__((noreturn)) void StartUITASK(void const *argument)
{
    LOGINFO("[freeRTOS] UI Task Start");
    MyUIInit();
    LOGINFO("[freeRTOS] UI Init Done, communication with ref has established");
    for (;;)
    {
        // 每给裁判系统发送一包数据会挂起一次,详见UITask函数的refereeSend()
        UITask();
        osDelay(1); // 即使没有任何UI需要刷新,也挂起一次,防止卡在UITask中无法切换
    }
}
