#include "yaw_alignment.h"
#include "gimbal_imu_rx.h"
#include <math.h>

// 500 Hz 下约 0.3 s。每个 IMU 序号最多计一次，低速阈值覆盖电机量化噪声。
#define ALIGN_SAMPLES 150u
#define STILL_RAD_S 0.04f
#define STILL_DEG 0.1f

// 默认 0（0=不启用零点重学，feedback_offset_deg 归零；绘图对齐需要时由 EP 显式开启）。
volatile uint8_t yaw_align_enable = 0;
volatile uint8_t yaw_align_reset;
volatile uint8_t yaw_align_valid;
volatile float yaw_plot_target_deg, yaw_plot_encoder_deg, yaw_plot_imu_deg;
volatile float yaw_plot_encoder_err_deg, yaw_plot_imu_err_deg, yaw_plot_sensor_err_deg;

static float encoder_zero, imu_zero, feedback_offset_deg;
static float encoder_start, imu_start;
static uint16_t count, last_seq;

static void LearnZero(float encoder, float imu)
{
    if (count && (fabsf(encoder - encoder_start) > STILL_DEG ||
                  fabsf(imu - imu_start) > STILL_DEG))
    {
        count = 0;
        yaw_align_valid = 0;
    }
    if (!count)
    {
        encoder_start = encoder;
        imu_start = imu;
        encoder_zero = encoder;
        imu_zero = imu;
    }
    else if (last_seq == gimbal_imu_seq)
        return;

    last_seq = gimbal_imu_seq;
    if (count < ALIGN_SAMPLES)
        ++count;
    encoder_zero += (encoder - encoder_zero) / count;
    imu_zero += (imu - imu_zero) / count;
    if (count == ALIGN_SAMPLES)
    {
        yaw_align_valid = 1;
        yaw_align_reset = 0;
        // 静止后继续以滑动均值跟踪缓慢温漂，运动检测仍用独立窗口。
        encoder_start = encoder_zero;
        imu_start = imu_zero;
    }
}

float YawAlignedImuAngle(void)
{
    // 直接取本周期 CAN 数据，避免闭环使用上一周期的绘图值。
    return (yaw_imu_angle_deg + feedback_offset_deg) * 0.01745329252f;
}

void YawAlignmentUpdate(uint8_t running, float target_deg, float encoder_deg,
                        float speed_rad_s, uint8_t position_valid)
{
    const float imu = yaw_imu_angle_deg;
    const uint8_t online = position_valid && gimbal_imu_online &&
        isfinite(encoder_deg) && isfinite(imu) && isfinite(target_deg) &&
        isfinite(speed_rad_s) && isfinite(yaw_imu_speed);
    if (!online || !yaw_align_enable)
    {
        count = 0;
        yaw_align_valid = 0;
        if (!running)
            feedback_offset_deg = 0;
        if (!online)
            return; // 掉线保留最后读数，不拼接两段不同的多圈历史
    }
    else if (!running)
    {
        if (yaw_align_reset && yaw_align_valid)
        {
            count = 0;
            yaw_align_valid = 0;
        }
        if (fabsf(speed_rad_s) <= STILL_RAD_S && fabsf(yaw_imu_speed) <= STILL_RAD_S)
            LearnZero(encoder_deg, imu);
        else
        {
            count = 0;
            yaw_align_valid = 0;
        }
    }
    // 运行中锁定坐标偏置，断联清除绘图有效位时不改变末帧反馈坐标。
    if (!running)
        feedback_offset_deg = yaw_align_valid ? encoder_zero - imu_zero : 0;
    const float base = yaw_align_valid ? encoder_zero : 0;
    yaw_plot_target_deg = target_deg - base;
    yaw_plot_encoder_deg = encoder_deg - base;
    yaw_plot_imu_deg = imu - (yaw_align_valid ? imu_zero : 0);
    yaw_plot_encoder_err_deg = target_deg - encoder_deg;
    yaw_plot_imu_err_deg = yaw_plot_target_deg - yaw_plot_imu_deg;
    yaw_plot_sensor_err_deg = yaw_plot_encoder_deg - yaw_plot_imu_deg;
}
