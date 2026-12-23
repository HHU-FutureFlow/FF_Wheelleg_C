#include "pitch_alignment.h"
#include "pitch_imu.h"
#include <math.h>

#define STILL_COUNT 150u // 500 Hz 下约 0.3 s
volatile uint8_t pitch_align_enable = 1, pitch_align_reset, pitch_align_valid;
volatile float pitch_plot_target_deg, pitch_plot_encoder_deg, pitch_plot_imu_deg;
volatile float pitch_plot_encoder_err_deg, pitch_plot_imu_err_deg, pitch_plot_sensor_err_deg;

static uint16_t count;
static uint32_t last_seq;
static float motor_zero, imu_zero, first_motor, first_imu, old_zero;
static int8_t old_sign;

void PitchAlignmentUpdate(uint8_t running, uint8_t encoder_ok, float target_deg,
                          float motor_deg, float motor_rad_s)
{
    const float imu = pitch_imu_angle_deg;
    if (!encoder_ok || !pitch_imu_online || !pitch_align_enable ||
        old_zero != pitch_imu_zero_deg || old_sign != pitch_imu_sign ||
        (!running && pitch_align_reset && pitch_align_valid))
    {
        count = pitch_align_valid = 0;
        old_zero = pitch_imu_zero_deg;
        old_sign = pitch_imu_sign;
    }
    if (!running && pitch_align_enable && encoder_ok && pitch_imu_online)
    {
        if (fabsf(motor_rad_s) > 0.04f || fabsf(pitch_imu_speed) > 0.04f ||
            (count && (fabsf(motor_deg - first_motor) > 0.1f || fabsf(imu - first_imu) > 0.1f)))
            count = pitch_align_valid = 0;
        else if (!count || last_seq != pitch_imu_seq)
        {
            if (!count)
            {
                first_motor = motor_zero = motor_deg;
                first_imu = imu_zero = imu;
            }
            last_seq = pitch_imu_seq;
            if (count < STILL_COUNT)
                ++count;
            motor_zero += (motor_deg - motor_zero) / count;
            imu_zero += (imu - imu_zero) / count;
            if (count == STILL_COUNT)
            {
                pitch_align_valid = 1;
                pitch_align_reset = 0;
                first_motor = motor_zero;
                first_imu = imu_zero;
            }
        }
    }
    // 对地目标与 IMU 共用基准，机械目标与电机共用基准。IMU 离线不冻结电机曲线。
    const float origin = pitch_angle_source ? imu_zero : motor_zero;
    pitch_plot_target_deg = target_deg - (pitch_align_valid ? origin : 0);
    pitch_plot_encoder_deg = motor_deg - (pitch_align_valid ? motor_zero : 0);
    pitch_plot_encoder_err_deg = pitch_plot_target_deg - pitch_plot_encoder_deg;
    if (pitch_imu_online)
    {
        pitch_plot_imu_deg = imu - (pitch_align_valid ? imu_zero : 0);
        pitch_plot_imu_err_deg = pitch_plot_target_deg - pitch_plot_imu_deg;
        pitch_plot_sensor_err_deg = pitch_plot_encoder_deg - pitch_plot_imu_deg;
    }
}
