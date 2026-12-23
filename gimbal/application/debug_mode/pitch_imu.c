#include "pitch_imu.h"
#include "main.h"
#include <math.h>

#if GIMBAL_BENCH
PITCH_PARAM uint8_t pitch_angle_source = 1, pitch_speed_source = 1;
#endif
PITCH_PARAM int8_t pitch_imu_sign = -1;
PITCH_PARAM float pitch_imu_zero_deg = 0.0f;
volatile float pitch_imu_raw_deg, pitch_imu_raw_speed;
volatile float pitch_imu_angle, pitch_imu_angle_deg, pitch_imu_speed, pitch_imu_speed_deg;
volatile uint32_t pitch_imu_age_ms = UINT32_MAX, pitch_imu_seq;
volatile uint8_t pitch_imu_online;

typedef struct {
    float deg, rate;
    uint32_t tick, seq;
    uint8_t valid;
} PitchSample;

static volatile PitchSample latest;

float PitchImuPublish(float deg, float gyro_y, uint8_t valid)
{
    const uint8_t ok = valid && isfinite(deg) && isfinite(gyro_y) && fabsf(deg) <= 180.01f;
    const uint32_t now = HAL_GetTick();
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (ok)
    {
        latest.deg = deg;
        latest.rate = gyro_y;
        latest.tick = now;
        ++latest.seq;
    }
    latest.valid = ok;
    __set_PRIMASK(mask);
    // 0x315 与本地外环用同一安装标定，禁止转发失败样本。
    const int8_t sign = pitch_imu_sign;
    const float zero = pitch_imu_zero_deg;
    return ok && (sign == 1 || sign == -1) && fabsf(zero) <= 180
        ? sign * remainderf(deg - zero, 360.0f) : NAN;
}

uint8_t PitchImuUpdate(uint8_t running)
{
#if GIMBAL_BENCH
    static uint8_t angle_src = 1, speed_src = 1;
    static int8_t sign = -1;
    static float zero;
#else
    (void)running;
    const int8_t sign = pitch_imu_sign;
    const float zero = pitch_imu_zero_deg;
#endif
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const PitchSample s = latest;
    __set_PRIMASK(mask);

#if GIMBAL_BENCH
    if (!running)
    {
        angle_src = pitch_angle_source;
        speed_src = pitch_speed_source;
        sign = pitch_imu_sign;
        zero = pitch_imu_zero_deg;
    }
#endif
    pitch_imu_seq = s.seq;
    pitch_imu_age_ms = s.seq ? HAL_GetTick() - s.tick : UINT32_MAX;
    pitch_imu_raw_deg = s.deg;
    pitch_imu_raw_speed = s.rate;
    pitch_imu_online = s.valid && pitch_imu_age_ms < PITCH_IMU_TIMEOUT_MS &&
                       (sign == 1 || sign == -1) && isfinite(zero) && fabsf(zero) <= 180;
    if (pitch_imu_online)
    {
        pitch_imu_angle_deg = sign * remainderf(s.deg - zero, 360.0f);
        pitch_imu_angle = pitch_imu_angle_deg / PITCH_DEG_PER_RAD;
        pitch_imu_speed = sign * s.rate;
        pitch_imu_speed_deg = pitch_imu_speed * PITCH_DEG_PER_RAD;
    }
#if GIMBAL_BENCH
    return angle_src <= 1 && speed_src <= 1 &&
           angle_src == pitch_angle_source && speed_src == pitch_speed_source &&
           sign == pitch_imu_sign && zero == pitch_imu_zero_deg &&
           (!(angle_src || speed_src) || pitch_imu_online);
#else
    return pitch_imu_online;
#endif
}
