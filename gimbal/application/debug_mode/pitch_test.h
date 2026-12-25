#pragma once
#include <stdint.h>
#include "axis_test.h"
#include "pitch_ident.h"
// 本轴 wave_enable=1 选板内波形，优先于手动和视觉。左上拨始终撤力。
// i_max 为积分输出限制，d_tau 为微分滤波时间常数 s，0 旁路。
extern volatile float pitch_wave_stop_s; // 默认 0 连续，正数含最后一个周期收波
// 仅定时角度正弦。角度与误差均为度，分方向均值按目标上行/下行分组。
typedef struct {
    uint32_t count, warns, brakes, clipped, up_count, down_count;
    float p95, rms, peak, min_angle, max_angle, up_mean, down_mean;
    uint8_t done;
} PitchWaveStats;
extern volatile PitchWaveStats pitch_stats;
void PitchStatsUpdate(float error_deg, float angle_deg, uint8_t warn, uint8_t brake);
extern volatile uint8_t pitch_wave_settled; // 收波完成，保持中心
extern float pitch_motion_rate, pitch_motion_acc;
extern uint8_t pitch_motion_valid;
extern volatile uint8_t pitch_wave_enable; // 默认 0，写 1 选本板目标波形
extern volatile uint8_t pitch_wave_type; // 默认 0 正弦
extern volatile uint8_t pitch_wave_loop; // 默认 1 角度环，0 速度环
extern volatile float pitch_wave_angle_amp; // 默认 0.15 rad
extern volatile float pitch_wave_speed_amp; // 默认 0.3 rad/s
extern volatile float pitch_wave_period; // 默认 1 s
extern volatile float pitch_wave_duty;
extern volatile float pitch_wave_phase;
extern volatile float pitch_wave_offset;
extern volatile uint8_t pitch_wave_running;
extern volatile float pitch_wave_value;
extern volatile float pitch_actual_angle;
extern volatile float pitch_actual_torque; // 电机反馈换算至轴方向，N·m
extern volatile float pitch_actual_speed;
extern volatile float pitch_pid_torque;
extern volatile float pitch_angle_i_max;
extern volatile float pitch_speed_i_max; // 默认 2 N·m
extern volatile float pitch_angle_d_tau;
extern volatile float pitch_speed_d_tau; // 默认 0.001 s
uint8_t PitchVisionActive(void);
AxisTestInput PitchTestUpdate(uint8_t permitted, float angle, float speed, float feedback_angle);
