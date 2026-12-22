#pragma once
#include <stdint.h>

// EP 绘图使用独立实验零点，不改变 IMU 水平标定和电机机械坐标。
extern volatile uint8_t pitch_align_enable, pitch_align_reset, pitch_align_valid;
extern volatile float pitch_plot_target_deg, pitch_plot_encoder_deg, pitch_plot_imu_deg;
extern volatile float pitch_plot_encoder_err_deg, pitch_plot_imu_err_deg, pitch_plot_sensor_err_deg;
void PitchAlignmentUpdate(uint8_t running, uint8_t encoder_ok, float target_deg,
                          float motor_deg, float motor_rad_s);
