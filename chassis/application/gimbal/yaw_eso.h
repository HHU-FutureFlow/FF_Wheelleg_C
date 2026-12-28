#pragma once

/* 云台 yaw 控制器 —— ESO 模块（三阶扩张状态观测器）
 *
 * 三个状态：
 *   z1 = 估计角度，rad
 *   z2 = 估计角速度，rad/s
 *   z3 = 估计“未知扰动”（按角加速度算），rad/s^2
 *
 * 被控对象模型：J·θ̈ + B·θ̇ = τ + d
 * 观测器方程（连续形式）：
 *   e    = θ − z1
 *   ż1   = z2 + β1·e
 *   ż2   = −(B/J)·z2 + (1/J)·u + z3 + β2·e
 *   ż3   = β3·e
 *   β 按带阻尼的极点配置（d = B/J）：−ω0 与 −(d+ω0) 二重
 *     β1 = d + 3ω0,  β2 = d·ω0 + 3ω0²,  β3 = ω0·(d+ω0)²
 *   d=0 时退化为 β1=3ω0, β2=3ω0², β3=ω0³（三重极点 −ω0）
 *
 * 需要调的就一个：w0（观测器带宽，rad/s）。
 * J、B 用和 LQR 模块同一套测出来的值；B 接进来以后 z3 只剩电机以外的力。
 */

typedef struct
{
    float w0; // 观测器带宽，rad/s（越大追得越快、也越容易吃噪声）
    float J;  // 转动惯量，kg·m^2（b0 = 1/J）
    float B;  // 等效粘性阻尼，N·m·s/rad
} YawEsoConfig_t;

typedef struct
{
    float z1; // 估计角度，rad
    float z2; // 估计角速度，rad/s
    float z3; // 估计的等效扰动（角加速度单位），rad/s^2
} YawEsoState_t;

/* 上电/复位时调：用当前实测角度、角速度初始化估计值，偏差(z3) 置 0 */
void YawEso_Init(YawEsoState_t *s, float theta0, float omega0);
void YawEso_Reset(YawEsoState_t *s, float theta0, float omega0);

/* 每个控制周期调一次。
 * theta_meas : 实测角度，rad（唯一进来的测量量）
 * u_prev     : 上一周期真正下发给电机的力矩，N·m
 * dt         : 控制周期，s
 */
void YawEso_Update(YawEsoState_t *s, const YawEsoConfig_t *c,
                   float theta_meas, float u_prev, float dt);

/* 把估计出来的扰动换成补偿力矩：τ_eso = −k_eso · J · z3，N·m
 * k_eso : 补偿增益（0=不补，1=全补）
 */
float YawEso_CompTorque(const YawEsoState_t *s, float J, float k_eso);
