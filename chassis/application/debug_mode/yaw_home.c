#include "robot_def.h"
#if GIMBAL_BENCH
#include "yaw_home.h"
#include "bsp_can.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

// 与云台偏置接收模块约定：tx_id=0x31D（对端 rx_id），本地占位 rx_id=0x31E（不发送）。
#define IMU_ZERO_CAN_ID 0x31Du
#define IMU_ZERO_DUMMY_RX 0x31Eu
#define RAD2DEG 57.29577951f
#define ALIGN_SEND_MIN_MS 200u
#define ALIGN_SEND_MAX_MS 1200u
#define ALIGN_SETTLE_MS 80u

volatile uint8_t yaw_home_auto_enable = 1;
volatile uint8_t yaw_home_need_enable = 1;
volatile uint8_t yaw_home_trigger = 0;
volatile float yaw_home_speed = 1.5f;
volatile float yaw_home_enc_tol = 0.01f;
volatile float yaw_home_still_rad_s = 0.05f;
volatile uint32_t yaw_home_settle_ms = 200u;
volatile uint32_t yaw_home_timeout_ms = 5000u;
volatile uint8_t yaw_home_state = 0;
volatile uint8_t yaw_home_fault = 0;

// 执行顺序 S_IDLE(0) → S_TURN(2) → S_ALIGN(1) → S_DONE(3)；数值保持兼容，S_FAULT(4) 保留不再进入。
enum { S_IDLE = 0, S_ALIGN = 1, S_TURN = 2, S_DONE = 3, S_FAULT = 4 };

static CANInstance *zero_can;
static uint32_t state_ms, last_step_ms, last_tx_ms, still_ms;
static uint16_t tx_seq;
static float align_target_deg, align_send_ms, ramp_dest, target_angle;

static float wrap_pi_local(float a)
{
    while (a > 3.14159265359f) a -= 6.28318530718f;
    while (a < -3.14159265359f) a += 6.28318530718f;
    return a;
}

static float wrap_deg180(float d)
{
    while (d > 180.f) d -= 360.f;
    while (d < -180.f) d += 360.f;
    return d;
}

static void SendAlignFrame(float target_deg, uint8_t active)
{
    if (!zero_can)
        return;
    uint8_t *p = zero_can->tx_buff;
    memcpy(p, &target_deg, 4);
    const uint16_t seq = tx_seq++;
    p[4] = (uint8_t)seq;
    p[5] = (uint8_t)(seq >> 8);
    p[6] = active;
    p[7] = 0u;
    taskENTER_CRITICAL();
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1))
        (void)CANTransmit(zero_can, 0.f);
    taskEXIT_CRITICAL();
}

void YawHomeInit(void)
{
    CAN_Init_Config_s cfg = {.can_handle = &hcan1, .tx_id = IMU_ZERO_CAN_ID, .rx_id = IMU_ZERO_DUMMY_RX};
    zero_can = CANRegister(&cfg);
}

void YawHomeStop(void)
{
    yaw_home_trigger = 0;
    // 拨杆撤力等中断直接放弃在途回正并交还正常控制，不残留撤力锁死状态；故障观测标志保持不变。
    if (yaw_home_state == S_ALIGN || yaw_home_state == S_TURN) yaw_home_state = S_DONE;
    state_ms = HAL_GetTick();
    still_ms = 0;
}

static YawHomeCtrl_e EnterTurning(uint32_t now, float feedback, float rel_enc_rad)
{
    // 目标=当前反馈-当前编码器偏角，使电机先回到编码器零位（机头零位）；差值在 ±π 内为最短路径。
    ramp_dest = feedback - wrap_pi_local(rel_enc_rad);
    target_angle = feedback;
    still_ms = 0;
    state_ms = now;
    last_step_ms = now;
    yaw_home_state = S_TURN;
    yaw_home_fault = 0;
    return YAW_HOME_CTRL_DRIVE;
}

static YawHomeCtrl_e AbandonToNormal(void)
{
    // 超时/反馈丢失只放弃本次回正并交还正常控制，fault 仅作观测，不进永久撤力锁死。
    yaw_home_state = S_DONE;
    yaw_home_fault = 1;
    return YAW_HOME_CTRL_NORMAL;
}

static YawHomeCtrl_e StartAlign(uint32_t now, float feedback, float rel_enc_rad)
{
    align_target_deg = wrap_pi_local(rel_enc_rad) * RAD2DEG;
    const float delta_deg = fabsf(wrap_deg180(align_target_deg - wrap_deg180(feedback * RAD2DEG)));
    // 与云台偏置平滑速率匹配估算装载时间，留 80 ms 余量。
    const float need_ms = delta_deg / 500.f * 1000.f + 80.f;
    align_send_ms = need_ms < (float)ALIGN_SEND_MIN_MS ? (float)ALIGN_SEND_MIN_MS :
                    need_ms > (float)ALIGN_SEND_MAX_MS ? (float)ALIGN_SEND_MAX_MS : need_ms;
    still_ms = 0;
    state_ms = now;
    last_tx_ms = now;
    yaw_home_state = S_ALIGN;
    yaw_home_fault = 0;
    SendAlignFrame(align_target_deg, 1u);
    return YAW_HOME_CTRL_HOLD_OFF;
}

YawHomeCtrl_e YawHomeStep(uint8_t feedback_ok, float feedback, float rel_enc_rad,
                          float speed_rad_s, uint8_t bench_enable_on, uint8_t home_key_edge,
                          float *target_rad)
{
    const uint32_t now = HAL_GetTick();
    uint32_t dt_ms = now - last_step_ms;
    if (dt_ms == 0) dt_ms = 1;
    if (dt_ms > 10) dt_ms = 10;
    last_step_ms = now;
    const float dt_s = (float)dt_ms * 0.001f;

    const uint8_t ep_req = yaw_home_trigger != 0;
    if (ep_req)
        yaw_home_trigger = 0; // 消费清零，便于观察及下次触发
    const uint8_t req = home_key_edge || ep_req;

    // 手动重触发：仅 DONE/FAULT/IDLE 接受；默认要求 Yaw 已使能，首次上电自动流程不受影响。
    // 重触发与上电一致走完整「电机回编码器零位 → 重写 IMU yaw 零点偏置」流程。
    if (req && (yaw_home_state == S_DONE || yaw_home_state == S_FAULT || yaw_home_state == S_IDLE))
    {
        if (feedback_ok && (!yaw_home_need_enable || bench_enable_on))
            return EnterTurning(now, feedback, rel_enc_rad);
    }

    switch (yaw_home_state)
    {
    case S_IDLE:
        if (!yaw_home_auto_enable && feedback_ok)
        {
            yaw_home_state = S_DONE;
            yaw_home_fault = 0;
            return YAW_HOME_CTRL_NORMAL;
        }
        if (!feedback_ok)
            state_ms = now;
        else if (now - state_ms >= 100u)
            return EnterTurning(now, feedback, rel_enc_rad);
        return YAW_HOME_CTRL_HOLD_OFF;

    case S_ALIGN:
    {
        // 电机已回编码器零位后装载偏置：把 IMU yaw 零点重定位到当前编码器偏角（≈0）；装载窗口短暂 HOLD_OFF 避免角度环追赶斜坡偏置。
        if (!feedback_ok || now - state_ms > 5000u)
            return AbandonToNormal();
        align_target_deg = wrap_pi_local(rel_enc_rad) * RAD2DEG;
        const uint32_t elapsed = now - state_ms;
        if (elapsed < (uint32_t)align_send_ms)
        {
            if (now - last_tx_ms >= 5u)
            {
                SendAlignFrame(align_target_deg, 1u);
                last_tx_ms = now;
            }
            return YAW_HOME_CTRL_HOLD_OFF;
        }
        if (elapsed < (uint32_t)align_send_ms + ALIGN_SETTLE_MS)
        {
            if (now - last_tx_ms >= 5u)
            {
                SendAlignFrame(align_target_deg, 0u);
                last_tx_ms = now;
            }
            return YAW_HOME_CTRL_HOLD_OFF;
        }
        yaw_home_state = S_DONE;
        yaw_home_fault = 0;
        return YAW_HOME_CTRL_NORMAL;
    }

    case S_TURN:
    {
        // 去掉原 0.25 rad 反增保护：手动拨动或外力干扰不判故障，仅超时/反馈丢失放弃回正交权。
        if (!feedback_ok || now - state_ms > yaw_home_timeout_ms)
            return AbandonToNormal();
        float speed = yaw_home_speed;
        if (!isfinite(speed)) speed = 1.5f;
        if (speed < 0.05f) speed = 0.05f;
        if (speed > 8.f) speed = 8.f;
        const float diff = ramp_dest - target_angle;
        const float step_max = speed * dt_s;
        target_angle += fminf(step_max, fmaxf(-step_max, diff));
        *target_rad = target_angle;

        const float tol = fmaxf(0.001f, yaw_home_enc_tol);
        const float still = fmaxf(0.005f, yaw_home_still_rad_s);
        if (fabsf(rel_enc_rad) < tol && fabsf(speed_rad_s) < still &&
            fabsf(target_angle - ramp_dest) < 0.02f)
            still_ms += dt_ms;
        else
            still_ms = 0;

        if (still_ms >= yaw_home_settle_ms)
            return StartAlign(now, feedback, rel_enc_rad);
        return YAW_HOME_CTRL_DRIVE;
    }

    case S_DONE:
    default:
        return YAW_HOME_CTRL_NORMAL;
    }
}
#endif
