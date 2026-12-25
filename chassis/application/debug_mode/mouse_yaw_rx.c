#include "robot_def.h"
#if GIMBAL_BENCH
#include "mouse_yaw_rx.h"
#include "bsp_can.h"
#include <math.h>
#include <string.h>

#define MOUSE_YAW_CAN_ID 0x31Bu
#define MOUSE_YAW_DUMMY_TX 0x31Cu
#define MOUSE_YAW_TIMEOUT_MS 30u

volatile float mouse_yaw_max_rate = 6.0f;
volatile float mouse_yaw_tau_s = 0.012f;
volatile float mouse_yaw_rem_max = 1.0f;
volatile float mouse_yaw_rem_angle = 0.f;

typedef struct
{
    float acc;      // 0x31B 模式 1 为鼠标累计角 rad，2 为摇杆角速度 rad/s
    uint32_t tick;
    uint8_t valid, received;
} MouseYawRxFrame;

static volatile MouseYawRxFrame rx_frame;
static float consumed_acc;
static uint8_t prev_on;

static void ReceiveMouseYaw(CANInstance *can)
{
    if (can->rx_len != 8)
        return;
    float acc;
    memcpy(&acc, can->rx_buff, 4);
    if (!isfinite(acc) || fabsf(acc) > 100.f)
        return;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    rx_frame.acc = acc;
    rx_frame.tick = HAL_GetTick();
    const uint8_t mode = can->rx_buff[6];
    rx_frame.valid = mode == 1u || (mode == 2u && fabsf(acc) <= 1.f) ? mode : 0u;
    rx_frame.received = 1;
    __set_PRIMASK(mask);
}

void MouseYawRxInit(void)
{
    CAN_Init_Config_s cfg = {.can_handle = &hcan1, .tx_id = MOUSE_YAW_DUMMY_TX,
                             .rx_id = MOUSE_YAW_CAN_ID, .can_module_callback = ReceiveMouseYaw};
    CANRegister(&cfg);
}

uint8_t MouseYawLinkActive(void)
{
    uint8_t active;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    active = rx_frame.received && rx_frame.valid && (HAL_GetTick() - rx_frame.tick < MOUSE_YAW_TIMEOUT_MS);
    __set_PRIMASK(mask);
    return active;
}

float MouseYawRxStep(float dt, uint8_t run, uint8_t *active)
{
    MouseYawRxFrame s;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    s.acc = rx_frame.acc;
    s.tick = rx_frame.tick;
    s.valid = rx_frame.valid;
    s.received = rx_frame.received;
    __set_PRIMASK(mask);
    const uint32_t now = HAL_GetTick();
    const uint8_t on = run && s.received && s.valid && (now - s.tick < MOUSE_YAW_TIMEOUT_MS);
    *active = on;

    const float max_rate = isfinite(mouse_yaw_max_rate) ? fmaxf(0.f, mouse_yaw_max_rate) : 0.f;
    const float tau = isfinite(mouse_yaw_tau_s) ? fmaxf(0.001f, mouse_yaw_tau_s) : 0.012f;
    const float rem_max = fmaxf(0.f, mouse_yaw_rem_max);

    mask = __get_PRIMASK();
    __disable_irq();
    float rem = mouse_yaw_rem_angle;
    float step = 0.f;
    if (on && s.valid == 2u && dt > 0.f)
    {
        rem = 0.f;
        prev_on = 0;
        step = s.acc * dt;
    }
    else if (!on || !(dt > 0.f))
    {
        rem = 0.f;
        consumed_acc = s.acc;
        prev_on = 0;
    }
    else
    {
        // 恢复激活的首拍对齐基准不补旧账，避免断流恢复时一次性倾泻积压增量。
        const float delta = prev_on ? (s.acc - consumed_acc) : 0.f;
        consumed_acc = s.acc;
        prev_on = 1;
        rem += isfinite(delta) ? delta : 0.f;
        if (!isfinite(rem))
            rem = 0.f;
        rem = fminf(rem_max, fmaxf(-rem_max, rem));
        const float rate = fminf(max_rate, fmaxf(-max_rate, rem / tau));
        step = rate * dt;
        rem -= step;
    }
    mouse_yaw_rem_angle = rem;
    __set_PRIMASK(mask);
    return isfinite(step) ? step : 0.f;
}
#endif
