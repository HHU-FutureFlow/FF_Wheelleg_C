#include "robot_def.h"
#if GIMBAL_BENCH
#include "mouse_bench.h"
#include "vision_target_tx.h"
#include "gimbal_imu_tx.h"
#include "bsp_can.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

// 与 0x317/0x318、0x319/0x31A 相同惯例：发送端 tx_id 为对端 rx_id，rx_id 仅占位不发送。
#define MOUSE_YAW_CAN_ID 0x31Bu
#define MOUSE_YAW_DUMMY_RX 0x31Cu

volatile uint8_t mouse_bench_enable = 1;
volatile float mouse_yaw_rad_per_count = 0.0015f;
volatile float mouse_pitch_rad_per_count = 0.0015f;
volatile int8_t mouse_yaw_dir = 1;
volatile int8_t mouse_pitch_dir = 1; // 2026-12-25 定稿反转 Pitch 方向（原 -1 手感反逻辑）
volatile float mouse_pitch_max_rate = 3.0f;   // 2026-12-25 台架定稿 3.0 rad/s
volatile float mouse_pitch_tau_s = 0.012f;
volatile float mouse_pitch_rem_max = 0.3f;    // 2026-12-25 台架定稿 0.3 rad
volatile float mouse_pitch_rem_angle = 0.f;
volatile uint8_t mouse_sw_ready = 0;
volatile uint32_t mouse_can_tx_drops = 0;

extern volatile uint32_t rc_frame_seq;

static CANInstance *mouse_can;
static float yaw_total_cmd;
static uint32_t last_frame_seq;
// 同一字节发布控制源，未接遥控时由自瞄接管。0x31B 第 7 字节区分累计量与速率。
enum { BENCH_STOP, BENCH_MOUSE, BENCH_STICK, BENCH_VISION };
static volatile uint8_t bench_source = BENCH_STOP; // 等待首份遥控在线状态快照
static volatile float stick_pitch_rate;
static uint8_t sw_en_armed, sw_en_stopped = 1;

static float clampf_local(float v, float lim)
{
    return fminf(lim, fmaxf(-lim, v));
}

void MouseBenchInit(void)
{
    CAN_Init_Config_s cfg = {.can_handle = &hcan1, .tx_id = MOUSE_YAW_CAN_ID, .rx_id = MOUSE_YAW_DUMMY_RX};
    mouse_can = CANRegister(&cfg);
}

uint8_t BenchOutputAllowed(void)
{
    return bench_source != BENCH_STOP;
}

uint8_t BenchVisionAllowed(void)
{
    return bench_source == BENCH_VISION;
}

void MouseBenchUpdate(const RC_ctrl_t *rc, uint8_t online, float yaw_rate, float pitch_rate)
{
    // 左拨杆 switch_left 为使能：先见上挡解锁，中/下挡使能；上拨停止（沿用正式 SW 使能动作语义）。
    if (online)
    {
        if (switch_is_up(rc->rc.switch_left))
        {
            sw_en_armed = 1u;
            sw_en_stopped = 1u;
        }
        else if ((switch_is_down(rc->rc.switch_left) || switch_is_mid(rc->rc.switch_left)) && sw_en_armed)
        {
            sw_en_stopped = 0u;
        }
    }
    const uint8_t ready = online && !sw_en_stopped &&
        (switch_is_mid(rc->rc.switch_left) || switch_is_down(rc->rc.switch_left));
    const uint8_t stick = ready && switch_is_mid(rc->rc.switch_right);
    const uint8_t ok = ready && mouse_bench_enable == 1u && switch_is_down(rc->rc.switch_right);
    const uint8_t vision = !online || (ready && switch_is_up(rc->rc.switch_right));
    stick_pitch_rate = stick && isfinite(pitch_rate) ? pitch_rate : 0.f;
    bench_source = vision ? BENCH_VISION : stick ? BENCH_STICK : ok ? BENCH_MOUSE : BENCH_STOP;
    mouse_sw_ready = ok;
    const uint32_t seq = rc_frame_seq;
    if (!ok)
    {
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        mouse_pitch_rem_angle = 0.f;
        __set_PRIMASK(mask);
        yaw_total_cmd = 0.f;
        last_frame_seq = seq; // 对齐序号，重开时不把关闭期间旧帧当新输入
    }
    else if (seq != last_frame_seq)
    {
        last_frame_seq = seq;
        // 角度守恒入账：新帧增量 × 灵敏度只累加一次，余量池后续原量放完。
        const float dyaw = (float)mouse_yaw_dir * (float)rc->mouse.x * mouse_yaw_rad_per_count;
        const float dpitch = (float)mouse_pitch_dir * (float)rc->mouse.y * mouse_pitch_rad_per_count;
        if (isfinite(dyaw))
            yaw_total_cmd += dyaw;
        const float rem_max = fmaxf(0.f, mouse_pitch_rem_max);
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        float rem = mouse_pitch_rem_angle + (isfinite(dpitch) ? dpitch : 0.f);
        mouse_pitch_rem_angle = isfinite(rem) ? clampf_local(rem, rem_max) : 0.f;
        __set_PRIMASK(mask);
    }

    // 200 Hz 发送当前源；退出手动时也发送无效帧，清除对端余量。
    if (mouse_can)
    {
        uint8_t *p = mouse_can->tx_buff;
        static uint16_t seq_counter;
        const uint16_t seq16 = seq_counter++;
        const float value = stick && isfinite(yaw_rate) ? yaw_rate : yaw_total_cmd;
        memcpy(p, &value, 4);
        p[4] = (uint8_t)seq16;
        p[5] = (uint8_t)(seq16 >> 8);
        p[6] = stick ? BENCH_STICK : ok ? BENCH_MOUSE : 0u;
        p[7] = 0u;
        taskENTER_CRITICAL();
        if (!GimbalImuCommandIsBusy() && HAL_CAN_GetTxMailboxesFreeLevel(&hcan1))
        {
            if (!CANTransmit(mouse_can, 0.f))
                ++mouse_can_tx_drops;
        }
        else
        {
            ++mouse_can_tx_drops;
        }
        taskEXIT_CRITICAL();
    }
}

uint8_t MouseBenchPitchActive(void)
{
    const uint8_t source = bench_source;
    return source == BENCH_MOUSE || source == BENCH_STICK;
}

float MouseBenchPitchStep(float dt, uint8_t run, uint8_t *active)
{
    const uint8_t source = bench_source;
    if (run && source == BENCH_STICK && dt > 0.f)
    {
        *active = 1;
        return stick_pitch_rate * dt;
    }
    const uint8_t on = run && source == BENCH_MOUSE && mouse_bench_enable == 1u;
    *active = on;
    if (!on || !(dt > 0.f))
    {
        if (!on)
        {
            uint32_t mask = __get_PRIMASK();
            __disable_irq();
            mouse_pitch_rem_angle = 0.f;
            __set_PRIMASK(mask);
        }
        return 0.f;
    }
    const float tau = isfinite(mouse_pitch_tau_s) ? fmaxf(0.001f, mouse_pitch_tau_s) : 0.012f;
    const float max_rate = isfinite(mouse_pitch_max_rate) ? fmaxf(0.f, mouse_pitch_max_rate) : 0.f;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    float rem = mouse_pitch_rem_angle;
    float rate = fminf(max_rate, fmaxf(-max_rate, rem / tau));
    const float step = rate * dt;
    rem -= step;
    mouse_pitch_rem_angle = rem;
    __set_PRIMASK(mask);
    return isfinite(step) ? step : 0.f;
}
#endif
