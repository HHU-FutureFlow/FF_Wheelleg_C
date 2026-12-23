#ifndef GIMBAL_BENCH
#include "robot_def.h"
#endif
#if GIMBAL_BENCH
#include "sp_protocol.h"
#include "bsp_usb.h"
#include "crc_ref.h"
#include <math.h>
#include <string.h>

_Static_assert(sizeof(SPTarget) == 29 && sizeof(SPFeedback) == 43, "SP wire size");
volatile uint8_t sp_aim_request;
volatile float sp_bullet_speed = 20.f;
volatile uint32_t sp_crc_errors, sp_invalid, sp_rx_dt_ms, sp_tx_ok, sp_tx_busy, sp_tx_fail;
volatile SPSnapshot sp_latest;
static volatile uint8_t requested_at_rx;
static uint8_t *usb_rx;
static uint8_t frame[sizeof(SPTarget)];
static unsigned used;

static void Receive(uint16_t len)
{
    if (!usb_rx) return;
    for (unsigned i = 0; i < len; ++i)
    {
        frame[used++] = usb_rx[i];
        if (used < sizeof(frame) && frame[0] == 'S' && (used == 1 || frame[1] == 'P'))
            continue;
        if (used == sizeof(frame))
        {
            if (Verify_CRC16_Check_Sum(frame, used))
            {
                SPTarget t;
                memcpy(&t, frame, sizeof(t));
                if (t.mode > 2 || !(fabsf(t.yaw) <= 3.142f && fabsf(t.pitch) <= 1.571f) ||
                    !isfinite(t.yaw_vel) || !isfinite(t.yaw_acc) ||
                    !isfinite(t.pitch_vel) || !isfinite(t.pitch_acc))
                {
                    ++sp_invalid;
                    t.mode = 0;
                }
                uint32_t now = HAL_GetTick();
                sp_rx_dt_ms = now - sp_latest.tick;
                requested_at_rx = sp_aim_request == 1;
                sp_latest = (SPSnapshot){t, now, sp_latest.count + 1u};
                used = 0;
                continue;
            }
            ++sp_crc_errors;
        }
        // 错位时保留帧内下一处 SP 或包尾单独的 S。
        unsigned n = 1;
        while (n < used && (frame[n] != 'S' || (n + 1 < used && frame[n+1] != 'P'))) ++n;
        used -= n;
        memmove(frame, frame + n, used);
    }
}

void SPProtocolInit(void)
{
    usb_rx = USBInit((USB_Init_Config_s){.rx_cbk = Receive});
}

uint8_t SPProtocolGetSnapshot(SPSnapshot *out)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = sp_latest;
    uint8_t requested = requested_at_rx;
    __set_PRIMASK(mask);
    return requested && sp_aim_request == 1 && out->target.mode != 0 &&
           HAL_GetTick() - out->tick < SP_TIMEOUT_MS;
}

void SPProtocolSend(const float q[4], float yaw, float yaw_rate, float pitch, float pitch_rate)
{
    // CDC 异步持有上一帧，BUSY 时只重写尚未提交的槽。
    static SPFeedback slots[2];
    static unsigned slot;
    SPFeedback *t = &slots[slot];
    *t = (SPFeedback){.head = {'S','P'}, .mode = sp_aim_request == 1,
                      .yaw = yaw, .yaw_vel = yaw_rate, .pitch = pitch,
                      .pitch_vel = pitch_rate, .bullet_speed = sp_bullet_speed};
    memcpy(t->q, q, sizeof(t->q));
    Append_CRC16_Check_Sum((uint8_t *)t, sizeof(*t));
    uint8_t status = USBTransmit((uint8_t *)t, sizeof(*t));
    if (status == USBD_OK) { slot ^= 1u; ++sp_tx_ok; }
    else if (status == USBD_BUSY) ++sp_tx_busy;
    else ++sp_tx_fail;
}
#endif
