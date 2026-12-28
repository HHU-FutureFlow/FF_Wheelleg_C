"""Yaw 上电/按键回正 + 云台 INS 零点装载跨模块主机仿真测试（编译真实 yaw_home.c 与 imu_yaw_zero_rx.c）。"""
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
G_DIR = ROOT / 'gimbal/application/debug_mode'
C_DIR = ROOT / 'chassis/application/debug_mode'


def run():
    with tempfile.TemporaryDirectory(prefix='yaw-home-') as tmp:
        p = Path(tmp)
        stubs = p / 'stubs'
        stubs.mkdir()
        (stubs / 'robot_def.h').write_text('#pragma once\n', encoding='utf8')
        (stubs / 'FreeRTOS.h').write_text('#pragma once\n', encoding='utf8')
        (stubs / 'task.h').write_text(
            '#pragma once\n#define taskENTER_CRITICAL() ((void)0)\n#define taskEXIT_CRITICAL() ((void)0)\n',
            encoding='utf8')
        (stubs / 'ins_task.h').write_text(
            '#pragma once\n#include <stdint.h>\nextern volatile float ins_yaw_offset_deg;\n'
            'typedef struct { float YawTotalAngle, Yaw; } StubQekf_t;\nextern StubQekf_t QEKF_INS;\n',
            encoding='utf8')
        (stubs / 'bsp_can.h').write_text(
            '#pragma once\n#include <stdint.h>\n'
            'typedef struct CANInstance { uint8_t tx_buff[8]; uint8_t rx_buff[8]; uint32_t rx_len; '
            'void (*cb)(struct CANInstance *); uint32_t tx_id, rx_id; } CANInstance;\n'
            'typedef struct { int *can_handle; uint32_t tx_id, rx_id; void (*can_module_callback)(CANInstance *); } CAN_Init_Config_s;\n'
            'extern int hcan1;\nCANInstance *CANRegister(CAN_Init_Config_s *cfg);\n'
            'uint8_t CANTransmit(CANInstance *c, float timeout);\n'
            'uint32_t HAL_CAN_GetTxMailboxesFreeLevel(int *h);\nuint32_t HAL_GetTick(void);\n'
            '#define __get_PRIMASK() mock_get_primask()\n#define __disable_irq() mock_disable_irq()\n'
            '#define __set_PRIMASK(m) mock_set_primask(m)\n'
            'uint32_t mock_get_primask(void);\nvoid mock_disable_irq(void);\nvoid mock_set_primask(uint32_t m);\n',
            encoding='utf8')

        (stubs / 'gimbal_imu_tx.h').write_text(
            '#pragma once\nstatic uint8_t busy;\nstatic uint8_t GimbalImuCommandIsBusy(void){return busy;}\n',
            encoding='utf8')

        main_c = r'''
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>

static uint32_t irq_g;
uint32_t mock_get_primask(void){ return irq_g; }
void mock_disable_irq(void){ irq_g = 1; }
void mock_set_primask(uint32_t m){ irq_g = m; }
#include "bsp_can.h"

int hcan1;
static uint32_t tick_ms;
uint32_t HAL_GetTick(void){ return tick_ms; }
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(int *h){ (void)h; return 3; }

static CANInstance pool[8];
static int pool_n;
CANInstance *CANRegister(CAN_Init_Config_s *cfg){
    CANInstance *c = &pool[pool_n++];
    memset(c, 0, sizeof(*c));
    c->tx_id = cfg->tx_id; c->rx_id = cfg->rx_id; c->cb = cfg->can_module_callback;
    return c;
}
uint8_t CANTransmit(CANInstance *c, float t){
    (void)t;
    for (int i = 0; i < pool_n; ++i){
        if (pool[i].rx_id == c->tx_id && pool[i].cb){
            memcpy(pool[i].rx_buff, c->tx_buff, 8);
            pool[i].rx_len = 8;
            pool[i].cb(&pool[i]);
        }
    }
    return 1;
}

#include "yaw_home.c"
#define wrap_deg180 wrap_deg180_rx
#include "imu_yaw_zero_rx.c"
#undef wrap_deg180
#include "yaw_calib_tx.c"
#include "yaw_calib_rx.c"

volatile float ins_yaw_offset_deg;
StubQekf_t QEKF_INS;

static float wrap180(float d){
    while (d > 180.f) d -= 360.f;
    while (d <= -180.f) d += 360.f;
    return d;
}

static float imu_raw_total_deg, unwrap_turns, prev_yaw_deg;
static float sim_theta, sim_mv, sim_fb;

static float Unwrap0x315(float out_deg){
    if (out_deg - prev_yaw_deg > 180.f) unwrap_turns -= 360.f;
    else if (out_deg - prev_yaw_deg < -180.f) unwrap_turns += 360.f;
    prev_yaw_deg = out_deg;
    return unwrap_turns + out_deg;
}

static void reset_all(void){
    yaw_home_state = yaw_home_fault = yaw_home_trigger = 0;
    state_ms = 0; last_step_ms = 0; last_tx_ms = 0; still_ms = 0; tx_seq = 0;
    align_target_deg = 0; align_send_ms = 0; ramp_dest = 0; target_angle = 0;
    tracking = 0;
    memset((void *)&cmd_rx, 0, sizeof(cmd_rx));
    imu_zero_rx_count = 0;
    pool_n = 0;
}

static void sim_step(uint8_t bench_on, uint8_t key_edge){
    for (int k = 0; k < 2; ++k){
        imu_raw_total_deg += sim_mv * 0.001f * 57.29577951f;
        QEKF_INS.YawTotalAngle = imu_raw_total_deg;
        ImuYawZeroRxStep();
        tick_ms += 1;
    }
    sim_fb = Unwrap0x315(wrap180(imu_raw_total_deg - ins_yaw_offset_deg)) * (3.14159265359f / 180.f);
    float target = 0.f;
    YawHomeCtrl_e m = YawHomeStep(1, sim_fb, sim_theta, sim_mv, bench_on, key_edge, &target);
    if (m == YAW_HOME_CTRL_DRIVE){
        float rate = 6.f * (target - sim_fb);
        if (rate > 3.f) rate = 3.f;
        if (rate < -3.f) rate = -3.f;
        sim_mv = rate;
    } else sim_mv = 0.f;
    sim_theta += sim_mv * 0.002f;
}

static void fresh_boot(float init_theta){
    reset_all();
    tick_ms = 0;
    imu_raw_total_deg = 0.f; ins_yaw_offset_deg = 0.f; QEKF_INS.YawTotalAngle = 0.f;
    unwrap_turns = 0.f; sim_mv = 0.f; sim_fb = 0.f;
    prev_yaw_deg = 0.f;
    sim_theta = init_theta;
    yaw_home_auto_enable = 1; yaw_home_need_enable = 1; yaw_home_speed = 1.5f;
    YawHomeInit(); ImuYawZeroRxInit();
}

int main(void){
    // 0. YawHomeStop：转动中取消直接放弃回正交还正常控制（S_DONE），丢弃未消费触发
    fresh_boot(.6f);
    for(int i=0;i<1000 && yaw_home_state!=2;i++) sim_step(1,0);
    assert(yaw_home_state==2);
    yaw_home_trigger=1;YawHomeStop();
    assert(yaw_home_state==3 && !yaw_home_trigger);
    float out_t = 0.f;
    assert(YawHomeStep(1, sim_fb, sim_theta, 0.f, 1, 0, &out_t) == YAW_HOME_CTRL_NORMAL);

    // 1. 上电初始偏 +0.6 rad（约 34°）→ 先电机回编码器零位(S_TURN=2) 再重写偏置(S_ALIGN=1) 最后交权(S_DONE=3)
    fresh_boot(0.6f);
    int saw_turn = 0, saw_align = 0, align_after_turn = 0, turn_steps = 0;
    float prev_fb = 0.f;
    for (int i = 0; i < 6000 && !(yaw_home_state == 3 && saw_turn && saw_align); ++i){
        sim_step(0, 0);
        if (yaw_home_state == 2) { saw_turn = 1; turn_steps++; }
        if (yaw_home_state == 1) { saw_align = 1; if (saw_turn) align_after_turn = 1; }
        if (yaw_home_state == 2 && turn_steps > 3) assert(fabsf(sim_fb - prev_fb) < 0.2f); // 回正闭环反馈无大跳变
        prev_fb = sim_fb;
        assert(yaw_home_state != 4);
    }
    assert(saw_turn && saw_align && align_after_turn && yaw_home_state == 3 && yaw_home_fault == 0);
    assert(fabsf(sim_theta) < 0.012f); // 电机物理回到编码器零位
    assert(fabsf(sim_fb) < 0.05f);     // 重写偏置后 IMU yaw 反馈也落在零点附近
    float offset_after_home = ins_yaw_offset_deg;
    assert(fabsf(offset_after_home) > 0.2f); // 产生了非零 IMU 输出偏置
    assert(YawHomeStep(1, sim_fb, sim_theta, 0.f, 1, 0, &out_t) == YAW_HOME_CTRL_NORMAL);

    // 2. 手动把云台拨偏约 80° 后再 EP 重触发：不自动进保护；无许可拒绝；有许可走完整流程重写偏置
    sim_theta += 1.4f;
    imu_raw_total_deg += 1.4f * 57.29577951f;
    for (int i = 0; i < 10; ++i) sim_step(1, 0);
    assert(yaw_home_state == 3 && yaw_home_fault == 0);

    yaw_home_trigger = 1;
    sim_step(0, 0); // 无跨板许可拒绝重触发
    assert(yaw_home_state == 3 && yaw_home_trigger == 0);

    yaw_home_trigger = 1;
    int re_turn = 0, re_align = 0;
    uint32_t t0 = tick_ms;
    while (tick_ms - t0 < 8000){
        sim_step(1, 0);
        if (yaw_home_state == 2) re_turn = 1;
        if (yaw_home_state == 1 && re_turn) re_align = 1;
        assert(yaw_home_state != 4);
        if (yaw_home_state == 3 && re_turn && re_align) break;
    }
    assert(yaw_home_state == 3 && yaw_home_fault == 0 && re_turn && re_align);
    assert(fabsf(sim_theta) < 0.012f);
    assert(fabsf(sim_fb) < 0.05f);
    assert(fabsf(ins_yaw_offset_deg - offset_after_home) < 3.f); // 重定位后偏置收敛一致

    // 3. 回正转动超时不进永久故障锁死：置 fault=1 观测并交还正常控制
    fresh_boot(0.5f);
    for(int i=0;i<1000 && yaw_home_state!=2;i++) sim_step(1,0);
    assert(yaw_home_state==2);
    float out_t2 = 0.f;
    uint32_t ts = HAL_GetTick();
    YawHomeCtrl_e m = YAW_HOME_CTRL_DRIVE;
    while (HAL_GetTick() - ts < yaw_home_timeout_ms + 50u){
        tick_ms += 10u; // 模拟电机卡住不动，只推进时间
        m = YawHomeStep(1, 0.5f, 0.5f, 0.f, 1, 0, &out_t2);
        assert(yaw_home_state != 4);
        if (yaw_home_state == 3) break;
        assert(m == YAW_HOME_CTRL_DRIVE);
    }
    assert(m == YAW_HOME_CTRL_NORMAL && yaw_home_state == 3 && yaw_home_fault == 1);
    assert(YawHomeStep(1, 0.6f, 0.6f, 0.f, 1, 0, &out_t2) == YAW_HOME_CTRL_NORMAL);

    // 4. 去掉 0.25 rad 反增保护：转动中人为拨偏不判故障；S_ALIGN 反馈丢失仅放弃交权不锁死
    fresh_boot(0.5f);
    sim_step(1, 1); // key_edge=1 触发进入 TURN（bench_on=1）
    assert(yaw_home_state == 2);
    sim_theta += 0.35f;
    for (int i = 0; i < 20; ++i){
        sim_step(1, 0);
        assert(yaw_home_state != 4 && yaw_home_fault == 0);
    }
    fresh_boot(0.5f);
    for (int i = 0; i < 6000 && yaw_home_state != 1; ++i) sim_step(1, 0);
    assert(yaw_home_state == 1);
    assert(YawHomeStep(0, sim_fb, sim_theta, 0.f, 1, 0, &out_t2) == YAW_HOME_CTRL_NORMAL);
    assert(yaw_home_state == 3 && yaw_home_fault == 1);

    // 真实收发模块经模拟 CAN 环回，缺页、忙碌或无效采样不能刷新时间。
    YawCalibTxInit();
    YawCalibRxInit();
    YawCalibRxUpdate();
    assert(!yaw_calib_online && yaw_calib_age_ms == UINT32_MAX);
    QEKF_INS.Yaw = -132.25f;
    ins_yaw_offset_deg = 720.5f;
    imu_zero_smooth_deg = -33.25f;
    cmd_rx.target = 17.5f;
    imu_zero_rx_count = 70001;
    tick_ms += 50;
    YawCalibTxStep(1);
    YawCalibTxStep(1);
    YawCalibRxUpdate();
    assert(!yaw_calib_online);
    tick_ms += 50;
    QEKF_INS.Yaw = 57.25f;
    YawCalibTxStep(1);
    YawCalibRxUpdate();
    assert(!yaw_calib_online);
    YawCalibTxStep(1);
    YawCalibTxStep(1);
    YawCalibRxUpdate();
    assert(yaw_calib_online && yaw_calib_age_ms == 0);
    assert(yaw_imu_raw_deg == 57.25f && yaw_imu_offset_deg == 720.5f);
    assert(yaw_imu_zero_target_deg == 17.5f && yaw_imu_zero_smooth_deg == -33.25f);
    assert(yaw_imu_zero_rx_count == 70001);
    tick_ms += 50;
    busy = 1;
    for(int i=0;i<3;++i) YawCalibTxStep(1);
    busy = 0;
    tick_ms += 50;
    QEKF_INS.Yaw = NAN;
    for(int i=0;i<3;++i) YawCalibTxStep(1);
    tick_ms += 50;
    YawCalibRxUpdate();
    assert(!yaw_calib_online && yaw_calib_age_ms == 150 && yaw_imu_raw_deg == 57.25f);
    QEKF_INS.Yaw = -180.f;
    for(int i=0;i<3;++i) YawCalibTxStep(1);
    YawCalibRxUpdate();
    assert(yaw_calib_online && yaw_imu_raw_deg == -180.f);

    printf("test_yaw_home OK\n");
    return 0;
}
'''
        (p / 'main.c').write_text(main_c, encoding='utf8')
        exe = p / 'test.exe'
        subprocess.run([
            'gcc', '-std=c11', '-Wall', '-Wextra',
            '-DGIMBAL_BENCH=1',
            '-I' + str(stubs), '-I' + str(G_DIR), '-I' + str(C_DIR),
            str(p / 'main.c'), '-lm', '-o', str(exe)
        ], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == '__main__':
    run()
