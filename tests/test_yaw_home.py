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
            'typedef struct { float YawTotalAngle; } StubQekf_t;\nextern StubQekf_t QEKF_INS;\n',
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
    state_ms = 0; last_step_ms = 0; last_tx_ms = 0; still_ms = 0; tx_seq = 0;
    align_target_deg = 0; align_send_ms = 0; ramp_dest = 0; target_angle = 0; abs_rel0 = 0;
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
    // 1. 上电初始偏 +0.6 rad（约 34°）→ 自动装载并回正到编码器零位
    fresh_boot(0.6f);
    int saw_align = 0, saw_turn = 0, turn_steps = 0;
    float prev_fb = 0.f;
    for (int i = 0; i < 6000 && yaw_home_state != 3; ++i){
        sim_step(0, 0);
        if (yaw_home_state == 1) saw_align = 1;
        if (yaw_home_state == 2){
            if (turn_steps > 3) assert(fabsf(sim_fb - prev_fb) < 0.2f); // 回正闭环反馈无大跳变
            saw_turn = 1; turn_steps++;
        }
        prev_fb = sim_fb;
        if (yaw_home_state == 4) break;
    }
    assert(saw_align && saw_turn && yaw_home_state == 3 && yaw_home_fault == 0);
    assert(fabsf(sim_theta) < 0.012f);
    float offset_after_home = ins_yaw_offset_deg;
    assert(fabsf(offset_after_home) > 0.2f); // 产生了非零 IMU 输出偏置

    // 2. 运行中 EP 触发：bench_enable=0 拒绝；bench_enable=1 回正且不改变已锁定偏置
    sim_theta -= 0.45f;
    imu_raw_total_deg -= 0.45f * 57.29577951f;
    yaw_home_trigger = 1;
    sim_step(0, 0);
    assert(yaw_home_state == 3 && yaw_home_trigger == 0);

    yaw_home_trigger = 1;
    uint32_t t0 = tick_ms;
    while (tick_ms - t0 < 8000){
        sim_step(1, 0);
        if (yaw_home_state == 3) break;
        assert(yaw_home_state != 4);
    }
    assert(yaw_home_state == 3 && fabsf(sim_theta) < 0.012f);
    assert(fabsf(ins_yaw_offset_deg - offset_after_home) < 0.05f);

    // 3. 反向异常保护：偏离初始误差方向增大超 0.25 rad → 故障并保持撤力
    fresh_boot(0.5f);
    sim_step(1, 1); // key_edge=1 触发进入 TURN（bench_on=1）
    assert(yaw_home_state == 2);
    sim_theta += 0.35f;
    float out_t = 0.f;
    YawHomeCtrl_e mf = YawHomeStep(1, sim_fb, sim_theta, 0.f, 1, 0, &out_t);
    assert(mf == YAW_HOME_CTRL_HOLD_OFF && yaw_home_state == 4 && yaw_home_fault == 1);
    assert(YawHomeStep(1, sim_fb, sim_theta, 0.f, 1, 0, &out_t) == YAW_HOME_CTRL_HOLD_OFF);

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
