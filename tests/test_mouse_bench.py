"""鼠标余量池台架模块主机测试：直接编译真实 mouse_bench.c 与 mouse_yaw_rx.c。"""
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
G_DIR = ROOT / 'gimbal/application/debug_mode'
C_DIR = ROOT / 'chassis/application/debug_mode'


def run():
    with tempfile.TemporaryDirectory(prefix='mouse-bench-') as tmp:
        p = Path(tmp)
        stubs = p / 'stubs'
        stubs.mkdir()
        (stubs / 'robot_def.h').write_text('#pragma once\n', encoding='utf8')
        (stubs / 'FreeRTOS.h').write_text('#pragma once\n', encoding='utf8')
        (stubs / 'task.h').write_text(
            '#pragma once\n#define taskENTER_CRITICAL() ((void)0)\n#define taskEXIT_CRITICAL() ((void)0)\n',
            encoding='utf8')
        (stubs / 'gimbal_imu_tx.h').write_text(
            '#pragma once\n#include <stdint.h>\nuint8_t GimbalImuCommandIsBusy(void);\n', encoding='utf8')
        (stubs / 'remote_control.h').write_text(
            '#pragma once\n#include <stdint.h>\n'
            '#define RC_SW_UP ((uint16_t)1)\n#define RC_SW_MID ((uint16_t)3)\n#define RC_SW_DOWN ((uint16_t)2)\n'
            '#define switch_is_down(s) ((s) == RC_SW_DOWN)\n'
            '#define switch_is_mid(s) ((s) == RC_SW_MID)\n'
            '#define switch_is_up(s) ((s) == RC_SW_UP)\n'
            'typedef struct { struct { uint8_t switch_left, switch_right; } rc; '
            'struct { int16_t x, y; uint8_t press_l, press_r; } mouse; } RC_ctrl_t;\n',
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
uint8_t GimbalImuCommandIsBusy(void){ return 0; }
volatile uint32_t rc_frame_seq = 100;

static CANInstance pool[4];
static int pool_n;
CANInstance *CANRegister(CAN_Init_Config_s *cfg){
    CANInstance *c = &pool[pool_n++];
    memset(c, 0, sizeof(*c));
    c->tx_id = cfg->tx_id; c->rx_id = cfg->rx_id; c->cb = cfg->can_module_callback;
    return c;
}
static uint8_t sent[256][8];
static int sent_n;
uint8_t CANTransmit(CANInstance *c, float t){
    (void)t;
    assert(sent_n < 256);
    memcpy(sent[sent_n++], c->tx_buff, 8);
    return 1;
}

static CANInstance *find_rx(uint32_t rx_id){
    for (int i = 0; i < pool_n; ++i) if (pool[i].rx_id == rx_id) return &pool[i];
    return 0;
}
static void deliver_last(void){
    CANInstance *dst = find_rx(0x31Bu);
    assert(dst && dst->cb && sent_n > 0);
    memcpy(dst->rx_buff, sent[sent_n - 1], 8);
    dst->rx_len = 8;
    dst->cb(dst);
}

#include "mouse_bench.c"
#include "mouse_yaw_rx.c"

int main(void){
    MouseBenchInit();
    MouseYawRxInit();
    RC_ctrl_t rc; memset(&rc, 0, sizeof(rc));

    // 1. 默认 mouse_bench_enable=1，但左拨杆未走“先上后下”使能流程时不接管；验证左右拨杆门控与离线保护。
    assert(mouse_bench_enable == 1);
    uint8_t act = 1;
    // 未连接时直接允许视觉。接入后须先见到上挡。
    MouseBenchUpdate(&rc, 0, 0.f, 0.f);
    assert(BenchOutputAllowed() && BenchVisionAllowed());
    // 上电未先见上挡时直接下拨不应使能
    rc.rc.switch_left = RC_SW_DOWN; rc.rc.switch_right = RC_SW_DOWN;
    MouseBenchUpdate(&rc, 1, 0.f, 0.f);
    assert(mouse_sw_ready == 0 && MouseBenchPitchActive() == 0);
    assert(!BenchOutputAllowed() && !BenchVisionAllowed());
    rc.rc.switch_left = RC_SW_UP;
    MouseBenchUpdate(&rc, 1, 0.f, 0.f);
    assert(mouse_sw_ready == 0 && MouseBenchPitchActive() == 0);
    assert(MouseBenchPitchStep(0.002f, 1, &act) == 0.f && act == 0);
    assert(MouseYawRxStep(0.002f, 1, &act) == 0.f && act == 0);
    assert(!BenchOutputAllowed() && !BenchVisionAllowed());
    // 正常流程：左拨杆上挡解锁 → 下挡使能 + 右拨杆下挡进入鼠标模式
    rc.rc.switch_left = RC_SW_DOWN;
    MouseBenchUpdate(&rc, 1, 0.f, 0.f);
    assert(mouse_sw_ready == 1 && MouseBenchPitchActive() == 1);
    // 左拨杆中挡保持使能，再上拨停止
    rc.rc.switch_left = RC_SW_MID; MouseBenchUpdate(&rc, 1, 0.f, 0.f);
    assert(mouse_sw_ready == 1);
    rc.rc.switch_left = RC_SW_UP; MouseBenchUpdate(&rc, 1, 0.f, 0.f);
    assert(mouse_sw_ready == 0 && MouseBenchPitchActive() == 0);
    // 左拨杆下挡重新使能；右拨杆离开下挡退出鼠标模式
    rc.rc.switch_left = RC_SW_DOWN; MouseBenchUpdate(&rc, 1, 0.f, 0.f);
    assert(mouse_sw_ready == 1);
    rc.rc.switch_right = RC_SW_UP; MouseBenchUpdate(&rc, 1, 0.f, 0.f);
    assert(BenchOutputAllowed() && BenchVisionAllowed());
    rc.rc.switch_right = RC_SW_MID; MouseBenchUpdate(&rc, 1, -.5f, .25f);
    assert(mouse_sw_ready == 0 && MouseBenchPitchActive() && !BenchVisionAllowed());
    deliver_last();
    assert(MouseBenchPitchStep(.002f,1,&act)==.0005f && act);
    assert(MouseYawRxStep(.002f,1,&act)==-.001f && act);
    rc.rc.switch_left = RC_SW_UP; MouseBenchUpdate(&rc, 1, 0.f, 0.f);
    deliver_last();
    assert(!BenchOutputAllowed() && !MouseYawLinkActive());
    rc.rc.switch_left = RC_SW_DOWN;
    rc.rc.switch_right = RC_SW_DOWN; MouseBenchUpdate(&rc, 1, 0.f, 0.f);
    assert(mouse_sw_ready == 1);
    // 离线即使拨杆在下也不接管
    MouseBenchUpdate(&rc, 0, 0.f, 0.f);
    assert(BenchOutputAllowed() && BenchVisionAllowed());
    assert(mouse_sw_ready == 0);
    MouseBenchUpdate(&rc, 1, 0.f, 0.f);
    assert(mouse_sw_ready == 1);

    // 2. Pitch 连续流角度守恒 + 无零空档：20 帧、每帧 y=25（dir=-1 → -0.05 rad/帧），共 -1.0 rad。
    mouse_bench_enable = 1;
    mouse_pitch_rad_per_count = 0.002f;
    mouse_pitch_dir = -1;
    mouse_pitch_tau_s = 0.012f;
    mouse_pitch_max_rate = 10.0f;
    mouse_pitch_rem_max = 10.0f;
    float total = 0.f;
    for (int f = 0; f < 20; ++f){
        rc.mouse.y = 25;
        rc_frame_seq++;
        MouseBenchUpdate(&rc, 1, 0.f, 0.f);
        for (int k = 0; k < 7; ++k){ // 7*2ms = 14 ms 一帧
            float st = MouseBenchPitchStep(0.002f, 1, &act);
            assert(act == 1);
            if (f >= 3 && f < 19) assert(fabsf(st) > 1e-7f); // 连续段无“归零等待下一帧”的空档
            total += st;
        }
    }
    for (int k = 0; k < 300; ++k) total += MouseBenchPitchStep(0.002f, 1, &act);
    assert(fabsf(total - (-1.0f)) < 1e-3f);
    assert(fabsf(mouse_pitch_rem_angle) < 1e-4f);

    // 3. 限速与余账上限：大位移被钳到 rem_max，单拍步长不超过 max_rate*dt。
    mouse_pitch_max_rate = 2.0f; mouse_pitch_tau_s = 0.01f; mouse_pitch_rem_max = 0.2f;
    rc.mouse.y = 3000; rc_frame_seq++;
    MouseBenchUpdate(&rc, 1, 0.f, 0.f);
    assert(fabsf(mouse_pitch_rem_angle - (-0.2f)) < 1e-5f);
    for (int k = 0; k < 200; ++k){
        float st = MouseBenchPitchStep(0.002f, 1, &act);
        assert(fabsf(st) <= 2.0f * 0.002f + 1e-6f);
    }

    // 4. Yaw 经 CAN 0x31B 累计量传输：seq 不变重复调用不涨账；重复收同一 CAN 帧不重复积分；丢包由累计差补齐。
    mouse_bench_enable = 0; MouseBenchUpdate(&rc, 1, 0.f, 0.f); deliver_last();
    mouse_bench_enable = 1;
    mouse_yaw_dir = 1; mouse_yaw_rad_per_count = 0.002f;
    mouse_yaw_max_rate = 6.0f; mouse_yaw_tau_s = 0.01f; mouse_yaw_rem_max = 10.0f;
    MouseBenchUpdate(&rc, 1, 0.f, 0.f); deliver_last();
    { uint8_t a; MouseYawRxStep(0.002f, 1, &a); }

    rc.mouse.x = 100; rc_frame_seq++;
    MouseBenchUpdate(&rc, 1, 0.f, 0.f); deliver_last();
    // seq 未变但 rc.mouse.x 仍残留非零，再次调用不得重复入账
    for (int i = 0; i < 10; ++i) MouseBenchUpdate(&rc, 1, 0.f, 0.f);
    // 模拟同一 CAN 帧被重复接收两次
    deliver_last();
    float ytot = 0.f; uint8_t a;
    for (int i = 0; i < 100; ++i) ytot += MouseYawRxStep(0.002f, 1, &a);
    assert(a == 1 && fabsf(ytot - 0.2f) < 1e-3f);

    // 第一包丢失，下一包累计值补齐 0.1 rad 增量
    rc.mouse.x = 50; rc_frame_seq++;
    MouseBenchUpdate(&rc, 1, 0.f, 0.f); // 丢弃不发到接收端
    tick_ms += 5;
    MouseBenchUpdate(&rc, 1, 0.f, 0.f); deliver_last(); // 下一包带走累计值
    tick_ms += 5;
    for (int i = 0; i < 100; ++i) ytot += MouseYawRxStep(0.002f, 1, &a);
    assert(fabsf(ytot - 0.3f) < 1e-3f);

    // 5. 断流 30 ms 超时释放 active 并清余账；恢复首拍对齐基准不倾泻断流期间的积压。
    for (int i = 0; i < 20; ++i) (void)MouseYawRxStep(0.002f, 1, &a);
    tick_ms += 40;
    float s_after_to = MouseYawRxStep(0.002f, 1, &a);
    assert(a == 0 && s_after_to == 0.f && mouse_yaw_rem_angle == 0.f);
    rc.mouse.x = 500; rc_frame_seq++; MouseBenchUpdate(&rc, 1, 0.f, 0.f);
    deliver_last();
    float first_back = MouseYawRxStep(0.002f, 1, &a);
    assert(a == 1 && first_back == 0.f);

    // 6. run=0 或 EP 软总开关 mouse_bench_enable=0 立即不接管且清零余账。
    rc.mouse.y = 100; rc_frame_seq++; MouseBenchUpdate(&rc, 1, 0.f, 0.f);
    assert(MouseBenchPitchStep(0.002f, 0, &act) == 0.f && act == 0 && mouse_pitch_rem_angle == 0.f);
    rc.mouse.y = 100; rc_frame_seq++; MouseBenchUpdate(&rc, 1, 0.f, 0.f);
    mouse_bench_enable = 0;
    assert(MouseBenchPitchStep(0.002f, 1, &act) == 0.f && act == 0 && mouse_pitch_rem_angle == 0.f);
    MouseBenchUpdate(&rc, 1, 0.f, 0.f);
    deliver_last(); // 关闭位经 0x31B byte6=0 立即传到 Yaw 端，不依赖 30 ms 超时
    assert(MouseYawLinkActive() == 0);
    assert(MouseYawRxStep(0.002f, 1, &act) == 0.f && act == 0);
    mouse_bench_enable = 1;

    printf("test_mouse_bench OK\n");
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
