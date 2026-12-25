"""编译实际 0x315 收发模块，主机模拟 CAN 邮箱、时钟和回调。"""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
tx = root / "gimbal/application/debug_mode"
rx = root / "chassis/application/debug_mode"
# gimbal_imu_tx/rx 已按 debug_mode 边界规范迁至正式目录，本脚本编译源从正式目录取
tx_mod = root / "gimbal/application/gimbal"
rx_mod = root / "chassis/application/gimbal"

stub = r"""
#pragma once
#include <stdint.h>
typedef struct can CANInstance;
typedef void (*Callback)(CANInstance *);
typedef struct { int *can_handle; unsigned tx_id,rx_id; Callback can_module_callback; } CAN_Init_Config_s;
struct can { uint8_t tx_buff[8],rx_buff[8],rx_len; };
extern int hcan1;
CANInstance *CANRegister(CAN_Init_Config_s *);
int HAL_CAN_GetTxMailboxesFreeLevel(int *);
uint32_t HAL_GetTick(void);
uint8_t CANTransmit(CANInstance *, float);
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
#define __get_PRIMASK() 0u
#define __disable_irq() ((void)0)
#define __set_PRIMASK(x) ((void)(x))
"""

main = r"""
#include <assert.h>
#include <math.h>
#include <string.h>
#include "bsp_can.h"
#include "gimbal_imu_tx.h"
#include "gimbal_imu_rx.h"
#include "yaw_alignment.h"
int hcan1;
volatile float yaw_relative_angle;
volatile uint8_t yaw_position_valid;
static CANInstance source, sink;
static uint32_t tick;
static int free_slot = 1;
static Callback receive;
CANInstance *CANRegister(CAN_Init_Config_s *c){
    assert(c->can_handle==&hcan1);
    if(c->tx_id==0x315){assert(c->rx_id==0x316);return &source;}
    assert(c->rx_id==0x315);
    receive=c->can_module_callback;
    return &sink;
}
uint32_t HAL_GetTick(void){return tick;}
int HAL_CAN_GetTxMailboxesFreeLevel(int *h){return free_slot;}
uint8_t CANTransmit(CANInstance *c,float timeout){
    assert(c==&source && timeout==0 && free_slot);
    memcpy(sink.rx_buff,c->tx_buff,8);sink.rx_len=8;receive(&sink);return 1;
}
static void near_value(float x,float expected){assert(fabsf(x-expected)<0.0001f);}
int main(void){
    GimbalImuTxInit();GimbalImuRxInit();GimbalImuRxUpdate();
    assert(!gimbal_imu_online && gimbal_imu_age_ms==UINT32_MAX);
    tick=UINT32_MAX-2;
    GimbalImuTxSend(179.5f,-1.25f,-12.34f);
    const uint8_t expected[]={0x1e,0x46,0x1e,0xfb,0x2e,0xfb,0,0};
    assert(!memcmp(source.tx_buff,expected,8));
    GimbalImuRxUpdate();
    assert(gimbal_imu_online && gimbal_imu_rx_count==1);
    near_value(yaw_imu_angle_deg,179.5f);near_value(pitch_imu_angle_deg,-12.34f);
    near_value(yaw_imu_speed,-1.25f);near_value(yaw_imu_speed_deg,-71.61972f);
    tick+=2;GimbalImuTxSend(-179.25f,1,0);GimbalImuRxUpdate();
    near_value(yaw_imu_angle_deg,180.75f);
    const float filtered = 1.f - 2.25f * expf(-6.283185307f * 145.f * .002f);
    near_value(yaw_imu_speed,1.f);near_value(yaw_imu_speed_filtered,filtered);
    GimbalImuRxUpdate();near_value(yaw_imu_speed_filtered,filtered);
    yaw_imu_lpf_hz=0;
    tick+=2;GimbalImuTxSend(179,0,0);GimbalImuRxUpdate();
    near_value(yaw_imu_angle_deg,179);
    near_value(yaw_imu_speed_filtered,0);yaw_imu_lpf_hz=145;
    receive(&sink);sink.rx_len=7;receive(&sink);
    sink.rx_len=8;sink.rx_buff[6]=1;receive(&sink);
    sink.rx_buff[6]=3;sink.rx_buff[1]=0x7f;receive(&sink);
    GimbalImuRxUpdate();assert(gimbal_imu_rx_count==3);
    free_slot=0;GimbalImuTxSend(0,0,0);free_slot=1;
    GimbalImuTxSend(NAN,0,0);GimbalImuTxSend(0,33,0);
    assert(gimbal_imu_tx_drops==3);
    tick+=8;GimbalImuTxSend(178,0,0);GimbalImuTxSend(177,0,0);
    GimbalImuRxUpdate();assert(gimbal_imu_lost_count==3 && gimbal_imu_rx_count==5);
    tick+=19;GimbalImuRxUpdate();assert(gimbal_imu_online && gimbal_imu_age_ms==19);
    tick++;GimbalImuRxUpdate();assert(!gimbal_imu_online);
    sink.rx_buff[6]=sink.rx_buff[7]=255;receive(&sink);
    tick+=2;sink.rx_buff[6]=sink.rx_buff[7]=0;receive(&sink);
    GimbalImuRxUpdate();assert(gimbal_imu_online && gimbal_imu_seq==0 && gimbal_imu_lost_count==3);
    tick+=20;GimbalImuTxSend(-90,1,30);GimbalImuRxUpdate();
    assert(gimbal_imu_restarted); // 即使错过超时那拍，也通知控制器重建目标
    GimbalImuRxUpdate();assert(!gimbal_imu_restarted);
    GimbalImuCommandBusy(1);
    GimbalImuTxSend(20,0,0);GimbalImuRxUpdate();
    assert(gimbal_imu_tx_drops==4 && !gimbal_imu_restarted);
    GimbalImuCommandBusy(0);
    near_value(yaw_imu_speed_filtered,1);
    near_value(yaw_imu_angle,-1.5707963f);near_value(yaw_imu_angle_deg,-90);
    assert(gimbal_imu_online);
    yaw_position_valid=1;
    yaw_relative_angle=-179.0f*0.01745329252f;
    GimbalImuTxSend(179,0,0);GimbalImuRxUpdate();near_value(yaw_imu_diff_deg,2);
    yaw_relative_angle=179.0f*0.01745329252f;
    GimbalImuTxSend(-179,0,0);GimbalImuRxUpdate();near_value(yaw_imu_diff_deg,-2);
    yaw_relative_angle=-0.37158f*0.01745329252f;
    GimbalImuTxSend(-1.02f,0,0);GimbalImuRxUpdate();near_value(yaw_imu_diff_deg,.64842f);
    yaw_position_valid=0;
    GimbalImuTxSend(0,0,0);GimbalImuRxUpdate();near_value(yaw_imu_diff_deg,.64842f);
    // 重新同步，两侧初始零点不同。重复读同一帧不能让对齐提前完成。
    tick+=25;GimbalImuTxSend(179,0,0);GimbalImuRxUpdate();
    yaw_align_enable=1; // 新固件默认 0（不进零点重学），本用例测试绘图对齐功能显式开启
    for(int i=0;i<200;i++)YawAlignmentUpdate(0,539,539,0,1);
    assert(!yaw_align_valid);
    for(int i=0;i<149;i++){
        tick+=2;GimbalImuTxSend(179,0,0);GimbalImuRxUpdate();
        YawAlignmentUpdate(0,539,539,0,1);
    }
    assert(yaw_align_valid);near_value(yaw_plot_imu_deg,0);
    near_value(yaw_plot_encoder_deg,0);near_value(yaw_plot_target_deg,0);
    tick+=2;GimbalImuTxSend(-178,0,0);GimbalImuRxUpdate();
    near_value(YawAlignedImuAngle(),542*0.01745329252f);
    yaw_align_reset=1;
    for(int i=0;i<300;i++)YawAlignmentUpdate(1,544,541,0,1);
    assert(yaw_align_reset && yaw_align_valid);
    near_value(yaw_plot_target_deg,5);near_value(yaw_plot_encoder_deg,2);
    near_value(yaw_plot_imu_deg,3);near_value(yaw_plot_sensor_err_deg,-1);
    near_value(yaw_plot_encoder_err_deg,3);near_value(yaw_plot_imu_err_deg,2);
    YawAlignmentUpdate(0,541,541,.5f,1);assert(!yaw_align_valid);
    for(int i=0;i<150;i++){
        tick+=2;GimbalImuTxSend(-178,0,0);GimbalImuRxUpdate();
        YawAlignmentUpdate(0,541,541,0,1);
    }
    assert(yaw_align_valid && !yaw_align_reset);
    tick+=20;GimbalImuRxUpdate();YawAlignmentUpdate(1,541,541,0,1);
    near_value(YawAlignedImuAngle(),541*0.01745329252f);
    assert(!yaw_align_valid);
    GimbalImuTxSend(1,0,0);GimbalImuRxUpdate();
    YawAlignmentUpdate(1,541,541,0,1);assert(!yaw_align_valid);
    yaw_align_enable=0;YawAlignmentUpdate(0,542,541,0,1);
    near_value(yaw_plot_target_deg,542);near_value(yaw_plot_imu_deg,1);
    yaw_align_enable=1;YawAlignmentUpdate(0,541,541,0,0);assert(!yaw_align_valid);
}
"""

if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        d = Path(tmp)
        for header in ("task.h", "FreeRTOS.h"):
            (d / header).touch()
        lib = (root / "chassis/modules/algorithm/user_lib.h").read_text(encoding="utf8")
        start = lib.index("static inline float LowPassStep(")
        (d / "user_lib.h").write_text("#include <math.h>\n#define PI2 6.283185307f\n" +
                                      lib[start:lib.index("}", lib.index("static inline float WrapPi("))+1], encoding="utf8")
        (d / "bsp_can.h").write_text(stub, encoding="utf8")
        (d / "main.c").write_text(main, encoding="utf8")
        subprocess.run(["gcc", "-std=c11", "-DGIMBAL_BENCH=1", "-Wall", "-Werror", "-I.", "-I"+str(tx), "-I"+str(rx), "-I"+str(tx_mod), "-I"+str(rx_mod),
                        "main.c", tx_mod / "gimbal_imu_tx.c", rx_mod / "gimbal_imu_rx.c", rx / "yaw_alignment.c", "-lm",
                        "-o", "main.exe"], cwd=d, check=True)
        subprocess.run([d / "main.exe"], cwd=d, check=True)
        print("0x315 codec, wrap, drops, timeout, recovery and Yaw alignment OK")
