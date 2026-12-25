"""实际 SP、CRC、双板报文和目标转换，硬件回调由主机替代。"""
from test_gimbal_imu import root, stub, tx, rx
import tempfile
import subprocess
from pathlib import Path

master = root/'gimbal/modules/master_machine'
crc = root/'gimbal/modules/referee'
lib = (root/'chassis/modules/algorithm/user_lib.h').read_text(encoding='utf8')
i = lib.index('static inline float WrapPi(')
wrap = lib[i:lib.index('}',i)+1]
main = r"""
#include <assert.h>
#include <math.h>
#include <string.h>
#include "sp_protocol.h"
#include "bsp_usb.h"
#include "crc_ref.h"
#include "vision_target_tx.h"
#include "vision_target_rx.h"
#include "gimbal_imu_rx.h"
#include "pitch_imu.h"
int hcan1;
volatile uint8_t gimbal_imu_online=1;
volatile float yaw_imu_angle=3.13f,pitch_imu_zero_deg;
volatile int8_t pitch_imu_sign=-1;
static unsigned ms=10;
static uint8_t permit=1,auto_aim=1;
uint8_t BenchOutputAllowed(void){return permit;}
uint8_t BenchVisionAllowed(void){return permit && auto_aim;}
static Callback cb, ff_cb;
static CANInstance bus, ff_bus;
static uint8_t buf[64],*pending;
static USB_Init_Config_s usb;
uint8_t *USBInit(USB_Init_Config_s c){usb=c;return buf;}
uint8_t USBTransmit(uint8_t *p,uint16_t len){
 assert(len==43 && Verify_CRC16_Check_Sum(p,len));
 if(pending)return USBD_BUSY;
 pending=p;return USBD_OK;
}
CANInstance *CANRegister(CAN_Init_Config_s *c){
 if(c->can_module_callback && c->rx_id==0x319){ff_cb=c->can_module_callback;return &ff_bus;}
 if(c->tx_id==0x319)return &ff_bus;
 if(c->can_module_callback){assert(c->rx_id==0x317);cb=c->can_module_callback;}
 else assert(c->tx_id==0x317);
 return &bus;
}
uint32_t HAL_GetTick(void){return ms;}
uint8_t GimbalImuCommandIsBusy(void){return 0;}
static int free_slots=3;
int HAL_CAN_GetTxMailboxesFreeLevel(int *p){return free_slots;}
uint8_t CANTransmit(CANInstance *c,float dt){
 if(c==&bus && free_slots==1)free_slots=0;
 memcpy(c->rx_buff,c->tx_buff,8);c->rx_len=8;(c==&bus?cb:ff_cb)(c);return 1;
}
static void feed(void *p,unsigned n){memcpy(buf,p,n);usb.rx_cbk(n);}
int main(void){
 assert(Get_CRC16_Check_Sum((uint8_t*)"123456789",9,0xffff)==0x6f91);
 SPProtocolInit();VisionTargetTxInit();VisionTargetRxInit();
 VisionYawCommand cmd;
 float target,q[4]={1,0,0,0};
 SPSnapshot s;
 SPTarget t={{'S','P'},2,-3.13f,-.4326f,50,.12f,-.7f,3.f,0};
 Append_CRC16_Check_Sum((uint8_t*)&t,29);
 feed(&t,29);assert(SPProtocolGetSnapshot(&s));
 assert(!VisionBenchEnabled());
 for(int i=1;i<29;i++){
   feed("xSS",3);feed(&t,i);feed((uint8_t*)&t+i,29-i);
   assert(SPProtocolGetSnapshot(&s)&&s.count==i+1);
 }
 SPTarget pair[2]={t,t};feed(pair,58);
 assert(SPProtocolGetSnapshot(&s)&&s.count==31);
 pair[0].crc16^=1;feed(pair,58);
 assert(SPProtocolGetSnapshot(&s)&&s.count==32);
 // 俯仰 pitch_deg=10（抬头为正 10°）、侧倾 roll_code_deg=2、gyro_y=-0.3
 pending=NULL;VisionTargetUpdate(2.f,0,0,10,-.3f);
 float pv,pa;
 assert(VisionPitchMotion(&target,&pv,&pa)&&pv==-.7f&&pa==3.f);
 assert(VisionPitchTarget(&target)&&fabsf(target-.12f)<1e-5f);
 assert(VisionYawTarget(7.5f,&cmd)&&fabsf(cmd.angle-7.5231853f)<1e-5f);
 assert(cmd.ff_valid && fabsf(cmd.vel+.433f)<1e-5f && cmd.acc==50);
 // 前馈先到、角度先到、非法浮点、丢包均不得混用序号。
 ff_bus.rx_buff[0]++;ff_cb(&ff_bus);
 assert(VisionYawTarget(0,&cmd)&&!cmd.ff_valid);
 bus.rx_buff[4]++;cb(&bus);assert(VisionYawTarget(0,&cmd)&&cmd.ff_valid);
 bus.rx_buff[4]--;cb(&bus);assert(VisionYawTarget(0,&cmd)&&!cmd.ff_valid);
 float invalid=NAN;ff_bus.rx_buff[0]--;memcpy(ff_bus.rx_buff+4,&invalid,4);ff_cb(&ff_bus);
 assert(VisionYawTarget(0,&cmd)&&!cmd.ff_valid);
 CANTransmit(&ff_bus,0);assert(VisionYawTarget(0,&cmd)&&cmd.ff_valid);
 assert(VisionBenchEnabled());
 // 校验四元数、标量 pitch/pitch_vel 均为抬头为正且自洽
 {
   float *q=((SPFeedback*)pending)->q;
   float pdeg=atan2f(2*(q[0]*q[1]+q[2]*q[3]),2*(q[0]*q[0]+q[3]*q[3])-1)*57.29577951f;
   float rdeg=asinf(2*(q[0]*q[2]-q[1]*q[3]))*57.29577951f;
   assert(fabsf(((SPFeedback*)pending)->pitch-10.f/57.29577951f)<1e-5f);
   assert(fabsf(pdeg-((SPFeedback*)pending)->pitch*57.29577951f)<1e-3f);
   assert(fabsf(rdeg-2.f)<1e-3f);
   assert(fabsf(((SPFeedback*)pending)->pitch_vel-0.3f)<1e-6f);
 }
 // 手动模式保留出力许可，撤销视觉。上拨则同时撤销出力。
 auto_aim=0;pending=NULL;VisionTargetUpdate(0,0,0,0,0);
 assert(VisionBenchEnabled() && !((SPFeedback*)pending)->mode);
 assert(!VisionPitchTarget(&target) && !VisionYawTarget(0,&cmd));
 permit=0;VisionTargetUpdate(0,0,0,0,0);assert(!VisionBenchEnabled());
 permit=auto_aim=1;pending=NULL;feed(&t,29);VisionTargetUpdate(0,0,0,0,0);
 assert(VisionBenchEnabled()&&((SPFeedback*)pending)->mode==1);
 // 视觉断流后云台板持续心跳，拨杆许可保持，视觉目标超时失效
 pending=NULL;ms+=79;VisionTargetUpdate(0,10,0,0,0);
 assert(((SPFeedback*)pending)->yaw>0 && fabsf(((SPFeedback*)pending)->pitch)<1e-6f);
 assert(VisionYawTarget(7.5f,&cmd)&&cmd.ff_valid);
 ms++;assert(!VisionYawTarget(7.5f,&cmd)&&!cmd.ff_valid && VisionBenchEnabled());
 ms+=81;VisionTargetUpdate(0,10,0,0,0);
 assert(!VisionYawTarget(7.5f,&cmd)&&!VisionPitchTarget(&target));
 assert(VisionBenchEnabled());
 // 0x317 停止发送超 80ms 后跨板使能自动撤销
 ms+=81;assert(!VisionBenchEnabled());
 feed(&t,29);VisionTargetUpdate(0,0,0,0,0);assert(VisionYawTarget(0,&cmd)&&cmd.ff_valid);
 // 最后一个邮箱留给角度/撤力，前馈未发送时禁止沿用上一帧。
 free_slots=1;feed(&t,29);
 VisionTargetUpdate(0,0,0,0,0);assert(VisionBenchEnabled());
 assert(!free_slots && VisionYawTarget(0,&cmd) && !cmd.ff_valid);
 free_slots=3;
 feed(&t,29);VisionTargetUpdate(0,0,0,0,0);
 assert(VisionYawTarget(0,&cmd)&&cmd.ff_valid);
 t.mode=0;Append_CRC16_Check_Sum((uint8_t*)&t,29);feed(&t,29);
 VisionTargetUpdate(0,0,0,0,0);assert(!VisionYawTarget(0,&cmd)&&!VisionPitchTarget(&target));
 t.mode=1;Append_CRC16_Check_Sum((uint8_t*)&t,29);feed(&t,29);
 VisionTargetUpdate(0,0,0,0,0);assert(VisionYawTarget(0,&cmd)&&VisionPitchTarget(&target));
 t.mode=1;t.yaw=NAN;Append_CRC16_Check_Sum((uint8_t*)&t,29);feed(&t,29);
 assert(!SPProtocolGetSnapshot(&s));
}
"""
with tempfile.TemporaryDirectory() as tmp:
    p=Path(tmp)
    (p/'bsp_can.h').write_text(stub)
    (p/'bsp_usb.h').write_text("""#pragma once
#include "bsp_can.h"
typedef struct {void (*rx_cbk)(uint16_t);} USB_Init_Config_s;
uint8_t *USBInit(USB_Init_Config_s);
uint8_t USBTransmit(uint8_t *,uint16_t);
#define USBD_OK 0
#define USBD_BUSY 1
""")
    (p/'user_lib.h').write_text('#include <math.h>\n#define PI2 6.283185307f\n'+wrap)
    for name in ['task.h','FreeRTOS.h']:
        (p/name).write_text('')
    (p/'main.c').write_text(main)
    paths=[p,master,crc,tx,rx,tx.parent/'gimbal',rx.parent/'gimbal']
    subprocess.run(['gcc','-DGIMBAL_BENCH=1',*['-I'+str(d) for d in paths],
        p/'main.c',master/'sp_protocol.c',crc/'crc_ref.c',tx/'vision_target_tx.c',
        rx/'vision_target_rx.c','-lm','-o',p/'test.exe'],check=True)
    subprocess.run([p/'test.exe'],check=True)
print('SP USB / CAN / angle / timeout OK')
