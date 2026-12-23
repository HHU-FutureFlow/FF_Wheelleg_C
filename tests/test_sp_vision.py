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
volatile uint8_t yaw_angle_source=1,gimbal_imu_online=1,pitch_angle_source=1,pitch_imu_online=1;
volatile float yaw_imu_angle=3.13f,pitch_imu_zero_deg;
volatile int8_t pitch_imu_sign=-1;
static unsigned ms=10;
static Callback cb;
static CANInstance bus;
static uint8_t buf[64],*pending;
static USB_Init_Config_s usb;
uint8_t *USBInit(USB_Init_Config_s c){usb=c;return buf;}
uint8_t USBTransmit(uint8_t *p,uint16_t len){
 assert(len==43 && Verify_CRC16_Check_Sum(p,len));
 if(pending)return USBD_BUSY;
 pending=p;return USBD_OK;
}
CANInstance *CANRegister(CAN_Init_Config_s *c){
 if(c->can_module_callback){assert(c->rx_id==0x317);cb=c->can_module_callback;}
 else assert(c->tx_id==0x317);
 return &bus;
}
uint32_t HAL_GetTick(void){return ms;}
uint8_t GimbalImuCommandIsBusy(void){return 0;}
int HAL_CAN_GetTxMailboxesFreeLevel(int *p){return 1;}
uint8_t CANTransmit(CANInstance *c,float dt){
 memcpy(c->rx_buff,c->tx_buff,8);c->rx_len=8;cb(c);return 1;
}
static void feed(void *p,unsigned n){memcpy(buf,p,n);usb.rx_cbk(n);}
int main(void){
 assert(Get_CRC16_Check_Sum((uint8_t*)"123456789",9,0xffff)==0x6f91);
 SPProtocolInit();VisionTargetTxInit();VisionTargetRxInit();
 float target,q[4]={1,0,0,0};
 SPSnapshot s;
 SPTarget t={{'S','P'},2,-3.13f,0,0,-.12f,0,0,0};
 Append_CRC16_Check_Sum((uint8_t*)&t,29);
 feed(&t,29);assert(!SPProtocolGetSnapshot(&s));
 sp_aim_request=1;assert(!SPProtocolGetSnapshot(&s));
 for(int i=1;i<29;i++){
   feed("xSS",3);feed(&t,i);feed((uint8_t*)&t+i,29-i);
   assert(SPProtocolGetSnapshot(&s)&&s.count==i+1);
 }
 SPTarget pair[2]={t,t};feed(pair,58);
 assert(SPProtocolGetSnapshot(&s)&&s.count==31);
 pair[0].crc16^=1;feed(pair,58);
 assert(SPProtocolGetSnapshot(&s)&&s.count==32);
 VisionTargetUpdate(q,0,0,10,0);
 assert(VisionPitchTarget(&target)&&fabsf(target-.12f)<1e-5f);
 assert(VisionYawTarget(7.5f,&target)&&fabsf(target-7.5231853f)<1e-5f);
 ms+=79;cb(&bus);VisionTargetUpdate(q,10,0,0,0);
 assert(((SPFeedback*)pending)->yaw==0 && ((SPFeedback*)pending)->pitch<0);
 assert(VisionYawTarget(7.5f,&target));
 ++ms;assert(!VisionYawTarget(7.5f,&target)&&!VisionPitchTarget(&target));
 feed(&t,29);VisionTargetUpdate(q,0,0,0,0);assert(VisionYawTarget(0,&target));
 t.mode=0;Append_CRC16_Check_Sum((uint8_t*)&t,29);feed(&t,29);
 VisionTargetUpdate(q,0,0,0,0);assert(!VisionYawTarget(0,&target)&&!VisionPitchTarget(&target));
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
