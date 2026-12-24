from pathlib import Path
import tempfile, subprocess
root=Path(__file__).resolve().parents[1]
def read(p): return (root/p).read_text(encoding='utf-8-sig')
def cut(s,a,b):
    i=s.index(a)
    return s[i:s.index(b,i)]
for f in ['modules/remote/remote_control.c','modules/remote/remote_control.h']:
    assert read('gimbal/'+f)==read('chassis/'+f),f
for f in ['modules/can_comm/can_comm.c','modules/algorithm/crc8.c']:
    assert read('gimbal/'+f)==read('chassis/'+f)
cmd=read('gimbal/application/cmd/robot_cmd.c')
remote=read('gimbal/modules/remote/remote_control.c')
ch=read('chassis/application/chassis/chassis.c')
for board in ['gimbal','chassis']:
    assert cut(read(board+'/application/robot_def.h'),'#pragma pack(1)','} Chassis_Ctrl_Cmd_s;')==cut(read('chassis/application/robot_def.h'),'#pragma pack(1)','} Chassis_Ctrl_Cmd_s;')
with tempfile.TemporaryDirectory() as tmp:
    t=Path(tmp)
    for h in ['ins_task','master_process','bsp_dwt','bsp_log','buzzer','usart','bsp_can','main']:
        (t/(h+'.h')).write_text('')
    src=r'''
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <assert.h>
#include <stdio.h>
#include <math.h>
typedef int attitude_t, Bullet_Speed_e, Enemy_Color_e, UART_HandleTypeDef;
#define __get_PRIMASK() 0
#define __disable_irq()
#define __set_PRIMASK(x) (void)(x)
#define LOGWARNING(...)
#define Error_Handler() abort()
static uint32_t test_hal_ms;
uint32_t HAL_GetTick(void){ return test_hal_ms; }
volatile uint32_t rc_frame_seq, rc_frame_ms;
int hcan1;
typedef struct CANInstance {void *id; uint8_t rx_buff[8],tx_buff[8],rx_len;} CANInstance;
typedef struct {int *can_handle; int tx_id,rx_id; void *id; void (*can_module_callback)(CANInstance*);} CAN_Init_Config_s;
static CANInstance bus;
static int corrupt;
static void (*rx)(CANInstance*);
CANInstance *CANRegister(CAN_Init_Config_s *c){
 if(c->tx_id==0x312){assert(c->rx_id==0x311);return &bus;}
 assert(c->rx_id==0x312); bus.id=c->id; rx=c->can_module_callback; return &bus;
}
void CANSetDLC(CANInstance *b,int len){b->rx_len=len;}
void CANTransmit(CANInstance *b,int timeout){
 memcpy(b->rx_buff,b->tx_buff,b->rx_len);
 if(corrupt && b->rx_len==2)b->rx_buff[0]^=1;
 rx(b);
}
#include "chassis_command.c"
#include "daemon.c"
#include "crc8.c"
#include "can_comm.c"
#include "remote_control.h"
static RC_ctrl_t rc_ctrl[2], *rc_data=rc_ctrl;
static uint8_t online=1;
uint8_t RemoteControlIsOnline(void){return online;}
static Chassis_Ctrl_Cmd_s chassis_cmd_send, got;
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;
static Shoot_Ctrl_Cmd_s shoot_cmd_send;
static uint8_t rc_stopped=1,mouse_key_stopped,swa_park_requested;
#undef WHEELLEG_REMOTE_HAS_VT02
#define WHEELLEG_REMOTE_HAS_VT02 0
'''
    common=src
    src+=cut(remote,'static int16_t SbusAxis','#else')
    src+=cut(read('gimbal/modules/algorithm/user_lib.h'),'static inline float LowPassStep','\n}')+'\n}\n'
    src+=cut(cmd,'#if WHEELLEG_REMOTE_MODE != WHEELLEG_REMOTE_DBUS','\n#endif\n\n#if WHEELLEG_REMOTE_HAS_VT02')+'\n'
    src+=cut(cmd,'static void ChassisControlSet(void)','void RobotCMDTask()')
    src+=r'''
#include "chassis_park.h"
volatile uint8_t chassis_park_state, chassis_park_result;
enum {r_front_8009_motor,r_behind_8009_motor,l_front_8009_motor,l_behind_8009_motor,l_wheel_motor,r_wheel_motor};
static unsigned stopped, cleared;
#define DMMotorStop(m) (stopped|=1u<<(m))
#define DJIMotorStop(m) DMMotorStop(m)
#define DMMotorSetRef(m,v) do{assert((v)==0);cleared|=1u<<(m);}while(0)
#define DJIMotorSetRef(m,v) DMMotorSetRef(m,v)
'''
    src+=cut(read('chassis/application/chassis/chassis_park.c'),'void ChassisPark_Stop','void ChassisPark_Resume')
    src+='static void test_stop(Chassis_Ctrl_Cmd_s chassis_cmd_recv){\n'
    src+=cut(ch,'    const chassis_park_cmd_e park_command','    else if (hard_stop && was_retracting)')
    src+='assert(chassis_park_state==CHASSIS_PARK_STOPPED && !hard_stop);\n'
    src+='if ('+cut(ch,'hard_stop || chassis_park_state == CHASSIS_PARK_STOPPED',',')+'){\n'
    src+=cut(ch,'            DMMotorStop(r_front_8009_motor);','            GRF_ResetAirDwell();')
    src+='}assert(stopped==63 && cleared==63);stopped=cleared=0;}\n'
    src+=r'''
static CANCommInstance sender; static int channels[16], count;
void send_frame(void){
 uint8_t buf[25]={15};
 for(int i=0;i<16;i++)for(int k=0;k<11;k++)
    buf[1+(i*11+k)/8]|=((channels[i]>>k)&1)<<((i*11+k)%8);
 sbus_to_rc(buf); ChassisControlSet();
 CANCommSend(&sender,(uint8_t*)&chassis_cmd_send);
}
void check(void){
 send_frame(); assert(ChassisCommandReceive(&got)==(count==0));
 assert(!memcmp(&got,&chassis_cmd_send,sizeof(got))); count++;
}
int main(void){
 ChassisCommandInit();
'''
    src+=cut(cmd,'    CANComm_Init_Config_s comm_conf','    cmd_can_comm =')
    src+=r'''
 sender=*CANCommInit(&comm_conf);
 assert(!ChassisCommandReceive(&got)&&got.park_command==CHASSIS_PARK_LINK_LOST);
 for(int i=0;i<16;i++)channels[i]=1024;
 channels[6]=1807;channels[9]=1807;check();
 assert(!got.yaw_enable && got.chassis_mode==CHASSIS_ZERO_FORCE && !gimbal_cmd_send.pitch);
 channels[6]=channels[7]=240; check();
 channels[6]=channels[9]=1807; check();
 assert(got.chassis_mode==CHASSIS_WHEELLEG_DRIVE);
 channels[2]=1807;channels[3]=240;check();assert(got.vx>0&&got.wz>0);
 channels[2]=240;channels[3]=1807;check();assert(got.vx<0&&got.wz<0);
 channels[2]=channels[3]=1024;check();assert(got.rc_forward==CHASSIS_RC_FORWARD_CENTERED);
 channels[0]=240;check();assert(!got.spin_command&&got.yaw_enable&&got.yaw_speed_ref>0);
 channels[0]=1807;check();assert(!got.spin_command&&got.yaw_speed_ref<0);
 uint8_t park;float active_rate; assert(ChassisYawCommand(&active_rate,&park)&&active_rate==got.yaw_speed_ref);
 // SW3 关闭仍允许云台保持，左右杆均不能改写目标。
 channels[9]=240; channels[1]=1807;check();
 assert(got.yaw_enable && !got.yaw_speed_ref && !gimbal_cmd_send.pitch);
 assert(gimbal_cmd_send.gimbal_mode==GIMBAL_FREE_MODE);
 assert(ChassisYawCommand(&active_rate,&park)&&!active_rate&&!park);
 channels[9]=1807;check();assert(gimbal_cmd_send.pitch<0 && got.yaw_speed_ref<0);
 channels[1]=240;check();assert(gimbal_cmd_send.pitch>0);
 channels[7]=1807;check();check();assert(got.step_window_request==1);
 channels[8]=240;check();float leg=got.leg_length_target;
 channels[8]=1807;check();assert(leg!=got.leg_length_target);
 for(int i=0;i<1000;i++){channels[i%4]=240+rand()%1568;check();}
 for(int i=0;i<9;i++)DaemonTask();
 corrupt=1; channels[1]=240;send_frame();
 Chassis_Ctrl_Cmd_s old=got;assert(!ChassisCommandReceive(&got)&&!memcmp(&old,&got,sizeof(got)));
 DaemonTask();assert(!ChassisCommandReceive(&got)&&got.park_command==CHASSIS_PARK_LINK_LOST);
 float yaw;assert(!got.yaw_enable && !ChassisYawCommand(&yaw,&park) && !park);test_stop(got); chassis_park_state=CHASSIS_PARK_RETRACTING; test_stop(got); assert(!got.vx&&!got.wz&&!got.spin_command);
 corrupt=0;send_frame();assert(ChassisCommandReceive(&got)&&!memcmp(&got,&chassis_cmd_send,sizeof(got)));
 online=0;check();assert(!got.yaw_enable && !gimbal_cmd_send.pitch);
 online=1;check();channels[6]=240;check();assert(!got.yaw_enable && got.park_command==CHASSIS_PARK_REQUEST && !ChassisYawCommand(&yaw,&park) && park);
 online=0;check();assert(got.park_command==CHASSIS_PARK_LINK_LOST);
 printf("%d commands OK, CRC, timeout and reconnect OK\n",count);
}
'''
    (t/'test.c').write_text(src,encoding='utf8')
    includes=['chassis/application','chassis/application/chassis','chassis/modules/can_comm','chassis/modules/algorithm','chassis/modules/daemon','gimbal/modules/remote']
    subprocess.run(['gcc','-std=c11','-fshort-enums','-DWHEELLEG_REMOTE_MODE=WHEELLEG_REMOTE_SBUS','-I.',*['-I'+str(root/i) for i in includes],'test.c','-o','test.exe'],cwd=t,check=True)
    subprocess.run([t/'test.exe'],cwd=t,check=True)

    # 同一个 38 字节 CAN 桩，切到 DT7 分支后从原始 18 字节帧直到机身速度。
    (t/'user_lib.h').write_text('#pragma once\n#define PI 3.14159265f\n#define PI2 (PI*2)\n' +
        cut(read('chassis/modules/algorithm/user_lib.h'),'static inline float WrapPi(', 'static inline float WrapAngleFrom'),encoding='utf8')
    dbus=common+cut(remote,'static int16_t DbusAxis','#endif')+cut(remote,'static void dbus_to_rc','#endif')
    dbus+='#include "gimbal_mouse.c"\n#include "chassis_follow.c"\n#include "robot_keyboard.c"\n'
    dbus+=cut(cmd,'#if WHEELLEG_REMOTE_MODE != WHEELLEG_REMOTE_DBUS','\n#endif\n\n#if WHEELLEG_REMOTE_HAS_VT02')+'\n'
    dbus+=cut(cmd,'static void ChassisControlSet(void)','void RobotCMDTask()')
    dbus+='static CANCommInstance sender; static RobotKeyboard keyboard=ROBOT_KEYBOARD_INIT;\n'
    dbus+='static void init_sender(void){\n'+cut(cmd,'    CANComm_Init_Config_s comm_conf','    cmd_can_comm =')+'sender=*CANCommInit(&comm_conf); }\n'
    dbus+=read('tests/dt7_cases.inc')
    (t/'dt7.c').write_text(dbus,encoding='utf8')
    subprocess.run(['gcc','-std=c11','-fshort-enums','-DWHEELLEG_REMOTE_MODE=WHEELLEG_REMOTE_DBUS',
                    '-I.',*['-I'+str(root/i) for i in includes+['gimbal/application/cmd']],
                    'dt7.c','-lm','-o','dt7.exe'],cwd=t,check=True)
    subprocess.run([t/'dt7.exe'],cwd=t,check=True)





