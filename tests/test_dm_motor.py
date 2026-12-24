from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
motor = root/'chassis/modules/motor'
for name in ('dmmotor.c', 'dmmotor.h'):
    assert (motor/'DMmotor'/name).read_text(encoding='utf8') == (root/'gimbal/modules/motor/DMmotor'/name).read_text(encoding='utf8')
# Run the actual frame encoder/decoder; replace RTOS and CAN hardware only.
stubs = r'''
#include <stdlib.h>
#include <stdio.h>
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
static int errors, threads;
#define Error_Handler() (++errors)
#define PI 3.14159265f
#define PI2 (2*PI)
#define DWT_Delay(x) ((void)0)
typedef struct {uint8_t tx_buff[8], rx_buff[8]; void *id;} CANInstance;
typedef struct {int *can_handle,tx_id,rx_id; void *id; void (*can_module_callback)(CANInstance *);} CAN_Init_Config_s;
static CANInstance *CANRegister(CAN_Init_Config_s *c){
 CANInstance *bus=calloc(1,sizeof(*bus));bus->id=c->id;return bus;
}
#define CANTransmit(...) ((void)0)
typedef struct {float MaxOut,IntegralLimit,Kp,Ki,Kd,DeadBand;int Improve;} PIDInstance,PID_Init_Config_s;
#define PIDInit(a,b) (*(a)=*(b))
#define PIDReset(a) ((void)0)
#define PIDCalculate(p,m,r) ((p)->Kp*((r)-(m)))
enum {PID_Integral_Limit=1, PID_Trapezoid_Intergral=2, PID_Derivative_On_Measurement=4};
typedef int DaemonInstance,osThreadId;
typedef struct {int dummy;} UART_HandleTypeDef;
typedef struct {void (*callback)(void*); void *owner_id; int reload_count;} Daemon_Init_Config_s;
#define DaemonRegister(x) NULL
#define DaemonReload(x) ((void)0)
typedef struct {char *name;} osThreadDef_t;
#define osThreadDef(...) osThreadDef_t thread={0}
#define osThread(x) (&thread)
#define osDelay(x) return
static int osThreadCreate(osThreadDef_t *d,void *m){
 assert(m && strlen(d->name)==3 && d->name[2]=='0'+threads); return ++threads;
}
#include "dmmotor.c"
'''
def run(code, paths=()):
    with tempfile.TemporaryDirectory() as tmp:
        t=Path(tmp)
        for name in 'main controller bsp_can daemon general_def user_lib cmsis_os bsp_log robot_def bsp_dwt chassis_command robot_cmd usart'.split():
            (t/(name+'.h')).touch()
        (t/'main.c').write_text(stubs+code,encoding='utf8')
        subprocess.run(['gcc','-std=c11','-I.',*['-I'+str(p) for p in (motor,motor/'DMmotor',*paths)],
                        'main.c','-o','main.exe'],cwd=t,check=True)
        subprocess.run([t/'main.exe'],cwd=t,check=True)

if __name__=='__main__':
    run(r'''
int main(void){
 Motor_Init_Config_s cfg={0};
 DMMotorRange_s custom={6,12,8}; // synthetic values, not motor settings
 for(int i=0;i<5;i++){
    DMMotorInstance *m=i<4?DMMotorInit(&cfg):DMMotorInitWithRange(&cfg,&custom);
    CANInstance *b=m->motor_can_instace;
    memset(b->rx_buff,255,8); DMMotorDecode(b);
    assert(m->measure.position==(i<4?12.5f:6));
    assert(m->measure.velocity==(i<4?45:12));
    assert(m->measure.torque==(i<4?54:8));
    memset(b->rx_buff,0,8);DMMotorDecode(b);
    assert(m->measure.total_round==1 && m->measure.total_position==(i<4?12.5f:6));
    for(int k=-54;k<=54;k++){
        DMMotorSetRef(m,k);DMMotorTask(m);
        int raw=((b->tx_buff[6]&15)<<8)|b->tx_buff[7];
        float lim=i<4?54:8;
        assert(raw==MotorFloatToUint(fmaxf(-lim,fminf(k,lim)),-lim,lim,12));
    }
    DMMotorStop(m);DMMotorTask(m);assert((b->tx_buff[6]&15)==7 && b->tx_buff[7]==255);
 }
 assert(!DMMotorInit(&cfg)&&errors==1);
 DMMotorControlInit();assert(threads==5);
 puts("DM: 5 instances, bounds, wrap, torque frames and stop OK");
}
''')
