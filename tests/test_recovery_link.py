"""用真实云台发包分支、底盘接收分支与状态机验证纯遥控启动。"""
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess

root = Path(__file__).resolve().parents[1]
src = root / "chassis/application/debug_mode"
sender = (root / "gimbal/application/cmd/robot_cmd.c").read_text(encoding="utf-8")
sender = sender.split("void RobotCMDTask()",1)[1].split("#if RECOVERY_BENCH",1)[1].split("#endif",1)[0]
rx = (src / "recovery_test.c").read_text(encoding="utf-8")
rx = rx[rx.index("static uint8_t Receive"):rx.index("static RecoveryFault Observe")]
code = r"""
#include <assert.h>
#include <stdio.h>
#include "recovery_test.h"
#define CHASSIS_ZERO_FORCE 0
#define CHASSIS_PARK_LINK_LOST 3
#define switch_is_up(x) ((x)==1)
#define switch_is_down(x) ((x)==2)
typedef struct { struct { int switch_right; } rc; } RC_ctrl_t;
typedef struct {
    int chassis_mode, chassis_speed_buff;
    uint32_t step_window_request;
    uint8_t rc_forward,park_command;
} Chassis_Ctrl_Cmd_s;
volatile RecoveryLink rec_link;
static Chassis_Ctrl_Cmd_s wire;
static int cmd_can_comm, remote=1, sw0=1;
static int RemoteControlRead(RC_ctrl_t *rc) {rc->rc.switch_right=sw0;return remote;}
static void CANCommSend(int id,void *p) {wire=*(Chassis_Ctrl_Cmd_s*)p;}
static int ChassisCommandReceive(Chassis_Ctrl_Cmd_s *p) {*p=wire;return 0;}
static void send(void) {
""" + sender + "}\n" + rx + r"""
static RecoveryLeg m[2]={{.l=.38f,.a=-1.57f},{.l=.38f,.a=-1.57f}};
static int step(unsigned t) {return RecoveryStep(t,Receive(t),OK_REC,m);}
int main(void) {
    assert(!step(0));
    send();assert(!step(5)&&rec_state==PARKED&&rec_link.sw0==1);
    sw0=2;send();assert(step(10)&&rec_state==RETRACT&&rec_link.sw0==2);
    send();send();assert(step(20)&&rec_link.missed==1);
    remote=0;send();assert(!step(25)&&rec_link.online&&!rec_link.rc_online);
    remote=1;send();assert(!step(30));
    sw0=1;send();assert(!step(35));
    sw0=2;send();assert(step(40));
    assert(!step(140)&&!rec_link.online);
    send();assert(!step(145));
    sw0=1;send();assert(!step(150));
    sw0=2;send();assert(step(155));
    wire.chassis_speed_buff=0;
    assert(!step(160)&&!rec_link.compatible);
    puts("SW0 only, sequence gap, remote loss, stale CAN, rearm and wrong firmware OK");
}
"""
with TemporaryDirectory() as tmp:
    main = Path(tmp)/"link.c"
    main.write_text(code,encoding="utf-8")
    exe = Path(tmp)/"link.exe"
    subprocess.run(["gcc","-std=c11","-Wall","-Werror","-I",src,"-I",src.parent/"chassis",main,
                    src.parent/"chassis"/"recovery_path.c","-lm","-o",exe],check=True)
    subprocess.run([exe],check=True)
