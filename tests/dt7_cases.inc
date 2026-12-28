// 由 test_command.py 与生产解包、CAN 收发和底盘决策模块一起编译。
#define KEY(k) (1u << Key_##k)
static Chassis_Ctrl_Cmd_s resolve(uint16_t keys, float relative)
{
    Chassis_Ctrl_Cmd_s cmd = {.chassis_mode=CHASSIS_FOLLOW_GIMBAL_YAW, .yaw_enable=1};
    cmd.keyboard.keys=keys;
    RobotKeyboardUpdate(&keyboard,&cmd,relative,1,0,.001f);
    return cmd;
}

static void frame(int right,int left,uint16_t keys)
{
    uint8_t data[18]={0};
    const int ch[]={1024,1024,364,1684};
    for(int i=0;i<4;i++) for(int j=0;j<11;j++)
        data[(i*11+j)/8] |= ((ch[i]>>j)&1)<<((i*11+j)%8);
    data[5]|=(right<<4)|(left<<6);
    data[6]=10;data[8]=5;data[14]=keys;data[15]=keys>>8;
    ++rc_frame_seq; // 模拟每 14 ms 到一帧新 DBUS 数据，余量池按帧序号入账
    test_hal_ms += 14;
    dbus_to_rc(data);
    ChassisControlSet();
    CANCommSend(&sender,(uint8_t*)&chassis_cmd_send);
    ChassisCommandReceive(&got);
    assert(!memcmp(&got,&chassis_cmd_send,sizeof(got)));
}

int main(void)
{
    ChassisCommandInit();init_sender();
    assert(sizeof(got)==38);
    // 2026-12-25 新拨杆分工：左拨杆使能（先上后下），右拨杆模式（下键鼠/中摇杆）。
    frame(RC_SW_DOWN,RC_SW_DOWN,KEY(W));assert(!got.yaw_enable); // 未见左杆上挡直接下拨不使能
    frame(RC_SW_DOWN,RC_SW_UP,0);assert(!got.yaw_enable);        // 左杆上挡解锁但仍停止
    frame(RC_SW_UP,RC_SW_MID,0);                                 // 左杆中挡使能 + 右杆上挡（保持）
    assert(got.yaw_enable && got.chassis_mode==CHASSIS_NO_FOLLOW);
    assert(!got.yaw_speed_ref && !gimbal_cmd_send.pitch);
    frame(RC_SW_MID,RC_SW_MID,0);                                // 右杆中挡 → 摇杆模式
    assert(got.chassis_mode==CHASSIS_DT7_STICK && got.stick.forward==660 && got.stick.turn==-660);
    RobotKeyboardUpdate(&keyboard,&got,0,1,0,.001f);
    assert(got.vx==1.5f && got.wz==2.f);
    frame(RC_SW_DOWN,RC_SW_DOWN,KEY(A)|KEY(W));                  // 右杆下拨 → 键鼠模式
    assert(got.chassis_mode==CHASSIS_FOLLOW_GIMBAL_YAW && got.keyboard.keys==(KEY(A)|KEY(W)));
    assert(!got.vx && !got.vy && !got.wz && !got.spin_command && got.keyboard.mouse_x==0);
    assert(got.yaw_enable);
    // Pitch 余量池首帧即入账：mouse.y=5、dir=+1 → +0.0075 rad（新方向为正，旧逻辑为负）。
    uint8_t pact=0,yact=0;float psum=0.f,ysum=0.f;
    for(int i=0;i<400;i++){
        psum += RobotCMDPitchMouseStep(0.002f,1,&pact);
        ysum += ChassisYawMouseStep(0.002f,1,&yact);
    }
    assert(pact && yact);
    assert(fabsf(psum - 0.0075f) < 1e-4f);
    assert(fabsf(ysum) < 1e-6f); // Yaw 首拍为基准对齐，首帧 -0.015 rad 作基准不倾泻
    // 第二帧新增 mouse.x=-20 → 累计角再减 0.03 rad；差分入账后 2 ms 环完整释放 -0.03 rad。
    rc_data[TEMP].mouse.x = -20;
    ++rc_frame_seq; test_hal_ms += 14;
    ChassisControlSet(); CANCommSend(&sender,(uint8_t*)&chassis_cmd_send); ChassisCommandReceive(&got);
    ysum=0.f;
    for(int i=0;i<400;i++) ysum += ChassisYawMouseStep(0.002f,1,&yact);
    assert(yact && fabsf(ysum - (-0.03f)) < 1e-4f);
    // 余账已放完 + 重复 ChassisControlSet（rc_frame_seq 不变）不得二次入账。
    for(int i=0;i<10;i++) ChassisControlSet();
    for(int i=0;i<50;i++){
        assert(fabsf(RobotCMDPitchMouseStep(0.002f,1,&pact)) < 1e-6f && pact);
        assert(fabsf(ChassisYawMouseStep(0.002f,1,&yact)) < 1e-6f && yact);
    }
    // run=0 立即清余账退出接管
    assert(RobotCMDPitchMouseStep(0.002f,0,&pact) == 0.f && !pact);
    assert(ChassisYawMouseStep(0.002f,0,&yact) == 0.f && !yact);
    RobotKeyboardUpdate(&keyboard,&got,-PI/4,1,0,.001f);
    assert(fabsf(got.vx-1)<1e-5f && !got.vy);
    assert(resolve(KEY(W),0).vx==1 && resolve(KEY(S),0).vx==-1);
    assert(resolve(KEY(A),0).wz>0 && resolve(KEY(D),.4f).wz<0);
    assert(resolve(KEY(A),-79*PI/180).vx==0);
    float partial=resolve(KEY(A),-85*PI/180).vx;
    assert(fabsf(partial-.5f)<.001f);
    assert(resolve(KEY(A),-PI/2).vx==1);
    assert(resolve(KEY(D),-PI/2).vx==-1);
    assert(resolve(0,-PI/2).wz<0 && !resolve(0,-PI/2).vx);
    // 无移动输入时正负对称，零点到 10° 严格递增，之后满速。
    assert(resolve(0,0).wz==0);
    float previous=0;
    for(int i=1;i<=100;i++){
        float angle=FOLLOW_FULL_SPEED_RAD*i/100.f;
        float w=resolve(0,angle).wz;
        assert(w>previous && w<=FOLLOW_MAX_WZ && fabsf(w+resolve(0,-angle).wz)<1e-5f);
        previous=w;
    }
    assert(fabsf(resolve(0,PI/180).wz-.1984f)<1e-5f);
    assert(fabsf(resolve(0,5*PI/180).wz-2.f)<1e-5f);
    assert(resolve(0,FOLLOW_FULL_SPEED_RAD).wz==FOLLOW_MAX_WZ);
    assert(resolve(0,12*PI/180).wz==FOLLOW_MAX_WZ && resolve(0,-12*PI/180).wz==-FOLLOW_MAX_WZ);
    assert(ChassisFollowSmoothTurn(.1f,.1f,.001f)==0);
    assert(ChassisFollowSmoothTurn(.1f,.11f,.001f)<0);
    assert(ChassisFollowSmoothTurn(.1f,0,0)==0);
    // 带键分支仍按原速率对齐。
    assert(resolve(KEY(W),PI/180).wz==FOLLOW_MAX_WZ);
    assert(resolve(KEY(A),0).wz>0 && resolve(KEY(D),0).wz<0);
    resolve(0,0);
    assert(resolve(KEY(D),-PI/2).vx==-1);
    resolve(0,0);
    assert(resolve(KEY(D),PI/2).vx==1 && resolve(KEY(A),PI/2).vx==-1);
    assert(resolve(KEY(W)|KEY(S)|KEY(A)|KEY(D),0).vx==0);
    assert(fabsf(resolve(KEY(S)|KEY(D),-PI/4).vx+1)<.001f);
    assert(fabsf(resolve(KEY(S)|KEY(A),PI/4).vx+1)<.001f);
    assert(fabsf(resolve(KEY(W)|KEY(D),PI/4).vx-1)<.001f);
    assert(fabsf(ChassisFollowTurn(.1f,.1f,.001f))<.001f);
    assert(ChassisFollowTurn(-PI+.1f,PI-.1f,.001f)>0);
    resolve(0,0);
    for(int i=0;i<50;i++){
        Chassis_Ctrl_Cmd_s a=resolve(KEY(C)|KEY(Z)|KEY(Shift)|KEY(W),0);
        assert(a.vx==2.25f && a.leg_length_target==.35f);
    }
    resolve(0,0);assert(resolve(KEY(C)|KEY(Z)|KEY(W),0).vx==.5f);
    assert(resolve(KEY(W),0).leg_length_target==.15f);
    assert(resolve(KEY(C)|KEY(Z)|KEY(W),0).vx==1);
    for(int i=0;i<20;i++){
        Chassis_Ctrl_Cmd_s a=resolve(KEY(R)|KEY(W),0);
        assert(a.spin_command==1 && !a.vx && !a.vy);
    }
    resolve(0,0);assert(!resolve(KEY(R),0).spin_command);
    frame(RC_SW_DOWN,RC_SW_UP,KEY(W));assert(!got.yaw_enable && got.park_command==CHASSIS_PARK_REQUEST);
    RobotKeyboardUpdate(&keyboard,&got,0,1,0,.001f);
    assert(!keyboard.active && !keyboard.spin);
    assert(!resolve(KEY(R),0).spin_command);
    online=0;
    ChassisControlSet();assert(!chassis_cmd_send.yaw_enable && chassis_cmd_send.park_command==CHASSIS_PARK_LINK_LOST);
    puts("DT7 DBUS / 38-byte CAN / chassis keyboard / follow / spin OK");
}
