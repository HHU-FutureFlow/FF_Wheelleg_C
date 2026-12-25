#include "dmmotor.h"
#include <math.h>
#include "memory.h"
#include "general_def.h"
#include "user_lib.h"
#include "cmsis_os.h"
#include "string.h"
#include "daemon.h"
#include "stdlib.h"
#include "bsp_log.h"

static uint8_t idx;
static DMMotorInstance *dm_motor_instance[DM_MOTOR_CNT];
static osThreadId dm_task_handle[DM_MOTOR_CNT];


 void DMMotorSetMode(DMMotor_Mode_e cmd, DMMotorInstance *motor)
{
    memset(motor->motor_can_instace->tx_buff, 0xff, 7);  // 发送电机指令的时候前面7bytes都是0xff
    motor->motor_can_instace->tx_buff[7] = (uint8_t)cmd; // 最后一位是命令id
    CANTransmit(motor->motor_can_instace, 1);
}

static void DMMotorDecode(CANInstance *motor_can)
{
    uint16_t tmp; // 用于暂存解析值,稍后转换成float数据,避免多次创建临时变量
    uint8_t *rxbuff = motor_can->rx_buff;
    DMMotorInstance *motor = (DMMotorInstance *)motor_can->id;
    DM_Motor_Measure_s *measure = &(motor->measure); // 将can实例中保存的id转换成电机实例的指针

    // 达妙反馈高四位状态码：0=失能 1=使能正常 >=8=故障（供自动补使能及收腿台架读取）。
    measure->state = rxbuff[0] >> 4;
    DaemonReload(motor->motor_daemon);

    tmp = (uint16_t)((rxbuff[1] << 8) | rxbuff[2]);
    measure->position = MotorUintToFloat(tmp, (-motor->range.p_max), motor->range.p_max, 16);

    /* 多圈展开：反馈到 +12.5 后继续转会跳到 -12.5（已实测），两帧之间不可能真的转过半个量程，
     * 所以差值超过 motor->range.p_max 一定是跳变，据此计圈。第一帧只记录不计圈。 */
    if (!measure->init_flag)
    {
        measure->last_position = measure->position;
        measure->total_round = 0;
        /* 第一帧：位置参考先设成当前位置，避免位置模式下拿默认 0 当目标猛冲一下 */
        if (motor->ctrl_mode == DM_CTRL_POSITION)
            motor->pid_ref = measure->position;
        measure->init_flag = 1;
    }
    if (measure->position - measure->last_position > motor->range.p_max)
        measure->total_round--;
    else if (measure->position - measure->last_position < -motor->range.p_max)
        measure->total_round++;
    measure->total_position = measure->position + measure->total_round * (motor->range.p_max - (-motor->range.p_max));
    measure->last_position = measure->position;

    tmp = (uint16_t)((rxbuff[3] << 4) | rxbuff[4] >> 4);
    measure->velocity = MotorUintToFloat(tmp, (-motor->range.v_max), motor->range.v_max, 12);

    tmp = (uint16_t)(((rxbuff[4] & 0x0f) << 8) | rxbuff[5]);
    measure->torque = MotorUintToFloat(tmp, (-motor->range.t_max), motor->range.t_max, 12);

    measure->T_Mos = (float)rxbuff[6];
    measure->T_Rotor = (float)rxbuff[7];
    
}

static void DMMotorLostCallback(void *motor_ptr)
{
}
void DMMotorCaliEncoder(DMMotorInstance *motor)
{
    DMMotorSetMode(DM_CMD_ZERO_POSITION, motor);
    DWT_Delay(0.1);
}
DMMotorInstance *DMMotorInit(Motor_Init_Config_s *config)
{
    const DMMotorRange_s joint = {DM_P_MAX, DM_V_MAX, DM_T_MAX};
    return DMMotorInitWithRange(config, &joint);
}

DMMotorInstance *DMMotorInitWithRange(Motor_Init_Config_s *config, const DMMotorRange_s *range)
{
    if (!config || !range || idx >= DM_MOTOR_CNT ||
        !(range->p_max > 0 && range->v_max > 0 && range->t_max > 0) ||
        !isfinite(range->p_max + range->v_max + range->t_max))
    {
        Error_Handler();
        return NULL;
    }
    DMMotorInstance *motor = calloc(1, sizeof *motor);
    if (!motor) Error_Handler();
    
    motor->range = *range;
    motor->motor_settings = config->controller_setting_init_config;
    PIDInit(&motor->current_PID, &config->controller_param_init_config.current_PID);
    PIDInit(&motor->speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&motor->angle_PID, &config->controller_param_init_config.angle_PID);
    motor->other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    motor->other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;

    config->can_init_config.can_module_callback = DMMotorDecode;
    config->can_init_config.id = motor;
    motor->motor_can_instace = CANRegister(&config->can_init_config);

    Daemon_Init_Config_s conf = {
        .callback = DMMotorLostCallback,
        .owner_id = motor,
        .reload_count = 10,
    };
    motor->motor_daemon = DaemonRegister(&conf);

    DMMotorEnable(motor);
    DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);
    DWT_Delay(0.1);
    // DMMotorCaliEncoder(motor);
    DWT_Delay(0.1);
    dm_motor_instance[idx++] = motor;
    return motor;
}

void DMMotorSetRef(DMMotorInstance *motor, float ref)
{
    motor->pid_ref = ref;
}

void DMMotorEnable(DMMotorInstance *motor)
{
    motor->stop_flag = MOTOR_ENALBED;
}

void DMMotorStop(DMMotorInstance *motor)//不使用使能模式是因为需要收到反馈
{
    motor->stop_flag = MOTOR_STOP;
}

void DMMotorOuterLoop(DMMotorInstance *motor, Closeloop_Type_e type)
{
    motor->motor_settings.outer_loop_type = type;
}
void DMMotorSetCtrlMode(DMMotorInstance *motor, DMMotorCtrlMode_e mode)
{
    motor->ctrl_mode = mode;
}

void DMMotorSetAutoEnableRetry(DMMotorInstance *motor, uint8_t enable)
{
    if (motor)
        motor->auto_enable_retry = enable ? 1u : 0u;
}

uint8_t DMMotorNearestPosRef(DMMotorInstance *motor, float target_abs, float *cmd)
{
    DM_Motor_Measure_s *m = &motor->measure;
    if (!m->init_flag || m->total_round != 0)
        return 0; // 没反馈，或已跨过 ±12.5：电机内部位置环的参考系不确定，不给位置指令
    float d = target_abs - m->total_position;
    d -= PI2 * floorf((d + PI) / PI2); // 归一化到 [-π, π)
    float c = m->position + d;
    if (c > motor->range.p_max || c < (-motor->range.p_max))
        return 0;
    *cmd = c;
    return 1;
}

//@Todo: 目前只实现了力控，更多位控PID等请自行添加
void DMMotorTask(void const *argument)
{
    float  pid_ref, set;
    DMMotorInstance *motor = (DMMotorInstance *)argument;
   //DM_Motor_Measure_s *measure = &motor->measure;
    Motor_Control_Setting_s *setting = &motor->motor_settings;
    //CANInstance *motor_can = motor->motor_can_instace;
    //uint16_t tmp;
    DMMotor_Send_s motor_send_mailbox;
    uint16_t auto_enable_cnt = 50u;
    uint8_t fault_clear_turn = 0u;
    while (1)
    {
        pid_ref = motor->pid_ref;
        
        set = pid_ref;
        if (setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
            set *= -1;

        // 硬件未确认使能（state!=1）且请求使能时：补发 0xFC（约 100 ms 周期），期间发零力矩 MIT 帧保反馈且防突加力矩。
        uint8_t auto_enable_hold = (motor->auto_enable_retry && motor->stop_flag == MOTOR_ENALBED &&
                                    (!motor->measure.init_flag || motor->measure.state != 1));
        uint8_t send_mit = 1u;
        if (auto_enable_hold)
        {
            if (++auto_enable_cnt >= 50u)
            {
                auto_enable_cnt = 0u;
                send_mit = 0u;
                if (motor->measure.init_flag && motor->measure.state >= 8)
                {
                    if (fault_clear_turn)
                        DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);
                    else
                        DMMotorSetMode(DM_CMD_CLEAR_ERROR, motor);
                    fault_clear_turn = (uint8_t)!fault_clear_turn;
                }
                else
                {
                    fault_clear_turn = 0u;
                    DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);
                }
            }
        }
        else
            auto_enable_cnt = 50u;

        if (!motor->measure.init_flag)
        {
            /* 还没收到过反馈：发 Kp=Kd=T=0 的空帧，只为让电机回一帧反馈，不出力 */
            motor_send_mailbox.position_des = MotorFloatToUint(0, (-motor->range.p_max), motor->range.p_max, 16);
            motor_send_mailbox.velocity_des = MotorFloatToUint(0, (-motor->range.v_max), motor->range.v_max, 12);
            motor_send_mailbox.torque_des = MotorFloatToUint(0, (-motor->range.t_max), motor->range.t_max, 12);
            motor_send_mailbox.Kp = 0;
            motor_send_mailbox.Kd = 0;
        }
        else if (motor->ctrl_mode == DM_CTRL_TORQUE)
    {    
       
        LIMIT_MIN_MAX(set, (-motor->range.t_max), motor->range.t_max);
        motor_send_mailbox.position_des = MotorFloatToUint(0, (-motor->range.p_max), motor->range.p_max, 16);
        motor_send_mailbox.velocity_des = MotorFloatToUint(0, (-motor->range.v_max), motor->range.v_max, 12);
        motor_send_mailbox.torque_des = MotorFloatToUint(set, (-motor->range.t_max), motor->range.t_max, 12);
        motor_send_mailbox.Kp = 0.0f;
        motor_send_mailbox.Kd = 0.0f;

        if(motor->stop_flag == MOTOR_STOP)
            motor_send_mailbox.torque_des = MotorFloatToUint(0, (-motor->range.t_max), motor->range.t_max, 12);
    }

    else  // DM_CTRL_POSITION
    {
        // ===== 位置保持模式 =====
        // pid_ref 此时语义是：目标位置（弧度）
        float target_pos = set;
        LIMIT_MIN_MAX(target_pos, (-motor->range.p_max), motor->range.p_max);

        motor_send_mailbox.position_des = MotorFloatToUint(target_pos, (-motor->range.p_max), motor->range.p_max, 16);
        motor_send_mailbox.velocity_des = MotorFloatToUint(0.0f, (-motor->range.v_max), motor->range.v_max, 12);
        motor_send_mailbox.torque_des   = MotorFloatToUint(0.0f, (-motor->range.t_max), motor->range.t_max, 12); // 前馈力矩=0
        motor_send_mailbox.Kp = 560.0f;   // 位置刚度
        motor_send_mailbox.Kd = 4.0f;    // 阻尼，别写0

        if (motor->stop_flag == MOTOR_STOP)
        {
            // 急停：力矩清零，Kp/Kd也清，电机无力
            motor_send_mailbox.torque_des = MotorFloatToUint(0, (-motor->range.t_max), motor->range.t_max, 12);
            motor_send_mailbox.Kp = 0.0f;
            motor_send_mailbox.Kd = 0.0f;
        }
    }



        if (auto_enable_hold)
        {
            motor_send_mailbox.position_des = MotorFloatToUint(0, (-motor->range.p_max), motor->range.p_max, 16);
            motor_send_mailbox.velocity_des = MotorFloatToUint(0, (-motor->range.v_max), motor->range.v_max, 12);
            motor_send_mailbox.torque_des = 0u;
            motor_send_mailbox.Kp = 0u;
            motor_send_mailbox.Kd = 0u;
        }

        motor->motor_can_instace->tx_buff[0] = (uint8_t)(motor_send_mailbox.position_des >> 8);
        motor->motor_can_instace->tx_buff[1] = (uint8_t)(motor_send_mailbox.position_des);
        motor->motor_can_instace->tx_buff[2] = (uint8_t)(motor_send_mailbox.velocity_des >> 4);
        motor->motor_can_instace->tx_buff[3] = (uint8_t)(((motor_send_mailbox.velocity_des & 0xF) << 4) | (motor_send_mailbox.Kp >> 8));
        motor->motor_can_instace->tx_buff[4] = (uint8_t)(motor_send_mailbox.Kp);
        motor->motor_can_instace->tx_buff[5] = (uint8_t)(motor_send_mailbox.Kd >> 4);
        motor->motor_can_instace->tx_buff[6] = (uint8_t)(((motor_send_mailbox.Kd & 0xF) << 4) | (motor_send_mailbox.torque_des >> 8));
        motor->motor_can_instace->tx_buff[7] = (uint8_t)(motor_send_mailbox.torque_des);

        if (send_mit)
            CANTransmit(motor->motor_can_instace, 1);

        osDelay(2);
    }
}
void DMMotorControlInit()
{
    static char names[DM_MOTOR_CNT][4];
    if (!idx)
        return;
    for (size_t i = 0; i < idx; i++)
    {
        // CMSIS 宏会把标识符转成字符串，显式指定每个实例的持久名称。
        names[i][0] = 'd';
        names[i][1] = 'm';
        names[i][2] = '0' + i;
        osThreadDef(dm, DMMotorTask, osPriorityNormal, 0, 128);
        osThreadDef_t def = *osThread(dm);
        def.name = names[i];
        dm_task_handle[i] = osThreadCreate(&def, dm_motor_instance[i]);
        if (!dm_task_handle[i]) Error_Handler();
    }
}