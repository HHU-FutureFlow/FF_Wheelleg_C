#include "motor_task.h"
#include "robot_def.h"
#include "LK9025.h"
#include "HT04.h"
#include "dji_motor.h"
#include "n630.h"
#include "step_motor.h"
#include "servo_motor.h"
#include "power_control.h"

void MotorControlTask()
{
    DJIMotorControl();

#if !CHASSIS_USE_N630_VESC
    PowerControl();
#endif
    N630MotorControl(); // N630 电调统一输出出口（云台板：摩擦轮 N630；未注册实例时无输出）

    // LKMotorControl();
}
