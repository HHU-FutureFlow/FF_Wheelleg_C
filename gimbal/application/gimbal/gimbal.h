#ifndef GIMBAL_H
#define GIMBAL_H

/**
 * @brief 初始化云台,会被RobotInit()调用
 * 
 */
void GimbalInit();

/**
 * @brief 云台任务
 * 
 */
void GimbalTask();

/**
 * @brief 云台高频控制任务（500Hz），运行 pitch 串级 PID
 *
 */
void GimbalControlTask(void);

#endif // GIMBAL_H