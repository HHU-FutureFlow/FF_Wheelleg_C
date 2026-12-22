#ifndef ROBOT_CMD_H
#define ROBOT_CMD_H


/**
 * @brief 机器人核心控制任务初始化,会被RobotInit()调用
 * 
 */
void RobotCMDInit();

/**
 * @brief 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率)
 * 
 */
void RobotCMDTask();

// 仅在线遥控且已解除停机时允许 Pitch 出力。
int RobotCMDPitchPermitted(void);
int RobotCMDPitchStopped(void); // SW0 停放状态，区别于临时掉线
float RobotCMDPitchRate(void); // 上仰为正，rad/s

#endif // !ROBOT_CMD_H