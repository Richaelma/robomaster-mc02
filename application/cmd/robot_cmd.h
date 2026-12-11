/**
 * @file robot_cmd.h
 * @brief 人工底盘命令的初始化、周期更新与在线查询接口。
 * @details
 * 构建选择communication_config.h中的人工来源；5 ms更新入口由RobotTask调用。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#ifndef ROBOT_CMD_H
#define ROBOT_CMD_H
#include <stdbool.h>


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
bool RobotCMDOnline(void);

#endif // !ROBOT_CMD_H
