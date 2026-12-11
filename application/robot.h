/**
 * @file robot.h
 * @brief RobotInit和RobotTask的整车应用入口声明。
 * @details
 * RobotInit在调度器启动前调用，RobotTask由5 ms应用任务调用；不在这里配置设备协议。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#ifndef ROBOT_H
#define ROBOT_H

/**
 * @brief 机器人初始化,请在开启rtos之前调用.这也是唯一需要放入main函数的函数
 * 
 */
void RobotInit(void);

/**
 * @brief 机器人任务,放入实时系统以一定频率运行,内部会调用各个应用的任务
 * 
 */
void RobotTask(void);

#endif
