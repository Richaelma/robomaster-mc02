/**
 * @file chassis.h
 * @brief 底盘应用初始化、周期入口与完整配置状态。
 * @details
 * 主动、只收、禁用由motor_config.h选择；ChassisConfigurationValid不代表人工已使能。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#ifndef CHASSIS_H
#define CHASSIS_H
#include <stdbool.h>

/**
 * @brief 底盘应用初始化,请在开启rtos之前调用(目前会被RobotInit()调用)
 * 
 */
void ChassisInit(void);

/**
 * @brief 底盘应用任务,放入实时系统以一定频率运行
 * 
 */
void ChassisTask(void);
bool ChassisConfigurationValid(void);

#endif // CHASSIS_H
