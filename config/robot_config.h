/**
 * @file robot_config.h
 * @brief 整车任务调度目标、RTT和受控电源配置声明。
 * @details
 * 本文件不保存机械标定。用户根据执行耗时、总线负载与现场需求调整周期和日志。
 * 周期会影响闭环与超时关系，实际优先级/栈在robot_task.c维护。
 * 电源宏仅声明配置状态，不会自动拉高电源GPIO；所有修改均需重新编译。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#pragma once

// 调度目标，真实执行耗时与栈余量由 mc02_diagnostics 记录。
#define MC02_INS_TASK_DELAY_MS 1u // INS任务释放目标ms，实际dt由DWT测量。
#define MC02_MOTOR_TASK_DELAY_MS 1u // 统一Motor任务释放目标ms，驱动可进一步分频。
#define MC02_ROBOT_TASK_DELAY_MS 5u // RobotCMD/Chassis/Gimbal/Shoot应用目标周期ms。
#define MC02_DAEMON_TASK_DELAY_MS 10u // Safety及Daemon服务目标周期ms，计数型超时与它相关。
#define MC02_TELEMETRY_TASK_DELAY_MS 10u // USB遥测任务目标周期ms，姿态/诊断另有各自间隔。
#ifndef MC02_DEBUG_RTT
#define MC02_DEBUG_RTT 0 // 1启用RTT诊断输出；Makefile RTT=1还会打开日志宏。
#endif
// 受控 24 V 电源尚无已确认负载，保持 GPIO 初始化低电平。
#define MC02_CONTROLLED_POWER_CONFIGURED 0 // 受控24 V负载配置状态声明，不能靠置1自动打开GPIO。
