#pragma once

// 调度目标，真实执行耗时与栈余量由 mc02_diagnostics 记录。
#define MC02_INS_TASK_DELAY_MS 1u
#define MC02_MOTOR_TASK_DELAY_MS 1u
#define MC02_ROBOT_TASK_DELAY_MS 5u
#define MC02_DAEMON_TASK_DELAY_MS 10u
#define MC02_TELEMETRY_TASK_DELAY_MS 10u
#ifndef MC02_DEBUG_RTT
#define MC02_DEBUG_RTT 0
#endif
// 受控 24 V 电源尚无已确认负载，保持 GPIO 初始化低电平。
#define MC02_CONTROLLED_POWER_CONFIGURED 0
