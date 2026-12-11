/**
 * @file robot.c
 * @brief 整车模块注册与Robot任务的应用调度入口。
 * @details
 * 启动期按BSP→人工输入/裁判→底盘→只收诊断→云台/发射→任务创建组织初始化。
 * 运行期由5 ms Robot任务顺序调用四个应用，协议与CAN发送交给各设备/Motor任务。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include "bsp_init.h"
#include "chassis.h"
#include "robot.h"
#include "robot_cmd.h"
#include "robot_def.h"
#include "robot_task.h"
#include "rm_referee.h"
#include "motor_task.h"
#include "gimbal.h"
#include "shoot.h"
#include "message_center.h"
#include "daemon.h"
#include "safety.h"
#include "bsp_usart.h"

/**
 * @brief 调度器启动前注册设备、应用和业务任务。
 * @note main在外设初始化后调用一次；注册期间屏蔽IRQ，失败锁存并恢复IRQ后返回。
 * INS_Init不在此执行，USB由Default任务初始化；未确认配置不登记主动输出实例。
 */
void RobotInit(void)
{
    // 实例注册完成后再允许外设中断调用接收回调。
    __disable_irq();

    BSPInit();
    RobotCMDInit();
    RefereeInit(MC02_REFEREE_UART);
    ChassisInit();
    MotorFeedbackInit();
    GimbalInit();
    ShootInit();
    if (mc02_message_registration_errors || mc02_daemon_registration_errors ||
        mc02_usart_registration_errors || !SafetySystemReady())
    {
        SafetyLatchCritical(SAFETY_FAULT_REGISTRATION);
        __enable_irq();
        return;
    }
    OSTaskInit();

    __enable_irq();
}

/**
 * @brief 按命令、底盘、云台、发射顺序执行一个应用周期。
 * @note 由StartRobot按MC02_ROBOT_TASK_DELAY_MS调用；电机发送由独立Motor任务负责。
 */
void RobotTask(void)
{
    RobotCMDTask();
    ChassisTask();
    GimbalTask();
    ShootTask();
}
