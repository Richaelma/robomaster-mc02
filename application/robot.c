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

void RobotTask(void)
{
    RobotCMDTask();
    ChassisTask();
    GimbalTask();
    ShootTask();
}
