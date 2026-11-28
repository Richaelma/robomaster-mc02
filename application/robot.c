#include "bsp_init.h"
#include "chassis.h"
#include "robot.h"
#include "robot_cmd.h"
#include "robot_def.h"
#include "robot_task.h"
#include "rm_referee.h"

void RobotInit(void)
{
    // 实例注册完成后再允许外设中断调用接收回调。
    __disable_irq();

    BSPInit();
    RobotCMDInit();
    RefereeInit(MC02_REFEREE_UART);
    ChassisInit();
    OSTaskInit();

    __enable_irq();
}

void RobotTask(void)
{
    RobotCMDTask();
    ChassisTask();
}
