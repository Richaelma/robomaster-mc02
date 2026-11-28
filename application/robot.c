#include "bsp_init.h"
#include "chassis.h"
#include "robot.h"
#include "robot_cmd.h"
#include "robot_def.h"
#include "robot_task.h"
#include "rm_referee.h"

#if MC02_CAN2_FEEDBACK_ONLY
#include "dji_motor.h"
#include "lk_feedback.h"

// Ozone 直接观察原驱动实例，不创建额外的设备任务。
static DJIMotorInstance *friction_feedback[2];
static LKMGFeedback mg_feedback;

static void InitCAN2Feedback(void)
{
    const uint8_t ids[] = {MC02_FRICTION_LEFT_ID, MC02_FRICTION_RIGHT_ID};
    for (uint8_t index = 0; index < 2; ++index)
    {
        const CAN_Init_Config_s config = {
            .can_handle = MC02_FRICTION_CAN_HANDLE,
            .rx_id = 0x200U + ids[index],
            .tx_id = ids[index],
        };
        friction_feedback[index] = DJIMotorInitP630Feedback(config, MC02_CHASSIS_FEEDBACK_TIMEOUT_MS);
    }
    LKMGFeedbackRegister(&mg_feedback, MC02_MG_CAN_HANDLE, MC02_MG_CAN_ID);
}
#endif

void RobotInit(void)
{
    // 实例注册完成后再允许外设中断调用接收回调。
    __disable_irq();

    BSPInit();
    RobotCMDInit();
    RefereeInit(MC02_REFEREE_UART);
    ChassisInit();
#if MC02_CAN2_FEEDBACK_ONLY
    InitCAN2Feedback();
#endif
    OSTaskInit();

    __enable_irq();
}

void RobotTask(void)
{
    RobotCMDTask();
    ChassisTask();
}
