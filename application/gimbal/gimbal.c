#include "gimbal.h"
#include "motor_manager.h"
#include "robot_def.h"
#include "main.h"

static Gimbal_Upload_Data_s feedback = {.isolated = 1};

void GimbalInit(void) { feedback.isolated = 1; }

void GimbalTask(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    feedback.motors_online_mask =
        (MotorManagerRead(MOTOR_YAW, HAL_GetTick(), MC02_CHASSIS_FEEDBACK_TIMEOUT_MS).online ? 1u : 0u) |
        (MotorManagerRead(MOTOR_PITCH, HAL_GetTick(), MC02_CHASSIS_FEEDBACK_TIMEOUT_MS).online ? 2u : 0u);
    __set_PRIMASK(mask);
}

const Gimbal_Upload_Data_s *GimbalReadFeedback(void) { return &feedback; }
