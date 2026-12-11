#include "shoot.h"
#include "motor_manager.h"
#include "robot_def.h"
#include "main.h"

static Shoot_Upload_Data_s feedback = {.isolated = 1};

void ShootInit(void) { feedback.isolated = 1; }

void ShootTask(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    feedback.motors_online_mask =
        (MotorManagerRead(MOTOR_FRICTION_LEFT, HAL_GetTick(), MC02_CHASSIS_FEEDBACK_TIMEOUT_MS).online ? 1u : 0u) |
        (MotorManagerRead(MOTOR_FRICTION_RIGHT, HAL_GetTick(), MC02_CHASSIS_FEEDBACK_TIMEOUT_MS).online ? 2u : 0u) |
        (MotorManagerRead(MOTOR_LOADER, HAL_GetTick(), MC02_CHASSIS_FEEDBACK_TIMEOUT_MS).online ? 4u : 0u);
    __set_PRIMASK(mask);
}

const Shoot_Upload_Data_s *ShootReadFeedback(void) { return &feedback; }
