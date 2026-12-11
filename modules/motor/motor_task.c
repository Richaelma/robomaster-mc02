#include "motor_task.h"
#include "dji_motor.h"
#include "motor_manager.h"
#include "lk_feedback.h"
#include "dm_feedback.h"
#include "robot_def.h"
#include "safety.h"

#if MC02_CAN2_FEEDBACK_ONLY
static DJIMotorInstance *friction_feedback[2];
static LKMGFeedback mg_feedback;
#endif

#if MC02_CAN3_FEEDBACK_ONLY
static const DmFeedbackConfig dm_config[2] = {
    {MC02_YAW_MASTER_ID, MC02_YAW_CAN_ID, MC02_YAW_POSITION_LIMIT_RAD,
     MC02_YAW_VELOCITY_LIMIT_RAD_S, MC02_YAW_TORQUE_LIMIT_NM},
    {MC02_PITCH_MASTER_ID, MC02_PITCH_CAN_ID, MC02_PITCH_POSITION_LIMIT_RAD,
     MC02_PITCH_VELOCITY_LIMIT_RAD_S, MC02_PITCH_TORQUE_LIMIT_NM},
};
static uint32_t dm_rejected[2], dm_ambiguous[2];

static void ReceiveDMFeedback(CANInstance *can)
{
    const unsigned axis = can->id == &dm_config[0] ? 0 : 1;
    DmFeedback sample;
    const DmFeedbackResult result = DmFeedbackDecode(&dm_config[axis], can->rx_id,
                                                     can->rx_buff, can->rx_len, &sample);
    if (result != DM_FEEDBACK_CANDIDATE)
    {
        if (result == DM_FEEDBACK_AMBIGUOUS)
            ++dm_ambiguous[axis];
        else
            ++dm_rejected[axis];
        return;
    }
    MotorFeedback feedback = {
        .timestamp_ms = HAL_GetTick(),
        .valid = MOTOR_VALID_TEMPERATURE | MOTOR_VALID_FAULT,
        .temperature_c = sample.winding_temperature_c,
        .fault_code = sample.status <= 1 ? 0 : sample.status,
    };
    if (sample.scale_valid)
    {
        feedback.valid |= MOTOR_VALID_POSITION | MOTOR_VALID_VELOCITY | MOTOR_VALID_TORQUE;
        feedback.position_rad = sample.position_rad;
        feedback.velocity_rad_s = sample.velocity_rad_s;
        feedback.torque_nm = sample.torque_nm;
    }
    memcpy(feedback.raw, can->rx_buff, sizeof(feedback.raw));
    MotorManagerPublish(3, can->rx_id, &feedback);
}
#endif

void MotorFeedbackInit(void)
{
    if (!MotorManagerConfigValid())
    {
        SafetyLatchCritical(SAFETY_FAULT_REGISTRATION);
        return;
    }
#if MC02_CAN2_FEEDBACK_ONLY
    const uint8_t ids[] = {MC02_FRICTION_LEFT_ID, MC02_FRICTION_RIGHT_ID};
    for (unsigned i = 0; i < 2; ++i)
    {
        const CAN_Init_Config_s config = {
            .can_handle = MC02_FRICTION_CAN_HANDLE, .rx_id = 0x200u + ids[i], .tx_id = ids[i],
        };
        friction_feedback[i] = DJIMotorInitP630Feedback(config, MC02_CHASSIS_FEEDBACK_TIMEOUT_MS);
        if (friction_feedback[i] == NULL)
            SafetyLatchCritical(SAFETY_FAULT_REGISTRATION);
    }
    if (!LKMGFeedbackRegister(&mg_feedback, MC02_MG_CAN_HANDLE, MC02_MG_CAN_ID))
        SafetyLatchCritical(SAFETY_FAULT_REGISTRATION);
#endif
#if MC02_CAN3_FEEDBACK_ONLY
    for (unsigned i = 0; i < 2; ++i)
    {
        CAN_Init_Config_s config = {
            .can_handle = MC02_GIMBAL_CAN_HANDLE, .rx_id = dm_config[i].master_id,
            .can_module_callback = ReceiveDMFeedback, .id = (void *)&dm_config[i],
        };
        if (CANRegister(&config) == NULL)
            SafetyLatchCritical(SAFETY_FAULT_REGISTRATION);
    }
#endif
}

void MotorFeedbackTask(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    for (unsigned i = 0; i < MOTOR_DEVICE_COUNT; ++i)
        mc02_motors[i].online = MotorManagerRead(i, HAL_GetTick(), MC02_CHASSIS_FEEDBACK_TIMEOUT_MS).online;
    __set_PRIMASK(mask);
}

void MotorControlTask(void)
{
    DJIMotorControl();
}
