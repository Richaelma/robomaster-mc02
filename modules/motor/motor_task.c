/**
 * @file motor_task.c
 * @brief 只收设备登记、统一Motor更新与跨协议急停。
 * @details
 * RobotInit登记可选只收设备（CAN2摩擦轮/Pitch，CAN3 Yaw/MG）；Motor任务1 ms调用主动驱动，
 * Safety 10 ms更新表的在线状态。CAN2/CAN3主动输出由各PROFILE确认门选择；Emergency覆盖全部已接入主动设备。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-15
 */
#include "motor_task.h"
#include "dji_motor.h"
#include "motor_manager.h"
#include "lk_feedback.h"
#include "mg_motor.h"
#include "dmmotor.h"
#include "dm_feedback.h"
#include "robot_def.h"
#include "safety.h"

#if MC02_CAN2_FEEDBACK_ONLY
static DJIMotorInstance *friction_feedback[2];
#endif

#if MC02_CAN2_FEEDBACK_ONLY || MC02_CAN3_FEEDBACK_ONLY
static const DmFeedbackConfig dm_config[2] = {
    {MC02_YAW_MASTER_ID, MC02_YAW_CAN_ID, MC02_YAW_POSITION_LIMIT_RAD,
     MC02_YAW_VELOCITY_LIMIT_RAD_S, MC02_YAW_TORQUE_LIMIT_NM},
    {MC02_PITCH_MASTER_ID, MC02_PITCH_CAN_ID, MC02_PITCH_POSITION_LIMIT_RAD,
     MC02_PITCH_VELOCITY_LIMIT_RAD_S, MC02_PITCH_TORQUE_LIMIT_NM},
};
static uint32_t dm_rejected[2], dm_ambiguous[2];

static uint8_t CANBusNumber(const FDCAN_HandleTypeDef *handle)
{
    if (handle == &hcan1)
        return 1u;
    if (handle == &hcan2)
        return 2u;
    if (handle == &hcan3)
        return 3u;
    return 0u;
}

/**
 * @brief 只收模式解码J4310候选帧并按实际句柄发布通用反馈。
 * @note 所属总线CAN ISR调用；量程未知时仅标记温度/故障有效，不使能电机。
 */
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
    const uint8_t bus = CANBusNumber(can->can_handle);
    if (bus == 0u)
        return;
    memcpy(feedback.raw, can->rx_buff, sizeof(feedback.raw));
    MotorManagerPublish(bus, can->rx_id, &feedback);
}
#endif

/**
 * @brief 检查静态设备身份，按只收开关登记CAN2/CAN3过滤器。
 * @note RobotInit调用一次；CAN2登记摩擦轮与Pitch，CAN3登记Yaw与MG。
 * 主动应用自行登记，配置互斥避免同一反馈ID重复注册。
 */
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
    CAN_Init_Config_s pitch = {
        .can_handle = MC02_PITCH_CAN_HANDLE, .rx_id = dm_config[1].master_id,
        .can_module_callback = ReceiveDMFeedback, .id = (void *)&dm_config[1],
    };
    if (CANRegister(&pitch) == NULL)
        SafetyLatchCritical(SAFETY_FAULT_REGISTRATION);
#endif
#if MC02_CAN3_FEEDBACK_ONLY
    CAN_Init_Config_s yaw = {
        .can_handle = MC02_YAW_CAN_HANDLE, .rx_id = dm_config[0].master_id,
        .can_module_callback = ReceiveDMFeedback, .id = (void *)&dm_config[0],
    };
    if (CANRegister(&yaw) == NULL)
        SafetyLatchCritical(SAFETY_FAULT_REGISTRATION);
    const MGConfig mg = {
        .can_handle = MC02_MG_CAN_HANDLE, .device_id = MC02_MG_CAN_ID,
        .feedback_id = MC02_MG_FEEDBACK_ID, .protocol_version = MC02_MG_PROTOCOL_VERSION,
        .output_enabled = false, .direction = MC02_MG_DIRECTION,
        .reduction_ratio = MC02_MG_REDUCTION_RATIO,
        .current_a_per_lsb = MC02_MG_CURRENT_A_PER_LSB,
        .output_zero_rad = MC02_MG_OUTPUT_ZERO_RAD,
        .control_period_ms = MC02_MG_CONTROL_PERIOD_MS,
        .feedback_timeout_ms = MC02_ACTUATOR_FEEDBACK_TIMEOUT_MS,
        .command_timeout_ms = MC02_ACTUATOR_COMMAND_TIMEOUT_MS,
    };
    if (!MGInit(&mg))
        SafetyLatchCritical(SAFETY_FAULT_REGISTRATION);
#endif
}

/**
 * @brief 刷新九个槽位的在线显示，不改变执行器许可。
 * @note Safety任务10 ms；四轮用底盘时效，其余用ACTUATOR_FEEDBACK_TIMEOUT。
 */
void MotorFeedbackTask(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = HAL_GetTick();
    for (unsigned i = 0; i < MOTOR_DEVICE_COUNT; ++i)
        mc02_motors[i].online = MotorManagerRead(i, now, i < MOTOR_FRICTION_LEFT ?
            MC02_CHASSIS_FEEDBACK_TIMEOUT_MS : MC02_ACTUATOR_FEEDBACK_TIMEOUT_MS).online;
    __set_PRIMASK(mask);
}

/**
 * @brief 在一个Motor周期执行P630、可选MG及可选J4310驱动。
 * @note 目标1 ms；MG内部按CONTROL_PERIOD_MS分频，应用目标在5 ms Robot周期计算。
 */
void MotorControlTask(void)
{
    DJIMotorControl();
    MGTask(HAL_GetTick(), SafetySystemReady()); // 未登记时为空操作；只读模式仅轮询查询帧。
#if MC02_GIMBAL_PROFILE_CONFIRMED
    DMMotorControl();
#endif
}

/**
 * @brief 尽力提交P630零电流、MG81及DM FD，并保持停止请求。
 * @note watchdog/fatal调用；timeout0不等待，总线不可用时须依赖电机自身通信超时。
 */
void MotorEmergencyStop(void)
{
    DJIMotorEmergencyStop();
    MGStop();
    MGTask(HAL_GetTick(), false); // 已配置MG立即尝试0x81；只读模式不发送管理帧。
#if MC02_GIMBAL_PROFILE_CONFIRMED
    DMMotorEmergencyStop();
    DMMotorControl();
#endif
}
