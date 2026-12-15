/**
 * @file motor_manager.c
 * @brief 静态九槽电机身份表与统一反馈发布。
 * @details
 * 配置编译生成身份，驱动在CAN回调中发布SI字段、原始帧和接收时间。
 * 设备总线按最终拓扑固定：MG/Yaw=CAN3，Pitch=CAN2，摩擦轮=CAN2，四轮=CAN1。
 * 本表不分配驱动实例、不执行PID、不授权运动；完整输出许可由应用与驱动判断。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-15
 */
#include "motor_manager.h"
#include "../../config/motor_config.h"

#define P630_DEVICE(id, can, isolated_value) \
    {.type = MOTOR_P630, .device_id = (id), .feedback_id = 0x200u + (id), \
     .bus = (can), .configured = (id) >= 1 && (id) <= 8, .isolated = (isolated_value), \
     .capabilities = MOTOR_VALID_POSITION | MOTOR_VALID_VELOCITY | MOTOR_VALID_CURRENT | \
                     MOTOR_VALID_TEMPERATURE | MOTOR_VALID_FAULT}

MotorDeviceStatus mc02_motors[MOTOR_DEVICE_COUNT] = {
    [MOTOR_WHEEL_LF] = P630_DEVICE(MC02_WHEEL_LF_ID, 1, !MC02_CHASSIS_PROFILE_CONFIRMED),
    [MOTOR_WHEEL_RF] = P630_DEVICE(MC02_WHEEL_RF_ID, 1, !MC02_CHASSIS_PROFILE_CONFIRMED),
    [MOTOR_WHEEL_LB] = P630_DEVICE(MC02_WHEEL_LB_ID, 1, !MC02_CHASSIS_PROFILE_CONFIRMED),
    [MOTOR_WHEEL_RB] = P630_DEVICE(MC02_WHEEL_RB_ID, 1, !MC02_CHASSIS_PROFILE_CONFIRMED),
    [MOTOR_FRICTION_LEFT] = P630_DEVICE(MC02_FRICTION_LEFT_ID, 2, true),
    [MOTOR_FRICTION_RIGHT] = P630_DEVICE(MC02_FRICTION_RIGHT_ID, 2, true),
    [MOTOR_LOADER] = {.type = MOTOR_MG4005, .bus = 3, .device_id = MC02_MG_CAN_ID,
        .feedback_id = MC02_MG_FEEDBACK_ID ? MC02_MG_FEEDBACK_ID : 0x140u + MC02_MG_CAN_ID,
        .configured = MC02_MG_CAN_ID >= 1 && MC02_MG_CAN_ID <= (MC02_MG_PROTOCOL_VERSION == 240 ? 63 : 32) &&
            (MC02_MG_FEEDBACK_ID == 0u ||
             MC02_MG_FEEDBACK_ID == 0x140u + MC02_MG_CAN_ID ||
             (MC02_MG_PROTOCOL_VERSION == 240 &&
              MC02_MG_FEEDBACK_ID == 0x180u + MC02_MG_CAN_ID)),
        .isolated = true, .capabilities = MOTOR_VALID_POSITION | MOTOR_VALID_VELOCITY |
            MOTOR_VALID_CURRENT | MOTOR_VALID_TEMPERATURE | MOTOR_VALID_FAULT},
    [MOTOR_YAW] = {.type = MOTOR_J4310, .bus = 3, .device_id = MC02_YAW_CAN_ID,
        .feedback_id = MC02_YAW_MASTER_ID,
        .configured = MC02_YAW_CAN_ID >= 1 && MC02_YAW_CAN_ID <= 2047 &&
                      MC02_YAW_MASTER_ID >= 1 && MC02_YAW_MASTER_ID <= 2047, .isolated = true,
        .capabilities = MOTOR_VALID_POSITION | MOTOR_VALID_VELOCITY | MOTOR_VALID_TORQUE |
                        MOTOR_VALID_TEMPERATURE | MOTOR_VALID_FAULT},
    [MOTOR_PITCH] = {.type = MOTOR_J4310, .bus = 2, .device_id = MC02_PITCH_CAN_ID,
        .feedback_id = MC02_PITCH_MASTER_ID,
        .configured = MC02_PITCH_CAN_ID >= 1 && MC02_PITCH_CAN_ID <= 2047 &&
                      MC02_PITCH_MASTER_ID >= 1 && MC02_PITCH_MASTER_ID <= 2047, .isolated = true,
        .capabilities = MOTOR_VALID_POSITION | MOTOR_VALID_VELOCITY | MOTOR_VALID_TORQUE |
                        MOTOR_VALID_TEMPERATURE | MOTOR_VALID_FAULT},
};

/**
 * @brief 检查已配置同总线设备的反馈ID与同协议节点身份冲突。
 * @note 启动期调用；未知ID不参与比较，检查通过不代表PID/机械参数已确认。
 */
bool MotorManagerConfigValid(void)
{
    for (unsigned i = 0; i < MOTOR_DEVICE_COUNT; ++i)
        for (unsigned j = i + 1; j < MOTOR_DEVICE_COUNT; ++j)
            if (mc02_motors[i].configured && mc02_motors[j].configured &&
                mc02_motors[i].bus == mc02_motors[j].bus &&
                (mc02_motors[i].feedback_id == mc02_motors[j].feedback_id ||
                 (mc02_motors[i].type == mc02_motors[j].type &&
                  mc02_motors[i].device_id == mc02_motors[j].device_id)))
                return false;
    return true;
}

/**
 * @brief 按总线号和反馈ID更新固定设备槽位并增加帧数。
 * @note 通常在CAN ISR调用；调用方保护整份结构，保存的是接收事实，不授予输出许可。
 */
void MotorManagerPublish(uint8_t bus, uint16_t feedback_id, const MotorFeedback *feedback)
{
    for (unsigned i = 0; i < MOTOR_DEVICE_COUNT; ++i)
    {
        MotorDeviceStatus *device = &mc02_motors[i];
        if (device->configured && device->bus == bus && device->feedback_id == feedback_id)
        {
            device->feedback = *feedback;
            ++device->frames;
            device->online = true;
            return;
        }
    }
}

/**
 * @brief 复制设备状态并按调用方期限计算在线和返回有效位。
 * @note MCU读者同步锁定now与数据；过期只清返回副本valid，不销毁原始诊断数据。
 */
MotorDeviceStatus MotorManagerRead(MotorDevice index, uint32_t now_ms, uint32_t timeout_ms)
{
    MotorDeviceStatus result = mc02_motors[index];
    result.online = result.configured && result.frames != 0 &&
                    (uint32_t)(now_ms - result.feedback.timestamp_ms) < timeout_ms;
    if (!result.online)
        result.feedback.valid = 0;
    return result;
}
