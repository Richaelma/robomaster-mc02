/**
 * @file lk_feedback.c
 * @brief 瓴控V236/V240字段分支及保留的旧被动V236解码。
 * @details
 * 按各类状态分别记录帧数与时间戳，避免把稀疏应答当同次采样。
 * 新MG驱动调用DecodeVersion，旧Decode/Register仅供显式V236兼容；独立双编码器valid始终未确认。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include "lk_feedback.h"
#include "motor_manager.h"
#include "../../../config/motor_config.h"

#include <string.h>

enum
{
    LK_MG_CAN_BASE_ID = 0x140,
    LK_MG_MAX_DEVICE_ID = 32,
    LK_MG_FRAME_SIZE = 8,
    LK_MG_STATUS1_CODE = 0x9A,
    LK_MG_STATUS2_CODE = 0x9C,
    LK_MG_ENCODER_CODE = 0x90,
    LK_MG_MULTI_ANGLE_CODE = 0x92,
    LK_MG_SINGLE_ANGLE_CODE = 0x94,
};

static uint16_t ReadLE16(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

/**
 * @brief 根据显式版本解析8字节MG应答并分别更新时间戳。
 * @note 9A：D1 S8°C，D2..3 U16 0.01V，D4..5 S16 0.01A；V236 D6完整状态/D7故障，V240 D6高4位状态、低4位与D7合12位故障。
 * 9C/A1..A8：D2..3 S16 Iq原值，D4..5 S16电机deg/s，D6..7 U16原始位置，均小端；电流比例由实机确认。
 * 90旧版D2/4/6三个U16，新版D1选择器和D4..7 U32；92 D1..7 S56电机0.01deg，94 D4..7 U32 0.01deg。
 */
static LKMGFeedbackResult Decode(LKMGFeedback *feedback, const uint8_t *data,
                                 size_t length, uint32_t timestamp_ms,
                                 uint16_t protocol_version, bool passive)
{
    const bool control_reply = !passive && length == LK_MG_FRAME_SIZE &&
                               data[0] >= 0xA1u && data[0] <= 0xA8u;
    if ((protocol_version != 236u && protocol_version != 240u) ||
        length != LK_MG_FRAME_SIZE ||
        (data[0] != LK_MG_STATUS1_CODE && data[0] != LK_MG_STATUS2_CODE &&
         data[0] != LK_MG_ENCODER_CODE && data[0] != LK_MG_MULTI_ANGLE_CODE &&
         data[0] != LK_MG_SINGLE_ANGLE_CODE && !control_reply))
    {
        ++feedback->ignored_frames;
        return LK_MG_FEEDBACK_IGNORED;
    }

    // 瓴控 CAN V2.36：查询和应答共用标识符与命令字，零负载时无法区分。
    uint8_t payload = 0U;
    for (size_t i = 1; i < LK_MG_FRAME_SIZE; ++i)
        payload |= data[i];
    if (passive && payload == 0U)
    {
        ++feedback->ambiguous_frames;
        return LK_MG_FEEDBACK_AMBIGUOUS;
    }

    // 两种状态分别保存，避免稀疏应答中的旧字段被当成同一次采样。
    if (data[0] == LK_MG_STATUS1_CODE)
    {
        feedback->status1 = (LKMGStatus1){
            .frames = feedback->status1.frames + 1U,
            .timestamp_ms = timestamp_ms,
            .temperature_c = (int8_t)data[1],
            .bus_voltage_cv = ReadLE16(&data[2]),
            .bus_current_ca = (int16_t)ReadLE16(&data[4]),
            .motor_state = protocol_version == 240u ? data[6] >> 4 : data[6],
            .fault_flags = protocol_version == 240u ?
                ((uint16_t)(data[6] & 0x0fu) << 8) | data[7] : data[7],
        };
        return LK_MG_FEEDBACK_STATUS1;
    }

    if (data[0] == LK_MG_ENCODER_CODE)
    {
        if (protocol_version == 240u)
        {
            if (data[1] > 1u || data[2] != 0u || data[3] != 0u)
            {
                ++feedback->ignored_frames;
                return LK_MG_FEEDBACK_IGNORED;
            }
            feedback->encoder = (LKMGEncoder){
                .frames = feedback->encoder.frames + 1u,
                .timestamp_ms = timestamp_ms,
                .module_value = (uint32_t)data[4] | ((uint32_t)data[5] << 8) |
                                ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 24),
                .selector = data[1],
            };
            return LK_MG_FEEDBACK_ENCODER;
        }
        feedback->encoder = (LKMGEncoder){
            .frames = feedback->encoder.frames + 1u,
            .timestamp_ms = timestamp_ms,
            .position_raw = ReadLE16(data + 2),
            .encoder_raw = ReadLE16(data + 4),
            .offset_raw = ReadLE16(data + 6),
        };
        return LK_MG_FEEDBACK_ENCODER;
    }
    if (data[0] == LK_MG_MULTI_ANGLE_CODE)
    {
        int64_t angle = 0;
        for (unsigned i = 0; i < 7; ++i)
            angle |= (int64_t)data[i + 1u] << (8u * i);
        if (data[7] & 0x80u)
            angle -= INT64_C(1) << 56;
        feedback->multi_angle = (LKMGMultiAngle){
            .frames = feedback->multi_angle.frames + 1u,
            .timestamp_ms = timestamp_ms,
            .angle_centideg = angle,
        };
        return LK_MG_FEEDBACK_MULTI_ANGLE;
    }
    if (data[0] == LK_MG_SINGLE_ANGLE_CODE)
    {
        feedback->single_angle = (LKMGSingleAngle){
            .frames = feedback->single_angle.frames + 1u,
            .timestamp_ms = timestamp_ms,
            .angle_centideg = (uint32_t)data[4] | ((uint32_t)data[5] << 8) |
                             ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 24),
        };
        return LK_MG_FEEDBACK_SINGLE_ANGLE;
    }

    feedback->status2 = (LKMGStatus2){
        .frames = feedback->status2.frames + 1U,
        .timestamp_ms = timestamp_ms,
        .temperature_c = (int8_t)data[1],
        .torque_current_raw = (int16_t)ReadLE16(&data[2]),
        .speed_deg_s = (int16_t)ReadLE16(&data[4]),
        .encoder_raw = ReadLE16(&data[6]),
    };
    return LK_MG_FEEDBACK_STATUS2;
}

LKMGFeedbackResult LKMGFeedbackDecode(LKMGFeedback *feedback, const uint8_t *data,
                                      size_t length, uint32_t timestamp_ms)
{
    return Decode(feedback, data, length, timestamp_ms, 236u, true);
}

/**
 * @brief 供明确版本的单主控链路解析V236/V240反馈。
 * @note 主动控制回包和零物理量合法，不使用旧被动零载荷歧义规则；实际两编码器映射仍未知。
 */
LKMGFeedbackResult LKMGFeedbackDecodeVersion(LKMGFeedback *feedback, const uint8_t *data,
                                             size_t length, uint32_t timestamp_ms,
                                             uint16_t protocol_version)
{
    return Decode(feedback, data, length, timestamp_ms, protocol_version, false);
}

static void ReceiveStatus(CANInstance *can)
{
    LKMGFeedback *status = can->id;
    const uint32_t now = HAL_GetTick();
    const LKMGFeedbackResult result = LKMGFeedbackDecode(status, can->rx_buff, can->rx_len, now);
    if (result == LK_MG_FEEDBACK_IGNORED || result == LK_MG_FEEDBACK_AMBIGUOUS)
        return;

    MotorFeedback feedback = {.timestamp_ms = now};
    if (result == LK_MG_FEEDBACK_STATUS1)
    {
        feedback.valid = MOTOR_VALID_TEMPERATURE | MOTOR_VALID_CURRENT | MOTOR_VALID_FAULT;
        feedback.temperature_c = status->status1.temperature_c;
        feedback.current_a = status->status1.bus_current_ca * 0.01f;
        feedback.current_kind = MOTOR_CURRENT_BUS;
        feedback.fault_code = status->status1.fault_flags;
    }
    else if (result == LK_MG_FEEDBACK_STATUS2)
    {
        feedback.valid = MOTOR_VALID_TEMPERATURE | MOTOR_VALID_CURRENT | MOTOR_VALID_VELOCITY;
        feedback.temperature_c = status->status2.temperature_c;
        feedback.current_a = status->status2.torque_current_raw * (66.0f / 4096.0f);
        feedback.current_kind = MOTOR_CURRENT_TORQUE;
        feedback.velocity_rad_s = status->status2.speed_deg_s * 0.01745329252f;
    }
#if MC02_MG_OUTPUT_ENCODER_CONFIRMED && MC02_MG_ENCODER_COUNTS > 0
    else if (result == LK_MG_FEEDBACK_ENCODER &&
             status->encoder.position_raw < MC02_MG_ENCODER_COUNTS)
    {
        feedback.valid = MOTOR_VALID_POSITION;
        feedback.position_rad = status->encoder.position_raw * (6.28318530718f / MC02_MG_ENCODER_COUNTS);
    }
#endif
#if MC02_MG_ANGLE_FEEDBACK_CONFIRMED
    else if (result == LK_MG_FEEDBACK_MULTI_ANGLE || result == LK_MG_FEEDBACK_SINGLE_ANGLE)
    {
        feedback.valid = MOTOR_VALID_POSITION;
        const float centideg = result == LK_MG_FEEDBACK_MULTI_ANGLE ?
            (float)status->multi_angle.angle_centideg : (float)status->single_angle.angle_centideg;
        feedback.position_rad = centideg * 0.0001745329252f;
    }
#endif
    memcpy(feedback.raw, can->rx_buff, sizeof(feedback.raw));
    MotorManagerPublish(2, can->rx_id, &feedback);
}

/**
 * @brief 保留旧显式V236被动过滤器登记接口。
 * @note 当前MotorFeedbackInit已使用MGInit(output_enabled=false)作版本化只收，不退回旧接口猜版本。
 */
bool LKMGFeedbackRegister(LKMGFeedback *feedback, FDCAN_HandleTypeDef *can_handle,
                          uint32_t device_id)
{
    if (device_id == 0U || device_id > LK_MG_MAX_DEVICE_ID)
        return false;

    *feedback = (LKMGFeedback){0};
    CAN_Init_Config_s config = {
        .can_handle = can_handle,
        .rx_id = LK_MG_CAN_BASE_ID + device_id,
        .can_module_callback = ReceiveStatus,
        .id = feedback,
    };
    return CANRegister(&config) != NULL;
}
