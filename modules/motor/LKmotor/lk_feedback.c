/**
 * @file lk_feedback.c
 * @brief MG4005E-i10 V2.36/V2.40 反馈帧字段解析实现。
 * @details
 * 字段依据：LK CAN 协议 V2.36 第 5~7、16~18 页；V2.40 第 4~7、13 页。
 * 0x9A 状态/故障位宽和 0x90 布局随版本变化，因此版本必须显式传入。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-15
 */
#include "lk_feedback.h"

#include <string.h>

enum
{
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

static uint32_t ReadLE32(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
}

/**
 * @brief 解析单帧并仅更新对应类别，保留其他类别的时间戳与旧数据。
 * @note V240 的 0x90 若选择器越界或保留字节非零视为无效帧；V236 保留原有宽松接收。
 */
LKMGFeedbackResult LKMGFeedbackDecodeVersion(LKMGFeedback *feedback, const uint8_t *data,
                                             size_t length, uint32_t timestamp_ms,
                                             uint16_t protocol_version)
{
    const bool control_reply = length == LK_MG_FRAME_SIZE &&
                               data[0] >= 0xA1u && data[0] <= 0xA8u;
    if ((protocol_version != 236u && protocol_version != 240u) ||
        length != LK_MG_FRAME_SIZE ||
        (data[0] != LK_MG_STATUS1_CODE && data[0] != LK_MG_STATUS2_CODE &&
         data[0] != LK_MG_ENCODER_CODE && data[0] != LK_MG_MULTI_ANGLE_CODE &&
         data[0] != LK_MG_SINGLE_ANGLE_CODE && !control_reply))
        return LK_MG_FEEDBACK_IGNORED;

    if (data[0] == LK_MG_STATUS1_CODE)
    {
        feedback->status1 = (LKMGStatus1){
            .frames = feedback->status1.frames + 1u,
            .timestamp_ms = timestamp_ms,
            .temperature_c = (int8_t)data[1],
            .bus_voltage_cv = ReadLE16(data + 2),
            .bus_current_ca = (int16_t)ReadLE16(data + 4),
            .motor_state = protocol_version == 240u ? (uint8_t)(data[6] >> 4) : data[6],
            .fault_flags = protocol_version == 240u ?
                (uint16_t)(((uint16_t)(data[6] & 0x0fu) << 8) | data[7]) : data[7],
        };
        return LK_MG_FEEDBACK_STATUS1;
    }

    if (data[0] == LK_MG_ENCODER_CODE)
    {
        if (protocol_version == 240u)
        {
            if (data[1] > 1u || data[2] != 0u || data[3] != 0u)
                return LK_MG_FEEDBACK_IGNORED;
            feedback->encoder = (LKMGEncoder){
                .frames = feedback->encoder.frames + 1u,
                .timestamp_ms = timestamp_ms,
                .module_value = ReadLE32(data + 4),
                .selector = data[1],
            };
        }
        else
        {
            feedback->encoder = (LKMGEncoder){
                .frames = feedback->encoder.frames + 1u,
                .timestamp_ms = timestamp_ms,
                .position_raw = ReadLE16(data + 2),
                .encoder_raw = ReadLE16(data + 4),
                .offset_raw = ReadLE16(data + 6),
            };
        }
        return LK_MG_FEEDBACK_ENCODER;
    }

    if (data[0] == LK_MG_MULTI_ANGLE_CODE)
    {
        int64_t angle = 0;
        for (unsigned i = 0; i < 7u; ++i)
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
            .angle_centideg = ReadLE32(data + 4),
        };
        return LK_MG_FEEDBACK_SINGLE_ANGLE;
    }

    feedback->status2 = (LKMGStatus2){
        .frames = feedback->status2.frames + 1u,
        .timestamp_ms = timestamp_ms,
        .temperature_c = (int8_t)data[1],
        .torque_current_raw = (int16_t)ReadLE16(data + 2),
        .speed_deg_s = (int16_t)ReadLE16(data + 4),
        .encoder_pos_raw = ReadLE16(data + 6),
    };
    return LK_MG_FEEDBACK_STATUS2;
}
