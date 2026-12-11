/**
 * @file dm_feedback.c
 * @brief J4310 8字节运动候选反馈与寄存器回包歧义解析。
 * @details
 * 无硬件副作用的纯解码；按MST_ID和ID低4位验证，原始量/温度/状态可独立于物理量程使用。
 * 手册ID描述存在低8位/低4位差异，保留歧义统计，不凭单个低位字段宣称来源唯一。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include "dm_feedback.h"

#include <math.h>

static float DecodeSymmetric(uint16_t raw, float full_scale, float limit)
{
    return (2.0f * (float)raw / full_scale - 1.0f) * limit;
}

/**
 * @brief 按J4310 16/12/12运动回包解析原始值和可确认的SI值。
 * @note D0高4位状态/低4位节点，D1..2 P16；D3与D4高4位V12；D4低4位与D5 T12；D6 MOS/D7绕组温度U8°C。
 * 字段高位在前，状态0失能/1使能/其他故障；量程未知保留原始量，寄存器形状单独计歧义。
 */
DmFeedbackResult DmFeedbackDecode(const DmFeedbackConfig *config, uint32_t standard_id,
                                  const uint8_t *data, size_t size, DmFeedback *sample)
{
    if (!config || !sample || !data || size != DM_FEEDBACK_LENGTH ||
        config->master_id > 0x7FFU || standard_id != config->master_id || config->device_can_id > 0x7FFU ||
        (data[0] & 0xFU) != (config->device_can_id & 0xFU))
        return DM_FEEDBACK_REJECTED;

    // 寄存器应答共用 Master ID，使用完整设备 ID，部分状态帧也可能出现这些字节。
    const uint16_t reply_device_id = (uint16_t)data[0] | ((uint16_t)data[1] << 8);
    if (reply_device_id == config->device_can_id &&
        (data[2] == 0x33U || data[2] == 0x55U || data[2] == 0xAAU))
        return DM_FEEDBACK_AMBIGUOUS;

    const uint16_t position = ((uint16_t)data[1] << 8) | data[2];
    const uint16_t velocity = ((uint16_t)data[3] << 4) | (data[4] >> 4);
    const uint16_t torque = ((uint16_t)(data[4] & 0xFU) << 8) | data[5];
    *sample = (DmFeedback){
        .node_id = data[0] & 0xFU,
        .status = data[0] >> 4,
        .position_raw = position,
        .velocity_raw = velocity,
        .torque_raw = torque,
        .mos_temperature_c = data[6],
        .winding_temperature_c = data[7],
    };
    // 量程未确认时仍可用原始状态判断通信，避免把错误换算值当成实测值。
    if (isfinite(config->position_limit_rad) && config->position_limit_rad > 0.0f &&
        isfinite(config->velocity_limit_rad_s) && config->velocity_limit_rad_s > 0.0f &&
        isfinite(config->torque_limit_nm) && config->torque_limit_nm > 0.0f)
    {
        sample->position_rad = DecodeSymmetric(position, 65535.0f, config->position_limit_rad);
        sample->velocity_rad_s = DecodeSymmetric(velocity, 4095.0f, config->velocity_limit_rad_s);
        sample->torque_nm = DecodeSymmetric(torque, 4095.0f, config->torque_limit_nm);
        sample->scale_valid = true;
    }
    return DM_FEEDBACK_CANDIDATE;
}
