#include "dm_feedback.h"

#include <math.h>

static float DecodeSymmetric(uint16_t raw, float full_scale, float limit)
{
    return (2.0f * (float)raw / full_scale - 1.0f) * limit;
}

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
