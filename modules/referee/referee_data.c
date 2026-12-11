/**
 * @file referee_data.c
 * @brief 当前RMUC 2027 V1.0.0业务字段与时效解析。
 * @details
 * 按字节偏移解码0201/0202等已实现字段，不使用结构体强转假定布局。
 * 解析出的功率上限/能量不等于动态功率控制已完成，未知字段保留协议边界。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include "referee_data.h"
#include "../../config/communication_config.h"

#include <math.h>
#include <string.h>

static uint16_t ReadU16(const uint8_t *bytes)
{
    return (uint16_t)(bytes[0] | ((uint16_t)bytes[1] << 8));
}

bool RefereeDataDecode(RefereeData *data, uint16_t command, const uint8_t *payload,
                       uint16_t length, uint32_t now_ms)
{
    if (command == 0x0201u)
    {
        float speed;
        if (length != 17u)
        {
            ++data->layout_errors;
            data->status_received = false;
            data->status_valid = false;
            return false;
        }
        memcpy(&speed, payload + 12, sizeof(speed));
        if (!isfinite(speed) || speed < 0.0f)
        {
            ++data->layout_errors;
            data->status_received = false;
            data->status_valid = false;
            return false;
        }
        data->robot_id = payload[0];
        data->robot_level = payload[1];
        data->current_hp = ReadU16(payload + 2);
        data->maximum_hp = ReadU16(payload + 4);
        data->cooling_per_second = ReadU16(payload + 6);
        data->heat_limit = ReadU16(payload + 8);
        data->chassis_power_limit_w = ReadU16(payload + 10);
        data->bullet_speed_limit_m_s = speed;
        data->power_outputs = payload[16] & 0x07u;
        data->status_ms = now_ms;
        data->status_received = true;
        data->status_valid = true;
        return true;
    }
    if (command == 0x0202u)
    {
        if (length != 14u)
        {
            ++data->layout_errors;
            data->power_received = false;
            data->power_valid = false;
            return false;
        }
        // Bytes 0..7 are reserved in the 2027 protocol.
        data->buffer_energy_j = ReadU16(payload + 8);
        data->barrel_heat_17mm = ReadU16(payload + 10);
        data->barrel_heat_42mm = ReadU16(payload + 12);
        data->power_ms = now_ms;
        data->power_received = true;
        data->power_valid = true;
        return true;
    }
    return false;
}

void RefereeDataCheckFreshness(RefereeData *data, uint32_t now_ms)
{
    data->status_valid = data->status_received &&
        (uint32_t)(now_ms - data->status_ms) <= MC02_REFEREE_TIMEOUT_MS;
    data->power_valid = data->power_received &&
        (uint32_t)(now_ms - data->power_ms) <= MC02_REFEREE_TIMEOUT_MS;
}
