/**
 * @file referee_data.h
 * @brief 裁判业务快照、有效位和显式赛季布局接口。
 * @details
 * 数值附接收时间，应用读取时须检查各类有效位；长度/版本以官方资料核对。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#ifndef REFEREE_DATA_H
#define REFEREE_DATA_H

#include <stdbool.h>
#include <stdint.h>

// Decoded RMUC 2027 V1.0.0 fields. Wire offsets are read explicitly.
typedef struct
{
    uint32_t status_ms;
    uint32_t power_ms;
    uint32_t layout_errors;
    uint8_t robot_id;
    uint8_t robot_level;
    uint16_t current_hp;
    uint16_t maximum_hp;
    uint16_t cooling_per_second;
    uint16_t heat_limit;
    uint16_t chassis_power_limit_w;
    float bullet_speed_limit_m_s;
    uint16_t buffer_energy_j;
    uint16_t barrel_heat_17mm;
    uint16_t barrel_heat_42mm;
    uint8_t power_outputs; // bit 0 gimbal, bit 1 chassis, bit 2 shooter
    bool status_received;
    bool power_received;
    bool status_valid;
    bool power_valid;
} RefereeData;

// Called only after frame CRC validation. Unknown command IDs are ignored.
bool RefereeDataDecode(RefereeData *data, uint16_t command, const uint8_t *payload,
                       uint16_t length, uint32_t now_ms);
void RefereeDataCheckFreshness(RefereeData *data, uint32_t now_ms);

#endif
