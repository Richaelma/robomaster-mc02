/**
 * @file dm_feedback.h
 * @brief J4310候选反馈的原始量、量程配置和解码结果。
 * @details
 * 16/12/12位数据按实机协议对称量程映射到rad、rad/s、N·m；scale_valid为换算有效性。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#ifndef DM_FEEDBACK_H
#define DM_FEEDBACK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { DM_FEEDBACK_LENGTH = 8 };

typedef struct
{
    uint16_t master_id;
    uint16_t device_can_id;
    float position_limit_rad;
    float velocity_limit_rad_s;
    float torque_limit_nm;
} DmFeedbackConfig;

typedef struct
{
    uint8_t node_id; // 反馈首字节中的设备 ID 低 4 位
    uint8_t status;
    uint16_t position_raw;
    uint16_t velocity_raw;
    uint16_t torque_raw;
    bool scale_valid;
    float position_rad;
    float velocity_rad_s;
    float torque_nm;
    uint8_t mos_temperature_c;
    uint8_t winding_temperature_c;
} DmFeedback;

typedef enum
{
    DM_FEEDBACK_REJECTED,
    DM_FEEDBACK_AMBIGUOUS,
    DM_FEEDBACK_CANDIDATE,
} DmFeedbackResult;

/* 调用方提供经典 CAN 标准数据帧。只有候选帧会更新样本，共享总线上的候选帧仍需核实来源。
 * 量程均为有效正数时才填写物理值。否则 scale_valid 为 false，仅使用原始值、状态和温度。 */
DmFeedbackResult DmFeedbackDecode(const DmFeedbackConfig *config, uint32_t standard_id,
                                  const uint8_t *data, size_t size, DmFeedback *sample);

#endif
