/**
 * @file lk_feedback.h
 * @brief MG状态、电机角度及原始模组值的版本化数据结构。
 * @details
 * 速度为电机侧deg/s；0x92为S56电机侧0.01deg，0x90字段随版本变化，不冒充两物理传感器。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#ifndef LK_FEEDBACK_H
#define LK_FEEDBACK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bsp_can.h"

typedef struct
{
    uint32_t frames;
    uint32_t timestamp_ms;
    int8_t temperature_c;
    uint16_t bus_voltage_cv; // 0.01 V/LSB
    int16_t bus_current_ca; // 0.01 A/LSB
    uint8_t motor_state;
    uint16_t fault_flags; // V2.36: 8 bits; V2.40: 12 bits.
} LKMGStatus1;

typedef struct
{
    uint32_t frames;
    uint32_t timestamp_ms;
    int8_t temperature_c;
    int16_t torque_current_raw; // Current scale depends on the actual driver/firmware.
    int16_t speed_deg_s; // 电机侧机械deg/s，不能按RPM解释。
    uint16_t encoder_raw; // 位宽随型号和固件变化，保留原始读数
} LKMGStatus2;

typedef struct
{
    uint32_t frames;
    uint32_t timestamp_ms;
    uint16_t position_raw;
    uint16_t encoder_raw;
    uint16_t offset_raw;
    uint32_t module_value; // V2.40 0x90 U32; device-dependent raw units.
    uint8_t selector; // V2.40: 0 corrected module value, 1 raw module value.
} LKMGEncoder;

typedef struct
{
    uint32_t frames;
    uint32_t timestamp_ms;
    int64_t angle_centideg; // 0x92电机侧S56，按bit55符号扩展；单位0.01deg。
} LKMGMultiAngle;

typedef struct
{
    uint32_t frames;
    uint32_t timestamp_ms;
    uint32_t angle_centideg; // 0x94, range depends on configured reduction ratio.
} LKMGSingleAngle;

typedef struct
{
    LKMGStatus1 status1;
    LKMGStatus2 status2;
    LKMGEncoder encoder;
    LKMGMultiAngle multi_angle;
    LKMGSingleAngle single_angle;
    bool dual_encoder_valid; // 独立电机端/输出端实时CAN映射未确认，保持false。
    uint32_t ambiguous_frames;
    uint32_t ignored_frames;
} LKMGFeedback;

typedef enum
{
    LK_MG_FEEDBACK_IGNORED,
    LK_MG_FEEDBACK_AMBIGUOUS,
    LK_MG_FEEDBACK_STATUS1,
    LK_MG_FEEDBACK_STATUS2,
    LK_MG_FEEDBACK_ENCODER,
    LK_MG_FEEDBACK_MULTI_ANGLE,
    LK_MG_FEEDBACK_SINGLE_ANGLE,
} LKMGFeedbackResult;

// 传入已按设备 ID 过滤的经典 CAN 数据帧。接受样本时才更新时间戳。
LKMGFeedbackResult LKMGFeedbackDecode(LKMGFeedback *feedback, const uint8_t *data,
                                      size_t length, uint32_t timestamp_ms);

// 明确版本的单主控链路中零物理量回包合法；V236/V240的90、9A布局不兼容，必须显式选版。
LKMGFeedbackResult LKMGFeedbackDecodeVersion(LKMGFeedback *feedback, const uint8_t *data,
                                             size_t length, uint32_t timestamp_ms,
                                             uint16_t protocol_version);

// 只在初始化时调用一次。保留 feedback 存储直到 CAN 服务结束。
bool LKMGFeedbackRegister(LKMGFeedback *feedback, FDCAN_HandleTypeDef *can_handle,
                          uint32_t device_id);

#endif
