/**
 * @file lk_feedback.h
 * @brief MG4005E-i10 CAN V2.36/V2.40 反馈帧解析。
 * @details
 * 只按显式协议版本解析 8 字节应答，不做被动猜测：
 * - 0x9A：温度、母线电压/电流、电机状态和故障字。
 * - 0x9C 及 A1..A8 控制回复：温度、Iq、电机侧速度(°/s)、编码器位置字段。
 * - 0x90：V2.36 为三个 14bit 字段；V2.40 为选择器 + U32 模组编码器原始值。
 * - 0x92：电机侧多圈角度 S56，0.01°/LSB。
 * - 0x94：单圈角度 U32，0.01°/LSB，范围 0..36000*R-1。
 * 0x90/0x94 保留原始字段供只读诊断；0x92/R 才是当前确认可用的输出轴角度来源，
 * 不把任何字段解释为独立电机端/输出端实时双编码器读数。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-15
 */
#ifndef LK_FEEDBACK_H
#define LK_FEEDBACK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct
{
    uint32_t frames;
    uint32_t timestamp_ms;
    int8_t temperature_c;
    uint16_t bus_voltage_cv; // 0.01 V/LSB
    int16_t bus_current_ca;  // 0.01 A/LSB
    uint8_t motor_state;     // V236: 0x00开启/0x10关闭；V240: 0..4枚举
    uint16_t fault_flags;    // V236: 8位；V240: 12位
} LKMGStatus1;

typedef struct
{
    uint32_t frames;
    uint32_t timestamp_ms;
    int8_t temperature_c;
    int16_t torque_current_raw; // Iq 原始 LSB，安培比例由实机 0x00A4 或资料确认
    int16_t speed_deg_s;        // 电机侧机械角速度，1°/s/LSB，不是 RPM
    uint16_t encoder_pos_raw;   // 0x9C 编码器位置字段，经固件归一化/修正，位宽无统一承诺
} LKMGStatus2;

typedef struct
{
    uint32_t frames;
    uint32_t timestamp_ms;
    uint16_t position_raw; // V2.36：原始位置减零偏后的 14bit 值
    uint16_t encoder_raw;  // V2.36：14bit 原始位置
    uint16_t offset_raw;   // V2.36：14bit 零偏
    uint32_t module_value; // V2.40：模组编码器 U32 原始值，无通用物理单位
    uint8_t selector;      // V2.40：0 修正值，1 原始值
} LKMGEncoder;

typedef struct
{
    uint32_t frames;
    uint32_t timestamp_ms;
    int64_t angle_centideg; // 0x92 电机侧 S56 多圈角，0.01°/LSB
} LKMGMultiAngle;

typedef struct
{
    uint32_t frames;
    uint32_t timestamp_ms;
    uint32_t angle_centideg; // 0x94 单圈角，0.01°/LSB，范围与减速比有关
} LKMGSingleAngle;

typedef struct
{
    LKMGStatus1 status1;
    LKMGStatus2 status2;
    LKMGEncoder encoder;
    LKMGMultiAngle multi_angle;
    LKMGSingleAngle single_angle;
} LKMGFeedback;

typedef enum
{
    LK_MG_FEEDBACK_IGNORED,
    LK_MG_FEEDBACK_STATUS1,
    LK_MG_FEEDBACK_STATUS2,
    LK_MG_FEEDBACK_ENCODER,
    LK_MG_FEEDBACK_MULTI_ANGLE,
    LK_MG_FEEDBACK_SINGLE_ANGLE,
} LKMGFeedbackResult;

/**
 * @brief 按显式协议版本解析一帧 8 字节 MG 反馈。
 * @param feedback 累计反馈结构，仅在接受帧时更新对应字段和帧计数。
 * @param data 8 字节应答数据，调用方已按反馈 ID 过滤。
 * @param protocol_version 必须为 236 或 240；其他值返回 IGNORED。
 * @note 0x92 按 bit55 符号扩展为 int64；A1..A8 控制回复按状态 2 解码。
 */
LKMGFeedbackResult LKMGFeedbackDecodeVersion(LKMGFeedback *feedback, const uint8_t *data,
                                             size_t length, uint32_t timestamp_ms,
                                             uint16_t protocol_version);

#endif
