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
    int16_t bus_voltage_cv; // 0.01 V/LSB
    int16_t bus_current_ca; // 0.01 A/LSB
    uint8_t motor_state;
    uint8_t fault_flags;
} LKMGStatus1;

typedef struct
{
    uint32_t frames;
    uint32_t timestamp_ms;
    int8_t temperature_c;
    int16_t torque_current_raw; // MG: (66/4096) A/LSB
    int16_t speed_deg_s;
    uint16_t encoder_raw; // 位宽随型号和固件变化，保留原始读数
} LKMGStatus2;

typedef struct
{
    uint32_t frames;
    uint32_t timestamp_ms;
    uint16_t position_raw;
    uint16_t encoder_raw;
    uint16_t offset_raw;
} LKMGEncoder;

typedef struct
{
    uint32_t frames;
    uint32_t timestamp_ms;
    int64_t angle_centideg; // Sign-extended 56-bit motor angle from 0x92.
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
    bool dual_encoder_valid; // Independent motor/output encoder mapping remains unverified.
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

// 只在初始化时调用一次。保留 feedback 存储直到 CAN 服务结束。
bool LKMGFeedbackRegister(LKMGFeedback *feedback, FDCAN_HandleTypeDef *can_handle,
                          uint32_t device_id);

#endif
