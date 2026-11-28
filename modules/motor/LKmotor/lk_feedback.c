#include "lk_feedback.h"

enum
{
    LK_MG_CAN_BASE_ID = 0x140,
    LK_MG_MAX_DEVICE_ID = 32,
    LK_MG_FRAME_SIZE = 8,
    LK_MG_STATUS1_CODE = 0x9A,
    LK_MG_STATUS2_CODE = 0x9C,
};

static uint16_t ReadLE16(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

LKMGFeedbackResult LKMGFeedbackDecode(LKMGFeedback *feedback, const uint8_t *data,
                                      size_t length, uint32_t timestamp_ms)
{
    if (length != LK_MG_FRAME_SIZE ||
        (data[0] != LK_MG_STATUS1_CODE && data[0] != LK_MG_STATUS2_CODE))
    {
        ++feedback->ignored_frames;
        return LK_MG_FEEDBACK_IGNORED;
    }

    // 瓴控 CAN V2.36：查询和应答共用标识符与命令字，零负载时无法区分。
    uint8_t payload = 0U;
    for (size_t i = 1; i < LK_MG_FRAME_SIZE; ++i)
        payload |= data[i];
    if (payload == 0U)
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
            .bus_voltage_cv = (int16_t)ReadLE16(&data[2]),
            .bus_current_ca = (int16_t)ReadLE16(&data[4]),
            .motor_state = data[6],
            .fault_flags = data[7],
        };
        return LK_MG_FEEDBACK_STATUS1;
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

static void ReceiveStatus(CANInstance *can)
{
    LKMGFeedbackDecode(can->id, can->rx_buff, can->rx_len, HAL_GetTick());
}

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
