#include "lk_feedback.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint32_t clock_ms;
static CANInstance receiver;

uint32_t HAL_GetTick(void)
{
    return clock_ms;
}

CANInstance *CANRegister(CAN_Init_Config_s *config)
{
    assert(config->tx_id == 0U);
    receiver.can_handle = config->can_handle;
    receiver.rx_id = config->rx_id;
    receiver.can_module_callback = config->can_module_callback;
    receiver.id = config->id;
    return &receiver;
}

int main(void)
{
    FDCAN_HandleTypeDef bus = {0};
    LKMGFeedback feedback = {0};
    assert(!LKMGFeedbackRegister(&feedback, &bus, 0));
    assert(!LKMGFeedbackRegister(&feedback, &bus, 33));
    assert(!LKMGFeedbackRegister(&feedback, &bus, 257));
    assert(receiver.can_module_callback == NULL);
    assert(LKMGFeedbackRegister(&feedback, &bus, 32));
    assert(receiver.can_handle == &bus && receiver.rx_id == 0x160U);

    const uint8_t status1[] = {0x9A, 0xFB, 0x60, 0x09, 0xC4, 0xFF, 0x10, 0x80};
    receiver.rx_len = sizeof(status1);
    memcpy(receiver.rx_buff, status1, sizeof(status1));
    clock_ms = 12;
    receiver.can_module_callback(&receiver);
    assert(feedback.status1.frames == 1U && feedback.status1.timestamp_ms == 12U);
    assert(feedback.status1.temperature_c == -5 && feedback.status1.bus_voltage_cv == 2400);
    assert(feedback.status1.bus_current_ca == -60 && feedback.status1.motor_state == 0x10);
    assert(feedback.status1.fault_flags == 0x80);
    assert(feedback.status2.frames == 0U);

    const uint8_t status2[] = {0x9C, 42, 0xAA, 0xFE, 0xE8, 0x03, 0x21, 0xC3};
    assert(LKMGFeedbackDecode(&feedback, status2, sizeof(status2), 20) == LK_MG_FEEDBACK_STATUS2);
    assert(feedback.status2.frames == 1U && feedback.status2.timestamp_ms == 20U);
    assert(feedback.status2.temperature_c == 42 && feedback.status2.torque_current_raw == -342);
    assert(feedback.status2.speed_deg_s == 1000 && feedback.status2.encoder_raw == 0xC321U);

    const uint8_t request1[8] = {0x9A};
    const uint8_t request2[8] = {0x9C};
    const uint8_t another_type[8] = {0x9B, 24};
    assert(LKMGFeedbackDecode(&feedback, request1, sizeof(request1), 21) == LK_MG_FEEDBACK_AMBIGUOUS);
    assert(LKMGFeedbackDecode(&feedback, request2, sizeof(request2), 22) == LK_MG_FEEDBACK_AMBIGUOUS);
    assert(LKMGFeedbackDecode(&feedback, another_type, sizeof(another_type), 23) == LK_MG_FEEDBACK_IGNORED);
    assert(LKMGFeedbackDecode(&feedback, status2, sizeof(status2) - 1U, 24) == LK_MG_FEEDBACK_IGNORED);
    assert(feedback.ambiguous_frames == 2U && feedback.ignored_frames == 2U);
    assert(feedback.status1.frames == 1U && feedback.status1.timestamp_ms == 12U);
    assert(feedback.status2.frames == 1U && feedback.status2.timestamp_ms == 20U);

    puts("LK MG passive CAN status diagnostics passed");
    return 0;
}
