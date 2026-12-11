/**
 * @file test_lk_feedback.c
 * @brief MG旧被动与版本化反馈字段的离线回归。
 * @details
 * 由tests/run_offline_tests.py选择编译执行，合成物理参数只在fixtures/；通过不代表实车已验收。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include "lk_feedback.h"
#include "motor_manager.h"
#include "../config/motor_config.h"

#include <assert.h>
#include <math.h>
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
    mc02_motors[MOTOR_LOADER] = (MotorDeviceStatus){
        .type = MOTOR_MG4005, .device_id = 32, .feedback_id = 0x160,
        .bus = 2, .configured = true, .isolated = true,
    };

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
    MotorDeviceStatus motor = MotorManagerRead(MOTOR_LOADER, 12u, 20u);
    assert(motor.online && motor.isolated && motor.feedback.fault_code == 0x80u);
    assert(fabsf(motor.feedback.current_a + 0.6f) < 0.00001f);
    assert(motor.feedback.temperature_c == -5.0f);
    assert(!(motor.feedback.valid & (MOTOR_VALID_POSITION | MOTOR_VALID_VELOCITY)));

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

    clock_ms = 30u;
    receiver.rx_len = sizeof(status2);
    memcpy(receiver.rx_buff, status2, sizeof(status2));
    receiver.can_module_callback(&receiver);
    motor = MotorManagerRead(MOTOR_LOADER, 30u, 20u);
    assert(motor.feedback.valid == (MOTOR_VALID_CURRENT | MOTOR_VALID_VELOCITY | MOTOR_VALID_TEMPERATURE));
    assert(fabsf(motor.feedback.current_a + 342.0f * (66.0f / 4096.0f)) < 0.00001f);
    assert(fabsf(motor.feedback.velocity_rad_s - 17.45329252f) < 0.00001f);

    const uint8_t encoder[] = {0x90, 0, 0x23, 0x01, 0x56, 0x04, 0x33, 0x03};
    memcpy(receiver.rx_buff, encoder, sizeof(encoder));
    clock_ms = 31u;
    receiver.can_module_callback(&receiver);
    assert(feedback.encoder.frames == 1u && feedback.encoder.timestamp_ms == 31u);
    assert(feedback.encoder.position_raw == 0x123u && feedback.encoder.encoder_raw == 0x456u);
    assert(feedback.encoder.offset_raw == 0x333u && !feedback.dual_encoder_valid);
    motor = MotorManagerRead(MOTOR_LOADER, 31u, 20u);
#if MC02_MG_OUTPUT_ENCODER_CONFIRMED && MC02_MG_ENCODER_COUNTS > 0
    assert(motor.feedback.valid == MOTOR_VALID_POSITION);
    assert(fabsf(motor.feedback.position_rad - 0x123u * (6.28318530718f / MC02_MG_ENCODER_COUNTS)) < 0.00001f);
#else
    assert(motor.feedback.valid == 0u);
#endif
    assert(memcmp(motor.feedback.raw, encoder, sizeof(encoder)) == 0);

    const uint8_t multi[] = {0x92, 0xc0, 0x1d, 0xfe, 0xff, 0xff, 0xff, 0xff};
    memcpy(receiver.rx_buff, multi, sizeof(multi));
    clock_ms = 32u;
    receiver.can_module_callback(&receiver);
    assert(feedback.multi_angle.angle_centideg == -123456 && feedback.multi_angle.timestamp_ms == 32u);
    motor = MotorManagerRead(MOTOR_LOADER, 32u, 20u);
#if MC02_MG_ANGLE_FEEDBACK_CONFIRMED
    assert(motor.feedback.valid == MOTOR_VALID_POSITION);
    assert(fabsf(motor.feedback.position_rad - (-123456.0f * 0.0001745329252f)) < 0.00001f);
#else
    assert(motor.feedback.valid == 0u);
#endif
    const uint8_t min_angle[] = {0x92, 0, 0, 0, 0, 0, 0, 0x80};
    const uint8_t max_angle[] = {0x92, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x7f};
    assert(LKMGFeedbackDecode(&feedback, min_angle, 8u, 33u) == LK_MG_FEEDBACK_MULTI_ANGLE);
    assert(feedback.multi_angle.angle_centideg == -(INT64_C(1) << 55));
    assert(LKMGFeedbackDecode(&feedback, max_angle, 8u, 34u) == LK_MG_FEEDBACK_MULTI_ANGLE);
    assert(feedback.multi_angle.angle_centideg == (INT64_C(1) << 55) - 1);

    const uint8_t single[] = {0x94, 0, 0, 0, 0x78, 0x56, 0x34, 0x12};
    memcpy(receiver.rx_buff, single, sizeof(single));
    clock_ms = 35u;
    receiver.can_module_callback(&receiver);
    assert(feedback.single_angle.angle_centideg == 0x12345678u);
    motor = MotorManagerRead(MOTOR_LOADER, 35u, 20u);
#if MC02_MG_ANGLE_FEEDBACK_CONFIRMED
    assert(motor.feedback.valid == MOTOR_VALID_POSITION);
    assert(fabsf(motor.feedback.position_rad - ((float)0x12345678u * 0.0001745329252f)) < 0.00001f);
#else
    assert(motor.feedback.valid == 0u);
#endif
    const uint8_t encoder_request[8] = {0x90};
    const uint8_t multi_request[8] = {0x92};
    const uint8_t single_request[8] = {0x94};
    assert(LKMGFeedbackDecode(&feedback, encoder_request, 8u, 36u) == LK_MG_FEEDBACK_AMBIGUOUS);
    assert(LKMGFeedbackDecode(&feedback, multi_request, 8u, 36u) == LK_MG_FEEDBACK_AMBIGUOUS);
    assert(LKMGFeedbackDecode(&feedback, single_request, 8u, 36u) == LK_MG_FEEDBACK_AMBIGUOUS);
    assert(feedback.ambiguous_frames == 5u && !feedback.dual_encoder_valid);
    assert(feedback.encoder.frames == 1u && feedback.single_angle.timestamp_ms == 35u);
    motor = MotorManagerRead(MOTOR_LOADER, 55u, 20u);
    assert(!motor.online && motor.feedback.valid == 0u && motor.isolated);

    puts("LK MG passive CAN status diagnostics passed");
    return 0;
}
