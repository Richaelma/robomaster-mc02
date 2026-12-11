/**
 * @file dm_feedback_test.c
 * @brief J4310纯反馈字段、量程和寄存器歧义回归。
 * @details
 * 由tests/run_offline_tests.py选择编译执行，合成物理参数只在fixtures/；通过不代表实车已验收。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include "dm_feedback.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static void ExpectNear(float actual, float expected)
{
    assert(fabsf(actual - expected) < 0.0001f);
}

int main(void)
{
    const DmFeedbackConfig config = {
        .master_id = 0x6A1U,
        .device_can_id = 9U,
        .position_limit_rad = 12.5f,
        .velocity_limit_rad_s = 30.0f,
        .torque_limit_nm = 10.0f,
    };
    const uint8_t minimum[] = {0x09U, 0U, 0U, 0U, 0U, 0U, 24U, 25U};
    const uint8_t maximum[] = {0xD9U, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 41U, 61U};
    const uint8_t mixed[] = {0x19U, 0x80U, 0U, 0x7DU, 0x0AU, 0xBCU, 35U, 42U};
    DmFeedback sample = {0};

    assert(DmFeedbackDecode(&config, config.master_id, minimum, sizeof(minimum), &sample) == DM_FEEDBACK_CANDIDATE);
    assert(sample.scale_valid);
    assert(sample.node_id == config.device_can_id && sample.status == 0U);
    assert(sample.position_raw == 0U && sample.velocity_raw == 0U && sample.torque_raw == 0U);
    ExpectNear(sample.position_rad, -12.5f);
    ExpectNear(sample.velocity_rad_s, -30.0f);
    ExpectNear(sample.torque_nm, -10.0f);
    assert(sample.mos_temperature_c == 24U && sample.winding_temperature_c == 25U);

    assert(DmFeedbackDecode(&config, config.master_id, maximum, sizeof(maximum), &sample) == DM_FEEDBACK_CANDIDATE);
    assert(sample.node_id == config.device_can_id && sample.status == 0xDU);
    assert(sample.position_raw == 0xFFFFU && sample.velocity_raw == 0xFFFU && sample.torque_raw == 0xFFFU);
    ExpectNear(sample.position_rad, 12.5f);
    ExpectNear(sample.velocity_rad_s, 30.0f);
    ExpectNear(sample.torque_nm, 10.0f);
    assert(sample.mos_temperature_c == 41U && sample.winding_temperature_c == 61U);

    assert(DmFeedbackDecode(&config, config.master_id, mixed, sizeof(mixed), &sample) == DM_FEEDBACK_CANDIDATE);
    assert(sample.status == 1U && sample.scale_valid);
    assert(sample.position_raw == 32768U && sample.velocity_raw == 2000U && sample.torque_raw == 0xABCU);
    ExpectNear(sample.position_rad, 0.00019074f);
    ExpectNear(sample.velocity_rad_s, -0.69597070f);
    ExpectNear(sample.torque_nm, 3.42124542f);
    assert(sample.mos_temperature_c == 35U && sample.winding_temperature_c == 42U);

    assert(DmFeedbackDecode(&config, config.master_id + 1U, minimum, sizeof(minimum), &sample) == DM_FEEDBACK_REJECTED);
    assert(DmFeedbackDecode(&config, config.master_id, minimum, sizeof(minimum) - 1U, &sample) == DM_FEEDBACK_REJECTED);
    assert(DmFeedbackDecode(&config, config.master_id, minimum, sizeof(minimum) + 1U, &sample) == DM_FEEDBACK_REJECTED);
    assert(DmFeedbackDecode(&config, config.master_id, NULL, sizeof(minimum), &sample) == DM_FEEDBACK_REJECTED);

    DmFeedbackConfig invalid = config;
    invalid.device_can_id = 1U;
    assert(DmFeedbackDecode(&invalid, config.master_id, minimum, sizeof(minimum), &sample) == DM_FEEDBACK_REJECTED);
    invalid.device_can_id = 0x809U;
    assert(DmFeedbackDecode(&invalid, config.master_id, minimum, sizeof(minimum), &sample) == DM_FEEDBACK_REJECTED);
    // Saved J4310 capture contains this register-read response, not a status sample.
    const uint8_t register_read[] = {1U, 0U, 0x33U, 2U, 0U, 0U, 0xC8U, 0x42U};
    const uint8_t register_write[] = {1U, 0U, 0x55U, 2U, 0U, 0U, 0xC8U, 0x42U};
    const DmFeedbackConfig captured_register_config = {0U, 1U, 12.5f, 30.0f, 10.0f};
    assert(DmFeedbackDecode(&captured_register_config, 0U, register_read, sizeof(register_read), &sample) == DM_FEEDBACK_AMBIGUOUS);
    assert(DmFeedbackDecode(&captured_register_config, 0U, register_write, sizeof(register_write), &sample) == DM_FEEDBACK_AMBIGUOUS);
    assert(sample.status == 1U && sample.position_raw == 32768U);

    const DmFeedbackConfig raw_only = {.master_id = config.master_id, .device_can_id = 0x109U};
    const uint8_t high_id_reply[] = {0x09U, 0x01U, 0x33U, 0x07U, 0U, 0U, 0U, 0U};
    assert(DmFeedbackDecode(&raw_only, config.master_id, high_id_reply, sizeof(high_id_reply), &sample) == DM_FEEDBACK_AMBIGUOUS);
    assert(sample.status == 1U && sample.position_raw == 32768U);
    assert(DmFeedbackDecode(&raw_only, config.master_id, mixed, sizeof(mixed), &sample) == DM_FEEDBACK_CANDIDATE);
    assert(!sample.scale_valid && sample.status == 1U && sample.mos_temperature_c == 35U);
    assert(sample.position_raw == 32768U && sample.velocity_raw == 2000U && sample.torque_raw == 0xABCU);
    assert(sample.position_rad == 0.0f && sample.velocity_rad_s == 0.0f && sample.torque_nm == 0.0f);

    invalid = config;
    invalid.velocity_limit_rad_s = NAN;
    assert(DmFeedbackDecode(&invalid, config.master_id, minimum, sizeof(minimum), &sample) == DM_FEEDBACK_CANDIDATE);
    assert(!sample.scale_valid && sample.status == 0U && sample.winding_temperature_c == 25U);

    puts("DM passive feedback tests passed");
    return 0;
}
