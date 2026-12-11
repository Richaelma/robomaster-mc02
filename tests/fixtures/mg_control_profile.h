/**
 * @file mg_control_profile.h
 * @brief 仅供离线回归或交叉编译的合成参数与协议向量。
 * @details
 * 本文件不是本车标定；不得把这里的ID、量程、PID、方向或零位复制到config/用于实车。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#pragma once

// Synthetic protocol and control fixtures only; none are robot calibration values.
static const MGConfig mg_test_config = {
    .can_handle = &hfdcan2, .device_id = 7u, .feedback_id = 0x147u,
    .protocol_version = 240u, .output_enabled = true, .direction = -1,
    .reduction_ratio = 10.0f, .current_a_per_lsb = 0.01f,
    .current_limit_a = 2.0f, .max_output_speed_rad_s = 1.0f,
    .output_zero_rad = 0.02f, .position_limits_confirmed = true, .position_control_confirmed = true,
    .min_output_position_rad = -1.0f, .max_output_position_rad = 1.0f,
    .control_period_ms = 2u, .feedback_timeout_ms = 40u, .command_timeout_ms = 100u,
};

static const float mg_test_target = 0.1f;
static const uint8_t mg_test_off[8] = {0x9A, 35, 0x60, 0x09, 0, 0, 0x20, 0};
static const uint8_t mg_test_on[8] = {0x9A, 35, 0x60, 0x09, 0, 0, 0x30, 0};
static const uint8_t mg_test_on236[8] = {0x9A, 35, 0x60, 0x09, 0, 0, 0, 0};
static const uint8_t mg_test_state2[8] = {0x9C, 35, 0xF4, 0x01, 0xE8, 0x03, 0, 0x80};
static const uint8_t mg_test_speed_reply[8] = {0xA2, 35, 0xF4, 0x01, 0xE8, 0x03, 0, 0x80};
static const uint8_t mg_test_position_reply[8] = {0xA4, 35, 0xF4, 0x01, 0xE8, 0x03, 0, 0x80};
static const uint8_t mg_test_multi[8] = {0x92, 0x10, 0x27, 0, 0, 0, 0, 0};
static const uint8_t mg_test_zero_multi[8] = {0x92, 0, 0, 0, 0, 0, 0, 0};
static const uint8_t mg_test_stop_ack[8] = {0x81};
static const uint8_t mg_test_run_ack[8] = {0x88};
static const uint8_t mg_test_off_ack[8] = {0x80};
static const uint8_t mg_test_fault[8] = {0x9A, 35, 0x60, 0x09, 0, 0, 0x14, 0x80};
static const uint8_t mg_test_encoder240[8] = {0x90, 1, 0, 0, 0x78, 0x56, 0x34, 0x12};
static const uint8_t mg_test_encoder236[8] = {0x90, 0, 0x23, 0x01, 0x56, 0x04, 0x33, 0x03};
static const uint8_t mg_test_version_reply[8] = {0x40, 3, 0x42, 0xE0, 0xF0, 0, 0, 0};
static const uint8_t mg_test_read_version[8] = {0x40, 3, 0x42, 0xE0, 0, 0, 0, 0};
static const uint8_t mg_test_speed_command[8] = {0xA2, 0, 200, 0, 0x9E, 0xE9, 0xFF, 0xFF};
static const uint8_t mg_test_position_command[8] = {0xA4, 0, 0x3C, 0x02, 0x25, 0xE5, 0xFF, 0xFF};
