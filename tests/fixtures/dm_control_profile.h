/**
 * @file dm_control_profile.h
 * @brief 仅供离线回归或交叉编译的合成参数与协议向量。
 * @details
 * 本文件不是本车标定；不得把这里的ID、量程、PID、方向或零位复制到config/用于实车。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#pragma once
// Synthetic protocol vectors only. These are not parameters for the physical robot.
#define MC02_YAW_CAN_ID 7u
#define MC02_PITCH_CAN_ID 8u
#define MC02_YAW_MASTER_ID 0x123u
#define MC02_PITCH_MASTER_ID 0x124u
#define DM_TEST_POSITION_LIMIT_RAD 12.0f
#define DM_TEST_VELOCITY_LIMIT_RAD_S 24.0f
#define DM_TEST_TORQUE_SCALE_NM 8.0f
#define DM_TEST_TORQUE_LIMIT_NM 2.0f
#define DM_TEST_FEEDBACK_TIMEOUT_MS 20u
#define DM_TEST_COMMAND_TIMEOUT_MS 30u
#define DM_TEST_CONTROL_PERIOD_MS 2u
