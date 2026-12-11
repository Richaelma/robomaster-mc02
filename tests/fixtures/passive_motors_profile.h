/**
 * @file passive_motors_profile.h
 * @brief 仅供离线回归或交叉编译的合成参数与协议向量。
 * @details
 * 本文件不是本车标定；不得把这里的ID、量程、PID、方向或零位复制到config/用于实车。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#pragma once
// Synthetic identities for host tests and cross-compilation only.
#define MC02_CAN2_FEEDBACK_ONLY 1
#define MC02_FRICTION_LEFT_ID 5
#define MC02_FRICTION_RIGHT_ID 6
#define MC02_MG_CAN_ID 3
#define MC02_MG_PROTOCOL_VERSION 236
#define MC02_MG_FEEDBACK_ID 0x143
#define MC02_CAN3_FEEDBACK_ONLY 1
#define MC02_YAW_CAN_ID 7
#define MC02_PITCH_CAN_ID 8
#define MC02_YAW_MASTER_ID 0x123
#define MC02_PITCH_MASTER_ID 0x124
