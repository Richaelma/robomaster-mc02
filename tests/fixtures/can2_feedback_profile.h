/**
 * @file can2_feedback_profile.h
 * @brief 仅供离线回归或交叉编译的合成参数与协议向量。
 * @details
 * 本文件不是本车标定；不得把这里的ID、量程、PID、方向或零位复制到config/用于实车。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-15
 */
#ifndef MC02_TEST_CAN2_FEEDBACK_PROFILE_H
#define MC02_TEST_CAN2_FEEDBACK_PROFILE_H

// 仅用于编译检查CAN2只收路径（摩擦轮 + Pitch）的合成 ID，不能作为实车设备配置。
#define MC02_CAN2_FEEDBACK_ONLY 1
#define MC02_FRICTION_LEFT_ID 5
#define MC02_FRICTION_RIGHT_ID 6
#define MC02_PITCH_CAN_ID 8
#define MC02_PITCH_MASTER_ID 0x124

#endif
