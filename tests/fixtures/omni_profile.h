/**
 * @file omni_profile.h
 * @brief 仅供离线回归或交叉编译的合成参数与协议向量。
 * @details
 * 本文件不是本车标定；不得把这里的ID、量程、PID、方向或零位复制到config/用于实车。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#ifndef MC02_TEST_OMNI_PROFILE_H
#define MC02_TEST_OMNI_PROFILE_H

/* 主机回归和 ARM 编译的合成参数，不能用于实车。 */
#define MC02_CHASSIS_PROFILE_CONFIRMED 1
#define MC02_WHEEL_LF_POSE {200.0f, 120.0f, 135.0f}
#define MC02_WHEEL_RF_POSE {200.0f, -120.0f, 45.0f}
#define MC02_WHEEL_LB_POSE {-200.0f, 120.0f, -135.0f}
#define MC02_WHEEL_RB_POSE {-200.0f, -120.0f, -45.0f}
#define MC02_WHEEL_RADIUS_MM 50.0f
#define MC02_WHEEL_GEAR_RATIO 2.0f
#define MC02_WHEEL_LF_ID 1
#define MC02_WHEEL_RF_ID 2
#define MC02_WHEEL_LB_ID 4
#define MC02_WHEEL_RB_ID 3
#define MC02_WHEEL_LF_DIRECTION 1
#define MC02_WHEEL_RF_DIRECTION -1
#define MC02_WHEEL_LB_DIRECTION 1
#define MC02_WHEEL_RB_DIRECTION -1
#define MC02_CHASSIS_MAX_MOTOR_RPM 100.0f
#define MC02_CHASSIS_MAX_CURRENT_COMMAND 80
#define MC02_CHASSIS_SPEED_KP 1.0f
#define MC02_CHASSIS_SPEED_KI 100.0f
#define MC02_CHASSIS_SPEED_INTEGRAL_LIMIT 12.0f
#define MC02_OPERATOR_MAX_LINEAR_MM_S 100.0f
#define MC02_OPERATOR_MAX_YAW_RAD_S 1.0f

#endif
