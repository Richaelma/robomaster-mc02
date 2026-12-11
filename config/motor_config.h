#pragma once

// 非底盘执行器仅允许独立反馈观察，整车不注册任何控制实例。
// TODO(实物)：读取两只 P630 的 ID（1..8）与 MG CAN ID（1..32），再打开只收构建。
#ifndef MC02_CAN2_FEEDBACK_ONLY
#define MC02_CAN2_FEEDBACK_ONLY 0
#endif
#ifndef MC02_FRICTION_LEFT_ID
#define MC02_FRICTION_LEFT_ID 0
#define MC02_FRICTION_RIGHT_ID 0
#define MC02_MG_CAN_ID 0
#endif
#if MC02_CAN2_FEEDBACK_ONLY && \
    (MC02_FRICTION_LEFT_ID < 1 || MC02_FRICTION_LEFT_ID > 8 || \
     MC02_FRICTION_RIGHT_ID < 1 || MC02_FRICTION_RIGHT_ID > 8 || \
     MC02_FRICTION_LEFT_ID == MC02_FRICTION_RIGHT_ID || MC02_MG_CAN_ID < 1 || MC02_MG_CAN_ID > 32)
#error "Configure the actual CAN2 P630 and MG IDs before enabling feedback capture"
#endif
// Yaw / Pitch 均为 J4310-2EC，设备 ID、Master ID 和量程待原厂上位机读回。
// 独立监听沿用 bench/j4310，台架不发送控制指令。

// CUGB-D-000-承载总装-Z.STEP：以云台轴在底盘平面的投影为原点。
// 车体前向取 CAD +X，左向取 CAD -Z。轮位为 {x_mm, y_mm, 逆时针滚动角度（度）}。
// 正滚动方向统一产生逆时针转动，实际电机方向独立确认。合成测试可覆盖整组几何。
#ifndef MC02_WHEEL_LF_POSE
#define MC02_WHEEL_LF_POSE {147.028f, 150.911f, 135.0f}
#define MC02_WHEEL_RF_POSE {148.999f, -148.940f, 45.0f}
#define MC02_WHEEL_LB_POSE {-148.999f, 148.940f, -135.0f}
#define MC02_WHEEL_RB_POSE {-148.999f, -148.940f, -45.0f}
#endif
#ifndef MC02_WHEEL_RADIUS_MM
#define MC02_WHEEL_RADIUS_MM 76.500f // CAD 滚子名义外半径，带载有效半径待实测
#endif

// 原厂 M3508 P19，用户确认轮端直连，无额外传动。合成测试单独覆盖齿比。
#ifndef MC02_WHEEL_GEAR_RATIO
#define MC02_WHEEL_GEAR_RATIO (3591.0f / 187.0f)
#endif

// TODO(台架)：轮位到电调 ID 的映射、电机方向 ±1、速度环 Kp、转子转速 RPM 上限、
// CAN 电流指令硬上限、手操线速度 mm/s 和角速度 rad/s 上限。
// 下列零值表示尚未配置，确认前保持 MC02_CHASSIS_PROFILE_CONFIRMED=0。
#ifndef MC02_WHEEL_LF_ID
#define MC02_WHEEL_LF_ID 0
#define MC02_WHEEL_RF_ID 0
#define MC02_WHEEL_LB_ID 0
#define MC02_WHEEL_RB_ID 0
#endif
#ifndef MC02_WHEEL_LF_DIRECTION
#define MC02_WHEEL_LF_DIRECTION 0
#define MC02_WHEEL_RF_DIRECTION 0
#define MC02_WHEEL_LB_DIRECTION 0
#define MC02_WHEEL_RB_DIRECTION 0
#endif
#ifndef MC02_CHASSIS_MAX_MOTOR_RPM
#define MC02_CHASSIS_MAX_MOTOR_RPM 0.0f
#define MC02_CHASSIS_MAX_CURRENT_COMMAND 0
#define MC02_CHASSIS_SPEED_KP 0.0f
#define MC02_OPERATOR_MAX_LINEAR_MM_S 0.0f
#define MC02_OPERATOR_MAX_YAW_RAD_S 0.0f
#endif
// 速度环输入为转子 deg/s，输出与积分限幅均为 CAN 电流指令原始计数。
// Ki、Kd 和积分限幅先置零，单轮台架实测后再配置。
#ifndef MC02_CHASSIS_SPEED_KI
#define MC02_CHASSIS_SPEED_KI 0.0f
#endif
#ifndef MC02_CHASSIS_SPEED_KD
#define MC02_CHASSIS_SPEED_KD 0.0f
#endif
#ifndef MC02_CHASSIS_SPEED_INTEGRAL_LIMIT
#define MC02_CHASSIS_SPEED_INTEGRAL_LIMIT 0.0f
#endif
#ifndef MC02_CHASSIS_SPEED_OUTPUT_LIMIT
#define MC02_CHASSIS_SPEED_OUTPUT_LIMIT MC02_CHASSIS_MAX_CURRENT_COMMAND
#endif
#ifndef MC02_CHASSIS_PROFILE_CONFIRMED
#define MC02_CHASSIS_PROFILE_CONFIRMED 0
#endif
#ifndef MC02_CHASSIS_FEEDBACK_ONLY
#define MC02_CHASSIS_FEEDBACK_ONLY 0 // 独立台架只收 CAN1 反馈，不发送电流指令
#endif
#if MC02_CHASSIS_PROFILE_CONFIRMED && MC02_CHASSIS_FEEDBACK_ONLY
#error "Select either drive or receive-only chassis mode"
#endif
#define MC02_CHASSIS_ALL_WHEELS_MASK 0x0fu


// CAN3 仅监听。ID/量程需用原厂上位机读回，再打开监听开关。
#ifndef MC02_CAN3_FEEDBACK_ONLY
#define MC02_CAN3_FEEDBACK_ONLY 0
#endif
#ifndef MC02_YAW_CAN_ID
#define MC02_YAW_CAN_ID 0
#define MC02_PITCH_CAN_ID 0
#define MC02_YAW_MASTER_ID 0
#define MC02_PITCH_MASTER_ID 0
#endif
#ifndef MC02_YAW_POSITION_LIMIT_RAD
#define MC02_YAW_POSITION_LIMIT_RAD 0.0f
#define MC02_YAW_VELOCITY_LIMIT_RAD_S 0.0f
#define MC02_YAW_TORQUE_LIMIT_NM 0.0f
#define MC02_PITCH_POSITION_LIMIT_RAD 0.0f
#define MC02_PITCH_VELOCITY_LIMIT_RAD_S 0.0f
#define MC02_PITCH_TORQUE_LIMIT_NM 0.0f
#endif
#ifndef MC02_P630_ENCODER_CONFIRMED
#define MC02_P630_ENCODER_CONFIRMED 0
#endif
#ifndef MC02_MG_ENCODER_COUNTS
#define MC02_MG_ENCODER_COUNTS 0u
#endif
#ifndef MC02_MG_OUTPUT_ENCODER_CONFIRMED
#define MC02_MG_OUTPUT_ENCODER_CONFIRMED 0
#endif
// 0x92/0x94 的电机角度单位为 0.01 度，实际固件字段适用性待被动读回核实。
#ifndef MC02_MG_ANGLE_FEEDBACK_CONFIRMED
#define MC02_MG_ANGLE_FEEDBACK_CONFIRMED 0
#endif
#if MC02_CAN3_FEEDBACK_ONLY && \
    (MC02_YAW_CAN_ID < 1 || MC02_YAW_CAN_ID > 2047 || \
     MC02_PITCH_CAN_ID < 1 || MC02_PITCH_CAN_ID > 2047 || \
     MC02_YAW_MASTER_ID < 1 || MC02_YAW_MASTER_ID > 2047 || \
     MC02_PITCH_MASTER_ID < 1 || MC02_PITCH_MASTER_ID > 2047 || \
     MC02_YAW_CAN_ID == MC02_PITCH_CAN_ID || MC02_YAW_MASTER_ID == MC02_PITCH_MASTER_ID)
#error "Configure distinct CAN3 device and master IDs before passive capture"
#endif

#ifndef MC02_CHASSIS_FEEDBACK_TIMEOUT_MS
#define MC02_CHASSIS_FEEDBACK_TIMEOUT_MS 20u // 台架验证四个电调的实际反馈周期
#endif
#ifndef MC02_CHASSIS_COMMAND_TIMEOUT_MS
#define MC02_CHASSIS_COMMAND_TIMEOUT_MS 30u
#endif
