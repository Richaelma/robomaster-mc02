/**
 * @file robot_def.h
 * @author NeoZeng neozng1@hnu.edu.cn
 * @author Even
 * @version 0.1
 * @date 2022-12-02
 *
 * @copyright Copyright (c) HNU YueLu EC 2022 all rights reserved
 *
 */
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include <stdint.h>

// 已确认的单 MC02 资源。非底盘设备仅允许独立反馈诊断。
#define MC02_CHASSIS_CAN_HANDLE (&hcan1) // CAN1：四轮 M3508 + P630
#define MC02_FRICTION_CAN_HANDLE (&hcan2) // CAN2：两个无减速箱 M3508 + P630
#define MC02_MG_CAN_HANDLE (&hcan2) // CAN2：MG4005E-i10 V3 CAN 版
#define MC02_GIMBAL_CAN_HANDLE (&hcan3) // CAN3：Yaw / Pitch，J4310-2EC
#define MC02_REFEREE_UART (&huart1)
#define MC02_VTM_UART (&huart10)
#define MC02_DBUS_UART (&huart5)
// RS485 两路均为通用备用，当前不绑定电机。
// USB CDC：NUC；SPI：板载 BMI088；SWD：DAPLink / Ozone。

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

#ifndef MC02_OPERATOR_USE_VTM
#define MC02_OPERATOR_USE_VTM 1 // USART10 官方 VTM 帧；置 0 选择 UART5 的大疆 DBUS
#endif
#ifndef MC02_OPERATOR_BAUD_RATE
#define MC02_OPERATOR_BAUD_RATE 921600u // 官方参数，透明无线模块须同时支持并配置此参数
#endif
#define MC02_INS_TASK_DELAY_MS 1u
#define MC02_MOTOR_TASK_DELAY_MS 1u
#define MC02_ROBOT_TASK_DELAY_MS 5u
#define MC02_DAEMON_TASK_DELAY_MS 10u
#ifndef MC02_OPERATOR_TIMEOUT_MS
#define MC02_OPERATOR_TIMEOUT_MS 100u
#endif
#define MC02_OPERATOR_NEUTRAL_DEADBAND 30
#ifndef MC02_DEBUG_RTT
#define MC02_DEBUG_RTT 0
#endif
#ifndef MC02_CHASSIS_FEEDBACK_TIMEOUT_MS
#define MC02_CHASSIS_FEEDBACK_TIMEOUT_MS 20u // 台架验证四个电调的实际反馈周期
#endif
#ifndef MC02_CHASSIS_COMMAND_TIMEOUT_MS
#define MC02_CHASSIS_COMMAND_TIMEOUT_MS 30u
#endif
#define MC02_REFEREE_TIMEOUT_MS 1500u // 兼容持续 1 Hz 的有效比赛状态帧
#define MC02_VISION_USB_INTERVAL_MS 10u

typedef enum
{
    CHASSIS_ZERO_FORCE = 0,
    CHASSIS_NO_FOLLOW,
} chassis_mode_e;

// Message Center 在同一 MCU 上传递车体坐标下的命令。
typedef struct
{
    float vx; // 前向，mm/s
    float vy; // 左向，mm/s
    float wz; // 俯视逆时针，rad/s
    chassis_mode_e chassis_mode;
    uint8_t drive_enabled;
    uint8_t wheel_fault_clear; // 在线手操明确选择停止且输入回中
} Chassis_Ctrl_Cmd_s;

typedef struct
{
    uint8_t wheel_online_mask; // 位 0..3 对应 LF/RF/LB/RB
    uint8_t wheel_fault_latched;
} Chassis_Upload_Data_s;

#endif // ROBOT_DEF_H
