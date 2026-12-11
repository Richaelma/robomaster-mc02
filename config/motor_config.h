#pragma once

// CAN2/CAN3 默认不输出。填入实物参数并确认配置后，可选择只收诊断或主动控制。
// TODO(实物)：读取两只 P630 的 ID（1..8）与 MG CAN ID（V236:1..32，V240:1..63）。
#ifndef MC02_CAN2_FEEDBACK_ONLY
#define MC02_CAN2_FEEDBACK_ONLY 0
#endif
#ifndef MC02_FRICTION_LEFT_ID
#define MC02_FRICTION_LEFT_ID 0
#define MC02_FRICTION_RIGHT_ID 0
#define MC02_MG_CAN_ID 0
#endif
#ifndef MC02_MG_PROTOCOL_VERSION
#define MC02_MG_PROTOCOL_VERSION 0 // 未配置0，明确选择236或240，禁止自动推断。
#endif
#if MC02_CAN2_FEEDBACK_ONLY && \
    (MC02_FRICTION_LEFT_ID < 1 || MC02_FRICTION_LEFT_ID > 8 || \
     MC02_FRICTION_RIGHT_ID < 1 || MC02_FRICTION_RIGHT_ID > 8 || \
     MC02_FRICTION_LEFT_ID == MC02_FRICTION_RIGHT_ID || MC02_MG_CAN_ID < 1 || \
     MC02_MG_CAN_ID > (MC02_MG_PROTOCOL_VERSION == 240 ? 63 : 32))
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


// CAN3 只收诊断。主动控制参数另见下方，ID/量程须用原厂上位机读回。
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

// 主动控制参数。所有实物量保持未配置，软件周期是初始调度策略。
#ifndef MC02_CAN2_BITRATE_CONFIRMED
#define MC02_CAN2_BITRATE_CONFIRMED 0 // 逐台确认设备波特率匹配当前Cube配置。
#endif
#ifndef MC02_CAN3_BITRATE_CONFIRMED
#define MC02_CAN3_BITRATE_CONFIRMED 0
#endif
#ifndef MC02_ACTUATOR_COMMAND_TIMEOUT_MS
#define MC02_ACTUATOR_COMMAND_TIMEOUT_MS 100u // 上层命令必须周期刷新。
#endif
#ifndef MC02_ACTUATOR_FEEDBACK_TIMEOUT_MS
#define MC02_ACTUATOR_FEEDBACK_TIMEOUT_MS 100u
#endif
#ifndef MC02_FRICTION_PROFILE_CONFIRMED
#define MC02_FRICTION_PROFILE_CONFIRMED 0
#endif
#ifndef MC02_FRICTION_DIRECTIONS
#define MC02_FRICTION_DIRECTIONS {0, 0} // 左/右，应用正转速到电机方向，±1。
#endif
#ifndef MC02_FRICTION_MAX_RPM
#define MC02_FRICTION_MAX_RPM {0.0f, 0.0f} // 两只无减速箱电机转子RPM。
#endif
#ifndef MC02_FRICTION_CURRENT_LIMITS
#define MC02_FRICTION_CURRENT_LIMITS {0, 0} // P630电流原始计数，协议16384对应20A。
#endif
#ifndef MC02_FRICTION_SPEED_PIDS
#define MC02_FRICTION_SPEED_PIDS {{.Kp = 0}, {.Kp = 0}} // 输入转子deg/s，输出电流原始计数。
#endif
#ifndef MC02_MG_PROFILE_CONFIRMED
#define MC02_MG_PROFILE_CONFIRMED 0
#endif
#ifndef MC02_MG_PROTOCOL_CONFIRMED
#define MC02_MG_PROTOCOL_CONFIRMED 0 // 型号、固件、协议版本、单位与内部限制读回。
#endif
#ifndef MC02_MG_FEEDBACK_ID
#define MC02_MG_FEEDBACK_ID 0u // 按当前固件AckID读回填写。
#endif
#ifndef MC02_MG_DIRECTION
#define MC02_MG_DIRECTION 0 // 应用输出轴正方向与协议电机正方向关系，±1。
#endif
#ifndef MC02_MG_REDUCTION_RATIO
#define MC02_MG_REDUCTION_RATIO 0.0f // 电机侧角度/输出轴角度，按实物及固件核对。
#endif
#ifndef MC02_MG_CURRENT_A_PER_LSB
#define MC02_MG_CURRENT_A_PER_LSB 0.0f // 厂家不同版本比例有差异，不能套通用常量。
#endif
#ifndef MC02_MG_CURRENT_LIMIT_A
#define MC02_MG_CURRENT_LIMIT_A 0.0f
#endif
#ifndef MC02_MG_MAX_OUTPUT_SPEED_RAD_S
#define MC02_MG_MAX_OUTPUT_SPEED_RAD_S 0.0f
#endif
#ifndef MC02_MG_POSITION_LIMITS_CONFIRMED
#define MC02_MG_POSITION_LIMITS_CONFIRMED 0
#endif
#ifndef MC02_MG_POSITION_CONTROL_CONFIRMED
#define MC02_MG_POSITION_CONTROL_CONFIRMED 0 // 位置零点、限位和电机内部最大电流已读回确认，才允许0xA4。
#endif
#ifndef MC02_MG_OUTPUT_ZERO_RAD
#define MC02_MG_OUTPUT_ZERO_RAD 0.0f
#define MC02_MG_MIN_OUTPUT_POSITION_RAD 0.0f
#define MC02_MG_MAX_OUTPUT_POSITION_RAD 0.0f
#endif
#ifndef MC02_MG_CONTROL_PERIOD_MS
#define MC02_MG_CONTROL_PERIOD_MS 5u
#endif
#ifndef MC02_GIMBAL_PROFILE_CONFIRMED
#define MC02_GIMBAL_PROFILE_CONFIRMED 0
#endif
#ifndef MC02_J4310_PROTOCOL_CONFIRMED
#define MC02_J4310_PROTOCOL_CONFIRMED 0 // 两台型号/固件、MIT模式、P/V/T量程及内部限流读回。
#endif
#ifndef MC02_GIMBAL_DIRECTIONS
#define MC02_GIMBAL_DIRECTIONS {0, 0} // Yaw/Pitch电机输出轴到关节正方向，±1。
#endif
#ifndef MC02_GIMBAL_EXTERNAL_RATIOS
#define MC02_GIMBAL_EXTERNAL_RATIOS {0.0f, 0.0f} // 电机输出轴/关节；不重复计入J4310内部减速。
#endif
#ifndef MC02_GIMBAL_JOINT_ZEROS_RAD
#define MC02_GIMBAL_JOINT_ZEROS_RAD {0.0f, 0.0f} // 电机反馈坐标下的机械零点。
#endif
#ifndef MC02_GIMBAL_MIN_ANGLES_RAD
#define MC02_GIMBAL_MIN_ANGLES_RAD {0.0f, 0.0f} // 关节坐标机械下限。
#define MC02_GIMBAL_MAX_ANGLES_RAD {0.0f, 0.0f}
#endif
#ifndef MC02_GIMBAL_MAX_SPEEDS_RAD_S
#define MC02_GIMBAL_MAX_SPEEDS_RAD_S {0.0f, 0.0f} // 关节角速度上限。
#endif
#ifndef MC02_GIMBAL_TORQUE_LIMITS_NM
#define MC02_GIMBAL_TORQUE_LIMITS_NM {0.0f, 0.0f} // J4310输出轴扭矩指令上限。
#endif
#ifndef MC02_GIMBAL_POSITION_PIDS
#define MC02_GIMBAL_POSITION_PIDS {{.Kp = 0}, {.Kp = 0}} // 关节/姿态角误差rad→关节rad/s。
#define MC02_GIMBAL_VELOCITY_PIDS {{.Kp = 0}, {.Kp = 0}} // 关节rad/s→电机输出轴Nm。
#endif
#ifndef MC02_GIMBAL_KINEMATICS_CONFIRMED
#define MC02_GIMBAL_KINEMATICS_CONFIRMED 0 // Yaw在前、Pitch在后的串联两轴及零位/轴向已确认。
#endif
#ifndef MC02_GIMBAL_AXES_HOME
#define MC02_GIMBAL_AXES_HOME {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}} // 零Pitch时，已校正IMU刚体坐标中的Yaw/Pitch正轴单位向量。
#endif
#if MC02_CAN2_FEEDBACK_ONLY && (MC02_FRICTION_PROFILE_CONFIRMED || MC02_MG_PROFILE_CONFIRMED)
#error "Use active device registration instead of the all-CAN2 receive-only profile"
#endif
#if MC02_CAN3_FEEDBACK_ONLY && MC02_GIMBAL_PROFILE_CONFIRMED
#error "Select active gimbal registration or CAN3 receive-only registration"
#endif
