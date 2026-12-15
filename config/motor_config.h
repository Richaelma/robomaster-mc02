/**
 * @file motor_config.h
 * @brief 整车九台电机的身份、物理换算、闭环参数与输出许可。
 * @details
 * 用户填写本车工具读回/机械标定的ID、方向、零点、减速比、量程、PID和限制。
 * 零值及确认位0保留UNCONFIGURED；已有轮位/轮径为CAD基准，不能替代带载实测。
 * 软件超时/周期需按真实反馈评估；主动确认门直接影响运动，修改后必须重新编译。
 * P630使用转子RPM/deg/s和电流计数；MG使用输出轴rad/rad/s；J4310协议量程与关节限制分开。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-15
 */
#pragma once

// CAN2/CAN3 默认不输出。填入实物参数并确认配置后，可选择只收诊断或主动控制。
// 新拓扑：CAN2 = 左右摩擦轮 P630 + Pitch J4310；CAN3 = Yaw J4310 + MG4005E-i10。
// TODO(实物)：读取两只 P630 的 ID（1..8）与 MG CAN ID（V236:1..32，V240:1..63）。
// MG 只读诊断只需填写 ID 与显式协议版本；运动输出还需填完整其余 MG 参数。
#ifndef MC02_CAN2_FEEDBACK_ONLY
#define MC02_CAN2_FEEDBACK_ONLY 0 // 1注册CAN2只收诊断（左右摩擦轮与Pitch），不加入主动组。
#endif
#ifndef MC02_FRICTION_LEFT_ID
#define MC02_FRICTION_LEFT_ID 0 // 左摩擦轮P630节点ID，1..8；0未配置。
#define MC02_FRICTION_RIGHT_ID 0 // 右摩擦轮P630节点ID，1..8；0未配置。
#endif
#ifndef MC02_MG_CAN_ID
#define MC02_MG_CAN_ID 0 // MG实机节点ID（CAN3）；V236为1..32，V240为1..63，0未配置。
#endif
#ifndef MC02_MG_PROTOCOL_VERSION
#define MC02_MG_PROTOCOL_VERSION 0 // TODO(实物)：按上位机读回固件版本显式填236或240，禁止猜测。
#endif
// Yaw / Pitch 均为 J4310-2EC，ESC_ID 已冻结为 CAN3=0x02、CAN2=0x01；
// Master ID 与协议量程仍需原厂上位机读回，不得把 ESC_ID 直接当 Master ID。
// 独立监听沿用 bench/j4310，台架不发送控制指令。

// CUGB-D-000-承载总装-Z.STEP：以云台轴在底盘平面的投影为原点。
// 车体前向取 CAD +X，左向取 CAD -Z。轮位为 {x_mm, y_mm, 逆时针滚动角度（度）}。
// 正滚动方向统一产生逆时针转动，实际电机方向独立确认。合成测试可覆盖整组几何。
#ifndef MC02_WHEEL_LF_POSE
#define MC02_WHEEL_LF_POSE {147.028f, 150.911f, 135.0f} // 左前轮{x_mm,y_mm,滚动角deg}；车体x前/y左、角度从x逆时针。
#define MC02_WHEEL_RF_POSE {148.999f, -148.940f, 45.0f} // 右前轮{x_mm,y_mm,滚动角deg}；车体x前/y左、角度从x逆时针。
#define MC02_WHEEL_LB_POSE {-148.999f, 148.940f, -135.0f} // 左后轮{x_mm,y_mm,滚动角deg}；车体x前/y左、角度从x逆时针。
#define MC02_WHEEL_RB_POSE {-148.999f, -148.940f, -45.0f} // 右后轮{x_mm,y_mm,滚动角deg}；车体x前/y左、角度从x逆时针。
#endif
#ifndef MC02_WHEEL_RADIUS_MM
#define MC02_WHEEL_RADIUS_MM 76.500f // 轮端半径mm；当前为CAD名义76.5，带载有效值待实测。
#endif

// 原厂 M3508 P19，用户确认轮端直连，无额外传动。合成测试单独覆盖齿比。
#ifndef MC02_WHEEL_GEAR_RATIO
#define MC02_WHEEL_GEAR_RATIO (3591.0f / 187.0f) // M3508转子/轮端比；已确认原装P19直连，不含额外传动。
#endif

// TODO(台架)：轮位到电调 ID 的映射、电机方向 ±1、速度环 Kp、转子转速 RPM 上限、
// CAN 电流指令硬上限、手操线速度 mm/s 和角速度 rad/s 上限。
// 下列零值表示尚未配置，确认前保持 MC02_CHASSIS_PROFILE_CONFIRMED=0。
#ifndef MC02_WHEEL_LF_ID
#define MC02_WHEEL_LF_ID 0 // 左前轮P630节点ID，当前四轮同组要求1..4各异，0未配置。
#define MC02_WHEEL_RF_ID 0 // 右前轮P630节点ID，当前四轮同组要求1..4各异，0未配置。
#define MC02_WHEEL_LB_ID 0 // 左后轮P630节点ID，当前四轮同组要求1..4各异，0未配置。
#define MC02_WHEEL_RB_ID 0 // 右后轮P630节点ID，当前四轮同组要求1..4各异，0未配置。
#endif
#ifndef MC02_WHEEL_LF_DIRECTION
#define MC02_WHEEL_LF_DIRECTION 0 // 左前轮转子到模型正滚动方向的符号，+1/-1，0未配置。
#define MC02_WHEEL_RF_DIRECTION 0 // 右前轮转子到模型正滚动方向的符号，+1/-1，0未配置。
#define MC02_WHEEL_LB_DIRECTION 0 // 左后轮转子到模型正滚动方向的符号，+1/-1，0未配置。
#define MC02_WHEEL_RB_DIRECTION 0 // 右后轮转子到模型正滚动方向的符号，+1/-1，0未配置。
#endif
#ifndef MC02_CHASSIS_MAX_MOTOR_RPM
#define MC02_CHASSIS_MAX_MOTOR_RPM 0.0f // 四轮转子转速绝对上限RPM；不是轮端RPM。
#define MC02_CHASSIS_MAX_CURRENT_COMMAND 0 // P630电流指令原始计数上限；16384对应20 A，非安培值。
#define MC02_CHASSIS_SPEED_KP 0.0f // 速度环比例增益；输入转子deg/s、输出电流原始计数，需台架整定。
#define MC02_OPERATOR_MAX_LINEAR_MM_S 0.0f // 人工车体平移速度上限mm/s；零值禁止形成运动目标。
#define MC02_OPERATOR_MAX_YAW_RAD_S 0.0f // 人工车体转向角速度上限rad/s；俯视逆时针为正。
#endif
// 速度环输入为转子 deg/s，输出与积分限幅均为 CAN 电流指令原始计数。
// Ki、Kd 和积分限幅先置零，单轮台架实测后再配置。
#ifndef MC02_CHASSIS_SPEED_KI
#define MC02_CHASSIS_SPEED_KI 0.0f // 速度误差按秒积分的增益，输入/输出单位与速度环一致。
#endif
#ifndef MC02_CHASSIS_SPEED_KD
#define MC02_CHASSIS_SPEED_KD 0.0f // 速度误差或测量值对秒微分的增益，需本车整定。
#endif
#ifndef MC02_CHASSIS_SPEED_INTEGRAL_LIMIT
#define MC02_CHASSIS_SPEED_INTEGRAL_LIMIT 0.0f // 速度PID积分项限幅，单位为电流原始计数。
#endif
#ifndef MC02_CHASSIS_SPEED_OUTPUT_LIMIT
#define MC02_CHASSIS_SPEED_OUTPUT_LIMIT MC02_CHASSIS_MAX_CURRENT_COMMAND // 速度PID输出限幅，原始计数，不得超过电流指令硬上限。
#endif
#ifndef MC02_CHASSIS_PROFILE_CONFIRMED
#define MC02_CHASSIS_PROFILE_CONFIRMED 0 // 四轮完整参数及联锁已确认才置1；仍须人工停止回中后运行。
#endif
#ifndef MC02_CHASSIS_FEEDBACK_ONLY
#define MC02_CHASSIS_FEEDBACK_ONLY 0 // 1只收CAN1 ID1..8反馈，不发送电流；与主动底盘互斥。
#endif
#if MC02_CHASSIS_PROFILE_CONFIRMED && MC02_CHASSIS_FEEDBACK_ONLY
#error "Select either drive or receive-only chassis mode"
#endif
#define MC02_CHASSIS_ALL_WHEELS_MASK 0x0fu // 四轮状态位0..3均在线的掩码，非用户标定量。


// CAN3 只收诊断（Yaw + MG）；CAN2 只收见上方（摩擦轮 + Pitch）。主动控制参数另见下方。
#ifndef MC02_CAN3_FEEDBACK_ONLY
#define MC02_CAN3_FEEDBACK_ONLY 0 // 1注册CAN3只收诊断（Yaw与MG）；与主动Gimbal配置互斥。
#endif
// Yaw/Pitch 的 ESC_ID 已按最终线束冻结；Master ID 仍未提供（0未知），不得用 ESC_ID 代填。
#ifndef MC02_YAW_CAN_ID
#define MC02_YAW_CAN_ID 0x02 // Yaw电机ESC_ID，11 bit标准ID；位于CAN3。
#endif
#ifndef MC02_PITCH_CAN_ID
#define MC02_PITCH_CAN_ID 0x01 // Pitch电机ESC_ID，11 bit标准ID；位于CAN2。
#endif
#ifndef MC02_YAW_MASTER_ID
#define MC02_YAW_MASTER_ID 0 // Yaw反馈MST_ID（CAN3）；1..2047，0未知待读回。
#endif
#ifndef MC02_PITCH_MASTER_ID
#define MC02_PITCH_MASTER_ID 0 // Pitch反馈MST_ID（CAN2）；1..2047，0未知待读回。
#endif
#ifndef MC02_YAW_POSITION_LIMIT_RAD
#define MC02_YAW_POSITION_LIMIT_RAD 0.0f // Yaw协议PMAX对称量程rad，电机输出轴坐标，非关节机械限位。
#define MC02_YAW_VELOCITY_LIMIT_RAD_S 0.0f // Yaw协议VMAX对称量程rad/s，按实际固件读回。
#define MC02_YAW_TORQUE_LIMIT_NM 0.0f // Yaw协议TMAX量程N·m，非应用允许扭矩，不能用额定值代填。
#define MC02_PITCH_POSITION_LIMIT_RAD 0.0f // Pitch协议PMAX对称量程rad，电机输出轴坐标，非关节机械限位。
#define MC02_PITCH_VELOCITY_LIMIT_RAD_S 0.0f // Pitch协议VMAX对称量程rad/s，按实际固件读回。
#define MC02_PITCH_TORQUE_LIMIT_NM 0.0f // Pitch协议TMAX量程N·m，非应用允许扭矩，不能用额定值代填。
#endif
#ifndef MC02_P630_ENCODER_CONFIRMED
#define MC02_P630_ENCODER_CONFIRMED 0 // 确认P630编码器模式和8192格角度后才发布位置有效位。
#endif

#ifndef MC02_CHASSIS_FEEDBACK_TIMEOUT_MS
#define MC02_CHASSIS_FEEDBACK_TIMEOUT_MS 20u // 四轮反馈时效ms；需结合P630实际反馈频率确认。
#endif
#ifndef MC02_CHASSIS_COMMAND_TIMEOUT_MS
#define MC02_CHASSIS_COMMAND_TIMEOUT_MS 30u // 四轮速度参考期限ms；到期由驱动禁止输出。
#endif

// 主动控制参数。所有实物量保持未配置，软件周期是初始调度策略。
#ifndef MC02_CAN2_BITRATE_CONFIRMED
#define MC02_CAN2_BITRATE_CONFIRMED 0 // 确认CAN2摩擦轮P630与Pitch J4310波特率与当前Cube设置一致后置1，不自动改时序。
#endif
#ifndef MC02_CAN3_BITRATE_CONFIRMED
#define MC02_CAN3_BITRATE_CONFIRMED 0 // 确认CAN3 Yaw J4310与MG4005E-i10波特率与当前Cube设置一致后置1。
#endif
#ifndef MC02_ACTUATOR_COMMAND_TIMEOUT_MS
#define MC02_ACTUATOR_COMMAND_TIMEOUT_MS 100u // Shoot/Gimbal及新驱动的周期命令期限ms，超时锁停。
#endif
#ifndef MC02_ACTUATOR_FEEDBACK_TIMEOUT_MS
#define MC02_ACTUATOR_FEEDBACK_TIMEOUT_MS 100u // CAN2/CAN3反馈期限ms；软件初始策略，需实物验证。
#endif
#ifndef MC02_FRICTION_PROFILE_CONFIRMED
#define MC02_FRICTION_PROFILE_CONFIRMED 0 // 两摩擦轮ID、方向、速度PID和电流/转速限制确认后置1。
#endif
#ifndef MC02_FRICTION_DIRECTIONS
#define MC02_FRICTION_DIRECTIONS {0, 0} // {左,右}正目标到电机转子方向，逐台填+1/-1，0未知。
#endif
#ifndef MC02_FRICTION_MAX_RPM
#define MC02_FRICTION_MAX_RPM {0.0f, 0.0f} // {左,右}转子RPM上限；当前机构无减速箱。
#endif
#ifndef MC02_FRICTION_CURRENT_LIMITS
#define MC02_FRICTION_CURRENT_LIMITS {0, 0} // {左,右}P630电流原始计数上限；16384对应20 A。
#endif
#ifndef MC02_FRICTION_SPEED_PIDS
#define MC02_FRICTION_SPEED_PIDS {{.Kp = 0}, {.Kp = 0}} // {左,右}PID配置；输入转子deg/s，输出/积分限幅为电流计数。
#endif
// MG4005E-i10 双编码器 CAN 版（CAN3）。以下零值=TODO(台架)未配置，不靠额外确认位放行：
// 协议版本与节点 ID 填写正确即可先只读查询；其余运动参数全部有效后才允许运动帧输出。
// 电机内部已完成电流/速度/位置闭环，MCU 只下发输出轴目标并执行保护。
#ifndef MC02_MG_FEEDBACK_ID
#define MC02_MG_FEEDBACK_ID 0u // 0=默认回复ID 0x140+ID；differentAckId=1 且 V240 时填 0x180+ID。
#endif
#ifndef MC02_MG_DIRECTION
#define MC02_MG_DIRECTION 0 // TODO(台架)：输出轴正方向到协议电机正方向，填 +1 或 -1。
#endif
#ifndef MC02_MG_REDUCTION_RATIO
#define MC02_MG_REDUCTION_RATIO 0.0f // TODO(实物)：电机侧角/输出轴角 R，从 0x00BE/0x00BF 或铭牌确认。
#endif
#ifndef MC02_MG_CURRENT_A_PER_LSB
#define MC02_MG_CURRENT_A_PER_LSB 0.0f // TODO(实物)：Iq 安培比例，V240 读取 0x00A4(F32)，不可照抄示例。
#endif
#ifndef MC02_MG_CURRENT_LIMIT_A
#define MC02_MG_CURRENT_LIMIT_A 0.0f // TODO(台架)：0xA2 逐帧电流/扭矩限制上限 A，换算 LSB 后须合规。
#endif
#ifndef MC02_MG_MAX_OUTPUT_SPEED_RAD_S
#define MC02_MG_MAX_OUTPUT_SPEED_RAD_S 0.0f // TODO(台架)：输出轴速度绝对上限 rad/s，A4 另要求换算后<=65535dps。
#endif
#ifndef MC02_MG_OUTPUT_ZERO_RAD
#define MC02_MG_OUTPUT_ZERO_RAD 0.0f // TODO(台架)：输出轴机械零点 rad（方向/R 换算后的坐标）。
#endif
#ifndef MC02_MG_MIN_OUTPUT_POSITION_RAD
#define MC02_MG_MIN_OUTPUT_POSITION_RAD 0.0f // TODO(台架)：位置模式相对机械零点下限 rad，必须小于上限。
#endif
#ifndef MC02_MG_MAX_OUTPUT_POSITION_RAD
#define MC02_MG_MAX_OUTPUT_POSITION_RAD 0.0f // TODO(台架)：位置模式相对机械零点上限 rad；先用 0x008C 确认内部限流。
#endif
#ifndef MC02_MG_CONTROL_PERIOD_MS
#define MC02_MG_CONTROL_PERIOD_MS 5u // MGTask 发送分频周期 ms；通信超时复用 ACTUATOR_*_TIMEOUT_MS。
#endif
#ifndef MC02_GIMBAL_PROFILE_CONFIRMED
#define MC02_GIMBAL_PROFILE_CONFIRMED 0 // 两轴机械、电机及PID配置确认后置1；默认不输出。
#endif
#ifndef MC02_J4310_PROTOCOL_CONFIRMED
#define MC02_J4310_PROTOCOL_CONFIRMED 0 // 两台实机型号/固件、MIT模式、PMAX/VMAX/TMAX和内部限流已读回。
#endif
#ifndef MC02_GIMBAL_DIRECTIONS
#define MC02_GIMBAL_DIRECTIONS {0, 0} // {Yaw,Pitch}电机输出轴到关节正方向，+1/-1，0未知。
#endif
#ifndef MC02_GIMBAL_EXTERNAL_RATIOS
#define MC02_GIMBAL_EXTERNAL_RATIOS {0.0f, 0.0f} // {Yaw,Pitch}电机输出轴/关节外传动比，不重复计内部减速。
#endif
#ifndef MC02_GIMBAL_JOINT_ZEROS_RAD
#define MC02_GIMBAL_JOINT_ZEROS_RAD {0.0f, 0.0f} // {Yaw,Pitch}机械零位在电机反馈坐标中的rad值，非关节角偏置。
#endif
#ifndef MC02_GIMBAL_MIN_ANGLES_RAD
#define MC02_GIMBAL_MIN_ANGLES_RAD {0.0f, 0.0f} // {Yaw,Pitch}关节机械下限rad，转换后必须在PMAX量程内。
#define MC02_GIMBAL_MAX_ANGLES_RAD {0.0f, 0.0f} // {Yaw,Pitch}关节机械上限rad，必须大于对应下限。
#endif
#ifndef MC02_GIMBAL_MAX_SPEEDS_RAD_S
#define MC02_GIMBAL_MAX_SPEEDS_RAD_S {0.0f, 0.0f} // {Yaw,Pitch}关节速度上限rad/s，外传动换算后不得超过VMAX。
#endif
#ifndef MC02_GIMBAL_TORQUE_LIMITS_NM
#define MC02_GIMBAL_TORQUE_LIMITS_NM {0.0f, 0.0f} // {Yaw,Pitch}允许的电机输出轴扭矩N·m，区别于协议TMAX。
#endif
#ifndef MC02_GIMBAL_POSITION_PIDS
#define MC02_GIMBAL_POSITION_PIDS {{.Kp = 0}, {.Kp = 0}} // 角度/姿态等效误差rad到关节速度rad/s的外环PID。
#define MC02_GIMBAL_VELOCITY_PIDS {{.Kp = 0}, {.Kp = 0}} // 关节速度误差rad/s到电机输出轴扭矩N·m的内环PID。
#endif
#ifndef MC02_GIMBAL_KINEMATICS_CONFIRMED
#define MC02_GIMBAL_KINEMATICS_CONFIRMED 0 // Yaw在前/Pitch在后、零位和安装轴向确认后才允许姿态模式。
#endif
#ifndef MC02_GIMBAL_AXES_HOME
#define MC02_GIMBAL_AXES_HOME {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}} // 零Pitch时，校正IMU刚体坐标中的{Yaw,Pitch}正轴单位向量。
#endif
#if MC02_CAN2_FEEDBACK_ONLY && \
    (MC02_FRICTION_LEFT_ID < 1 || MC02_FRICTION_LEFT_ID > 8 || \
     MC02_FRICTION_RIGHT_ID < 1 || MC02_FRICTION_RIGHT_ID > 8 || \
     MC02_FRICTION_LEFT_ID == MC02_FRICTION_RIGHT_ID || \
     MC02_PITCH_CAN_ID < 1 || MC02_PITCH_CAN_ID > 2047 || \
     MC02_PITCH_MASTER_ID < 1 || MC02_PITCH_MASTER_ID > 2047)
#error "Configure the actual CAN2 P630 and Pitch device/master IDs before feedback capture"
#endif
#if MC02_CAN3_FEEDBACK_ONLY && \
    (MC02_YAW_CAN_ID < 1 || MC02_YAW_CAN_ID > 2047 || \
     MC02_YAW_MASTER_ID < 1 || MC02_YAW_MASTER_ID > 2047 || \
     MC02_MG_CAN_ID < 1 || \
     MC02_MG_CAN_ID > (MC02_MG_PROTOCOL_VERSION == 240 ? 63 : 32) || \
     (MC02_MG_PROTOCOL_VERSION != 236 && MC02_MG_PROTOCOL_VERSION != 240))
#error "Configure the actual CAN3 Yaw device/master IDs and explicit MG ID/protocol version before feedback capture"
#endif
#if MC02_CAN2_FEEDBACK_ONLY && MC02_FRICTION_PROFILE_CONFIRMED
#error "Use active friction registration instead of the all-CAN2 receive-only profile"
#endif
#if (MC02_CAN2_FEEDBACK_ONLY || MC02_CAN3_FEEDBACK_ONLY) && MC02_GIMBAL_PROFILE_CONFIRMED
#error "Select active gimbal registration or matching CAN2/CAN3 receive-only registration"
#endif
