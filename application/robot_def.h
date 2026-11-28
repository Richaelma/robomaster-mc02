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
#pragma once // 可以用#pragma once代替#ifndef ROBOT_DEF_H(header guard)
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "ins_task.h"
#include "master_process.h"
#include "stdint.h"

/* 开发板类型定义,烧录时注意不要弄错对应功能;修改定义后需要重新编译,只能存在一个定义! */
#define ONE_BOARD // 单板控制整车
// #define CHASSIS_BOARD //底盘板
// #define GIMBAL_BOARD  //云台板

// 默认使用 Type-C USB CDC 发送姿态。定义 VISION_USE_UART 可使用 UART9。
#if defined(VISION_USE_VCP) && defined(VISION_USE_UART)
#error "Select one vision transport"
#elif !defined(VISION_USE_VCP) && !defined(VISION_USE_UART)
#define VISION_USE_VCP
#endif

/* 机器人重要参数定义,注意根据不同机器人进行修改,浮点数需要以.0或f结尾,无符号以u结尾 */
// 云台参数
#define YAW_CHASSIS_ALIGN_ECD 2711  // 云台和底盘对齐指向相同方向时的电机编码器值,若对云台有机械改动需要修改
#define YAW_ECD_GREATER_THAN_4096 0 // ALIGN_ECD值是否大于4096,是为1,否为0;用于计算云台偏转角度
#define PITCH_HORIZON_ECD 3412      // 云台处于水平位置时编码器值,若对云台有机械改动需要修改
#define PITCH_MAX_ANGLE 0           // 云台竖直方向最大角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)
#define PITCH_MIN_ANGLE 0           // 云台竖直方向最小角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)
// 发射参数
#define ONE_BULLET_DELTA_ANGLE 36    // 发射一发弹丸拨盘转动的距离,由机械设计图纸给出
#define REDUCTION_RATIO_LOADER 49.0f // 拨盘电机的减速比,英雄需要修改为3508的19.0f
#define NUM_PER_CIRCLE 10            // 拨盘一圈的装载量
// MC02 四普通全向轮底盘。默认镜像只做诊断。
// TODO(CAD/实测)：按 LF/RF/LB/RB 填写四个 POSE，每项为 {x_mm, y_mm, drive_angle_deg}。
// 原点选定为车体运动参考点，x 正向为前、y 正向为左。角度从前向逆时针量到轮的正向滚动方向。
// 每轮中心给出轴距和轮距，计算直接用中心坐标，避免再维护两套尺寸。
// TODO(台架)：实际轮半径 mm、总减速比、转子 rpm 上限、CAN ID 与电机方向 ±1、
// 速度环 Kp、原始电流指令硬上限、手操线速度上限 mm/s 和角速度上限 rad/s。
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
#if MC02_CHASSIS_PROFILE_CONFIRMED && !defined(ONE_BOARD)
#error "The confirmed MC02 chassis profile is for the single-board build"
#endif
#define MC02_CHASSIS_CAN_HANDLE (&hcan1)
#define MC02_CHASSIS_ALL_WHEELS_MASK 0x0fu
#if MC02_CHASSIS_PROFILE_CONFIRMED && \
    !(defined(MC02_WHEEL_LF_POSE) && defined(MC02_WHEEL_RF_POSE) && \
      defined(MC02_WHEEL_LB_POSE) && defined(MC02_WHEEL_RB_POSE) && \
      defined(MC02_WHEEL_RADIUS_MM) && defined(MC02_WHEEL_GEAR_RATIO) && \
      defined(MC02_WHEEL_LF_ID) && defined(MC02_WHEEL_RF_ID) && \
      defined(MC02_WHEEL_LB_ID) && defined(MC02_WHEEL_RB_ID) && \
      defined(MC02_WHEEL_LF_DIRECTION) && defined(MC02_WHEEL_RF_DIRECTION) && \
      defined(MC02_WHEEL_LB_DIRECTION) && defined(MC02_WHEEL_RB_DIRECTION) && \
      defined(MC02_CHASSIS_MAX_MOTOR_RPM) && defined(MC02_CHASSIS_MAX_CURRENT_COMMAND) && \
      defined(MC02_CHASSIS_SPEED_KP) && defined(MC02_OPERATOR_MAX_LINEAR_MM_S) && \
      defined(MC02_OPERATOR_MAX_YAW_RAD_S))
#error "A confirmed MC02 chassis profile requires the measured wheel geometry, IDs, signs, and verified limits"
#endif

#ifndef MC02_OPERATOR_USE_VTM
#define MC02_OPERATOR_USE_VTM 0 // 默认 UART5 DBUS，图传手操台架使用 USART10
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

#define GYRO2GIMBAL_DIR_YAW 1   // 陀螺仪数据相较于云台的yaw的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_PITCH 1 // 陀螺仪数据相较于云台的pitch的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_ROLL 1  // 陀螺仪数据相较于云台的roll的方向,1为相同,-1为相反

// 检查是否出现主控板定义冲突,只允许一个开发板定义存在,否则编译会自动报错
#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || \
    (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) ||  \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error Conflict board definition! You can only define one board type.
#endif

#pragma pack(1) // 压缩结构体,取消字节对齐,下面的数据都可能被传输
/* -------------------------基本控制模式和数据类型定义-------------------------*/
/**
 * @brief 这些枚举类型和结构体会作为CMD控制数据和各应用的反馈数据的一部分
 *
 */
// 机器人状态
typedef enum
{
    ROBOT_STOP = 0,
    ROBOT_READY,
} Robot_Status_e;

// 应用状态
typedef enum
{
    APP_OFFLINE = 0,
    APP_ONLINE,
    APP_ERROR,
} App_Status_e;

// 底盘模式设置
/**
 * @brief 后续考虑修改为云台跟随底盘,而不是让底盘去追云台,云台的惯量比底盘小.
 *
 */
typedef enum
{
    CHASSIS_ZERO_FORCE = 0,    // 电流零输入
    CHASSIS_ROTATE,            // 小陀螺模式
    CHASSIS_NO_FOLLOW,         // 不跟随，允许全向平移
    CHASSIS_FOLLOW_GIMBAL_YAW, // 跟随模式，底盘叠加角度环控制
} chassis_mode_e;

// 云台模式设置
typedef enum
{
    GIMBAL_ZERO_FORCE = 0, // 电流零输入
    GIMBAL_FREE_MODE,      // 云台自由运动模式,即与底盘分离(底盘此时应为NO_FOLLOW)反馈值为电机total_angle;似乎可以改为全部用IMU数据?
    GIMBAL_GYRO_MODE,      // 云台陀螺仪反馈模式,反馈值为陀螺仪pitch,total_yaw_angle,底盘可以为小陀螺和跟随模式
} gimbal_mode_e;

// 发射模式设置
typedef enum
{
    SHOOT_OFF = 0,
    SHOOT_ON,
} shoot_mode_e;
typedef enum
{
    FRICTION_OFF = 0, // 摩擦轮关闭
    FRICTION_ON,      // 摩擦轮开启
} friction_mode_e;

typedef enum
{
    LID_OPEN = 0, // 弹舱盖打开
    LID_CLOSE,    // 弹舱盖关闭
} lid_mode_e;

typedef enum
{
    LOAD_STOP = 0,  // 停止发射
    LOAD_REVERSE,   // 反转
    LOAD_1_BULLET,  // 单发
    LOAD_3_BULLET,  // 三发
    LOAD_BURSTFIRE, // 连发
} loader_mode_e;

// 功率限制,从裁判系统获取,是否有必要保留?
typedef struct
{ // 功率控制
    float chassis_power_mx;
} Chassis_Power_Data_s;

/* ----------------CMD应用发布的控制数据,应当由gimbal/chassis/shoot订阅---------------- */
/**
 * @brief 对于双板情况,遥控器和pc在云台,裁判系统在底盘
 *
 */
// cmd发布的底盘控制数据,由chassis订阅
typedef struct
{
    // 控制部分
    float vx;           // 车体前向，mm/s
    float vy;           // 车体左向，mm/s
    float wz;           // 俯视逆时针，rad/s
    float offset_angle; // 底盘和归中位置的夹角
    chassis_mode_e chassis_mode;
    int chassis_speed_buff;
#ifdef ONE_BOARD
    uint8_t drive_enabled;
    uint8_t wheel_fault_clear; // 在线手操明确选择停止且输入回中
#endif
    // UI部分
    //  ...

} Chassis_Ctrl_Cmd_s;

// cmd发布的云台控制数据,由gimbal订阅
typedef struct
{ // 云台角度控制
    float yaw;
    float pitch;
    float chassis_rotate_wz;

    gimbal_mode_e gimbal_mode;
} Gimbal_Ctrl_Cmd_s;

// cmd发布的发射控制数据,由shoot订阅
typedef struct
{
    shoot_mode_e shoot_mode;
    loader_mode_e load_mode;
    lid_mode_e lid_mode;
    friction_mode_e friction_mode;
    Bullet_Speed_e bullet_speed; // 弹速枚举
    uint8_t rest_heat;
    float shoot_rate; // 连续发射的射频,unit per s,发/秒
} Shoot_Ctrl_Cmd_s;

/* ----------------gimbal/shoot/chassis发布的反馈数据----------------*/
/**
 * @brief 由cmd订阅,其他应用也可以根据需要获取.
 *
 */

typedef struct
{
#if defined(CHASSIS_BOARD) || defined(GIMBAL_BOARD) // 非单板的时候底盘还将imu数据回传(若有必要)
    // attitude_t chassis_imu_data;
#endif
    // 后续增加底盘的真实速度
    // float real_vx;
    // float real_vy;
    // float real_wz;

    uint8_t rest_heat;           // 剩余枪口热量
    Bullet_Speed_e bullet_speed; // 弹速限制
    Enemy_Color_e enemy_color;   // 0 for blue, 1 for red
#ifdef ONE_BOARD
    uint8_t wheel_online_mask;
    uint8_t wheel_fault_latched;
#endif

} Chassis_Upload_Data_s;


typedef struct
{
    attitude_t gimbal_imu_data;
    uint16_t yaw_motor_single_round_angle;
} Gimbal_Upload_Data_s;

typedef struct
{
    // code to go here
    // ...
} Shoot_Upload_Data_s;

#pragma pack() // 开启字节对齐,结束前面的#pragma pack(1)

#endif // !ROBOT_DEF_H
