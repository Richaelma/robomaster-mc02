/**
 * @file motor_manager.h
 * @brief 九台电机的身份、SI反馈、数据有效位与读取约定。
 * @details
 * 位置/速度坐标随设备：P630为转子，主动MG为输出轴，J4310为协议输出轴。
 * MCU调用方须短临界区同步时间与整份快照；configured/online都不等于允许输出。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    MOTOR_WHEEL_LF, MOTOR_WHEEL_RF, MOTOR_WHEEL_LB, MOTOR_WHEEL_RB,
    MOTOR_FRICTION_LEFT, MOTOR_FRICTION_RIGHT, MOTOR_LOADER, MOTOR_YAW, MOTOR_PITCH,
    MOTOR_DEVICE_COUNT
} MotorDevice;

typedef enum { MOTOR_P630, MOTOR_MG4005, MOTOR_J4310 } MotorDeviceType;
typedef enum { MOTOR_CURRENT_UNAVAILABLE, MOTOR_CURRENT_TORQUE, MOTOR_CURRENT_BUS } MotorCurrentKind;

enum
{
    MOTOR_VALID_POSITION = 1u << 0,
    MOTOR_VALID_VELOCITY = 1u << 1,
    MOTOR_VALID_CURRENT = 1u << 2,
    MOTOR_VALID_TORQUE = 1u << 3,
    MOTOR_VALID_TEMPERATURE = 1u << 4,
    MOTOR_VALID_FAULT = 1u << 5,
};

typedef struct
{
    uint32_t timestamp_ms; // 最近接受反馈的HAL毫秒时间戳，不能当各稀疏字段的共同采样时刻。
    uint32_t valid; // MOTOR_VALID_*有效位；online不能代替逐字段有效性。
    float position_rad; // rad，P630转子/主动MG输出轴/J4310协议输出轴；依设备约定。
    float velocity_rad_s; // rad/s，与该设备位置坐标一致。
    float current_a; // A；先检查CURRENT有效位，再看current_kind。
    MotorCurrentKind current_kind; // 区分未知、转矩电流和母线电流，不可互换估算功率。
    float torque_nm; // N·m，仅协议及比例确认后有效，不是电流值。
    float temperature_c; // 摄氏度，具体温度传感器由设备定义。
    uint16_t fault_code; // 设备原始故障码，含义随协议不同。
    uint8_t raw[8]; // 最近原始CAN数据，供协议核对。
} MotorFeedback;

typedef struct
{
    MotorDeviceType type;
    uint16_t device_id;
    uint16_t feedback_id;
    uint8_t bus; // 物理总线1/2/3（CAN1/2/3），同一节点数字在不同总线不冲突。
    bool configured; // 身份ID可用，不表示完整机械/PID参数或输出授权。
    bool isolated; // 对应主动应用尚未完整接入时为真。
    bool online; // 最近帧未超调用方期限，不代表设备已使能/无故障。
    uint32_t capabilities; // 该协议支持的字段，实际可用字段仍看feedback.valid。
    uint32_t frames; // 被接受的反馈帧数，用于区分从未收到与时间戳0。
    MotorFeedback feedback;
} MotorDeviceStatus;

extern MotorDeviceStatus mc02_motors[MOTOR_DEVICE_COUNT];

// 调用方在 MCU 中屏蔽中断后发布/读取，PC 测试可直接调用。
void MotorManagerPublish(uint8_t bus, uint16_t feedback_id, const MotorFeedback *feedback);
MotorDeviceStatus MotorManagerRead(MotorDevice device, uint32_t now_ms, uint32_t timeout_ms);
bool MotorManagerConfigValid(void);
