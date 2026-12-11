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
    uint32_t timestamp_ms;
    uint32_t valid;
    float position_rad;
    float velocity_rad_s;
    float current_a;
    MotorCurrentKind current_kind;
    float torque_nm;
    float temperature_c;
    uint16_t fault_code;
    uint8_t raw[8];
} MotorFeedback;

typedef struct
{
    MotorDeviceType type;
    uint16_t device_id;
    uint16_t feedback_id;
    uint8_t bus;
    bool configured;
    bool isolated;
    bool online;
    uint32_t capabilities;
    uint32_t frames;
    MotorFeedback feedback;
} MotorDeviceStatus;

extern MotorDeviceStatus mc02_motors[MOTOR_DEVICE_COUNT];

// 调用方在 MCU 中屏蔽中断后发布/读取，PC 测试可直接调用。
void MotorManagerPublish(uint8_t bus, uint16_t feedback_id, const MotorFeedback *feedback);
MotorDeviceStatus MotorManagerRead(MotorDevice device, uint32_t now_ms, uint32_t timeout_ms);
bool MotorManagerConfigValid(void);
