/**
 * @file safety.h
 * @brief 系统故障位和底盘联锁状态接口。
 * @details
 * SafetySystemReady只检查critical_faults，不等同于底盘/云台/发射已允许运动。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

enum
{
    SAFETY_FAULT_REGISTRATION = 1u << 0,
    SAFETY_FAULT_TASK_CREATION = 1u << 1,
    SAFETY_FAULT_ALLOCATION = 1u << 2,
    SAFETY_FAULT_STACK = 1u << 3,
    SAFETY_FAULT_ASSERT = 1u << 4,
    SAFETY_FAULT_WATCHDOG = 1u << 5,
};

typedef struct
{
    uint32_t critical_faults; // 系统严重故障锁存位，正常清除需复位。
    uint8_t wheel_online_mask;
    bool wheel_fault_latched; // 底盘四轮整体故障，健康且明确人工停止回中才解除。
    bool chassis_enabled; // 底盘最终应用许可，不用于授权CAN2/CAN3。
} SafetyStatus;

extern volatile SafetyStatus mc02_safety;

// 系统级严重故障只能通过复位解除，四轮故障通过在线人工停止且回中解除。
void SafetyLatchCritical(uint32_t faults);
bool SafetySystemReady(void);
bool SafetyUpdateChassis(uint8_t online_mask, bool drive_fault, bool clear_requested,
                         bool drive_requested);
