/**
 * @file safety.c
 * @brief 系统严重故障及底盘四轮整体联锁。
 * @details
 * Chassis以5 ms提交健康/停止/运行请求，驱动在入队前再检查系统许可。
 * 严重故障只复位解除，CAN2/CAN3设备级锁存由各驱动/应用维护。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include "safety.h"

volatile SafetyStatus mc02_safety = {.wheel_fault_latched = true};

/**
 * @brief 累加系统严重故障并撤销底盘使能。
 * @note 初始化/任务/fatal等路径调用；不清已有位，正常运行无软件清系统故障接口。
 */
void SafetyLatchCritical(uint32_t faults)
{
    mc02_safety.critical_faults |= faults;
    mc02_safety.chassis_enabled = false;
}

/**
 * @brief 查询系统严重故障是否为空。
 * @note 驱动使用的全局门；不检查某一设备是否在线，也不把底盘状态强加给CAN2/CAN3。
 */
bool SafetySystemReady(void)
{
    return mc02_safety.critical_faults == 0;
}

/**
 * @brief 更新四轮在线掩码、故障锁存和底盘输出许可。
 * @note Chassis 5 ms调用，故障优先于同周期清除，只有全轮健康且明确停止回中才可解锁。
 */
bool SafetyUpdateChassis(uint8_t online_mask, bool drive_fault, bool clear_requested,
                         bool drive_requested)
{
    mc02_safety.wheel_online_mask = online_mask;
    if (online_mask != 0x0fu || drive_fault)
        mc02_safety.wheel_fault_latched = true;
    else if (clear_requested)
        mc02_safety.wheel_fault_latched = false;
    mc02_safety.chassis_enabled = drive_requested && !mc02_safety.wheel_fault_latched &&
                                  SafetySystemReady();
    return mc02_safety.chassis_enabled;
}
