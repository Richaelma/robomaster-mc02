/**
 * @file master_process.h
 * @brief 主机测试使用的master_process.h接口替身。
 * @details
 * 仅提供目标模块在PC编译所需的最小声明/行为，不是STM32驱动或实物时序实现。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#pragma once

/* Chassis tests do not use these fields of robot_def.h. */
typedef int Enemy_Color_e;
typedef int Bullet_Speed_e;
