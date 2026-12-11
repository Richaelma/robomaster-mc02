/**
 * @file task.h
 * @brief 主机测试使用的task.h接口替身。
 * @details
 * 仅提供目标模块在PC编译所需的最小声明/行为，不是STM32驱动或实物时序实现。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#pragma once

#include "FreeRTOS.h"

TickType_t xTaskGetTickCount(void);
