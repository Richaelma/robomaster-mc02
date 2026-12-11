/**
 * @file bsp_log.h
 * @brief 主机测试使用的bsp_log.h接口替身。
 * @details
 * 仅提供目标模块在PC编译所需的最小声明/行为，不是STM32驱动或实物时序实现。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#pragma once

void StubLog(const char *format, ...);
#define LOGINFO StubLog
#define LOGWARNING StubLog
#define LOGERROR StubLog
