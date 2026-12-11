/**
 * @file main.h
 * @brief 主机测试使用的main.h接口替身。
 * @details
 * 仅提供目标模块在PC编译所需的最小声明/行为，不是STM32驱动或实物时序实现。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#ifndef TEST_VTM_MAIN_H
#define TEST_VTM_MAIN_H

#include <stdint.h>

#define UNUSED(value) ((void)(value))

typedef struct
{
    uint8_t placeholder;
} UART_HandleTypeDef;

uint32_t HAL_GetTick(void);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t mask);

#endif
