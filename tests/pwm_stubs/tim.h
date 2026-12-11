/**
 * @file tim.h
 * @brief 主机测试使用的tim.h接口替身。
 * @details
 * 仅提供目标模块在PC编译所需的最小声明/行为，不是STM32驱动或实物时序实现。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#pragma once
#include <stdint.h>

typedef struct { uint32_t ARR, CCR[4]; } TIM_TypeDef;
typedef struct { TIM_TypeDef *Instance; struct { uint32_t Prescaler; } Init; uint32_t Channel; } TIM_HandleTypeDef;
typedef struct { uint32_t D2CFGR; } RCC_TypeDef;
extern TIM_TypeDef test_timer;
extern RCC_TypeDef test_rcc;
#define RCC (&test_rcc)
#define APB1PERIPH_BASE ((uintptr_t)&test_timer)
#define APB2PERIPH_BASE ((uintptr_t)&test_timer + 0x10000u)
#define RCC_D2CFGR_D2PPRE1 0x70u
#define RCC_D2CFGR_D2PPRE2 0x700u
#define IS_TIM_32B_COUNTER_INSTANCE(instance) (0)
#define __HAL_TIM_SetAutoreload(timer, value) ((timer)->Instance->ARR = (value))
#define __HAL_TIM_SetCompare(timer, channel, value) ((timer)->Instance->CCR[(channel) / 4] = (value))
enum { HAL_OK, HAL_ERROR };
uint32_t HAL_RCC_GetPCLK1Freq(void);
uint32_t HAL_RCC_GetPCLK2Freq(void);
int HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel);
int HAL_TIM_PWM_Stop(TIM_HandleTypeDef *timer, uint32_t channel);
int HAL_TIM_PWM_Start_DMA(TIM_HandleTypeDef *timer, uint32_t channel, uint32_t *data, uint32_t size);
