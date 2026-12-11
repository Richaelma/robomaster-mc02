/**
 * @file main.h
 * @brief 主机测试使用的main.h接口替身。
 * @details
 * 仅提供目标模块在PC编译所需的最小声明/行为，不是STM32驱动或实物时序实现。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#ifndef INS_TEST_MAIN_H
#define INS_TEST_MAIN_H
#include <stdint.h>
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct { unsigned instance; } SPI_HandleTypeDef;
typedef struct { struct { uint32_t Period; } Init; } TIM_HandleTypeDef;
#define GPIO_PIN_RESET 0u
#define GPIO_PIN_SET 1u
#define CS2_ACCEL_GPIO_Port ((void *)1)
#define CS2_GYRO_GPIO_Port ((void *)2)
#define CS2_ACCEL_Pin 1u
#define CS2_GYRO_Pin 2u
#define TIM_CHANNEL_4 4u
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *, uint8_t *, uint8_t *, uint16_t, uint32_t);
void HAL_GPIO_WritePin(void *, uint16_t, uint32_t);
uint32_t HAL_GetTick(void);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *, uint32_t);
void TestSetCompare(TIM_HandleTypeDef *, uint32_t, uint32_t);
#define __HAL_TIM_SetCompare(handle, channel, value) TestSetCompare(handle, channel, value)
#endif
