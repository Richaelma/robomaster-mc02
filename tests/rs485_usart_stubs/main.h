/**
 * @file main.h
 * @brief 主机测试使用的main.h接口替身。
 * @details
 * 仅提供目标模块在PC编译所需的最小声明/行为，不是STM32驱动或实物时序实现。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#ifndef TEST_RS485_USART_MAIN_H
#define TEST_RS485_USART_MAIN_H

#include <stdint.h>

typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef enum
{
    HAL_UART_STATE_RESET = 0x00,
    HAL_UART_STATE_READY = 0x20,
    HAL_UART_STATE_BUSY_TX = 0x21,
    HAL_UART_STATE_BUSY_RX = 0x22,
} HAL_UART_StateTypeDef;

typedef struct
{
    uint32_t CR3;
} USART_TypeDef;

typedef struct
{
    struct
    {
        uint32_t Mode;
        uint32_t MemDataAlignment;
        uint32_t PeriphDataAlignment;
    } Init;
    uint32_t interrupts;
} DMA_HandleTypeDef;

typedef struct
{
    USART_TypeDef *Instance;
    DMA_HandleTypeDef *hdmarx;
    DMA_HandleTypeDef *hdmatx;
    HAL_UART_StateTypeDef gState;
    HAL_UART_StateTypeDef RxState;
    uint32_t ErrorCode;
} UART_HandleTypeDef;

#define HAL_UART_ERROR_FE (1u << 2)
#define HAL_UART_ERROR_ORE (1u << 3)
#define USART_CR3_DEM (1u << 14)
#define DMA_NORMAL 0u
#define DMA_CIRCULAR 1u
#define DMA_MDATAALIGN_BYTE 0u
#define DMA_PDATAALIGN_BYTE 0u
#define DMA_IT_HT (1u << 3)
#define __HAL_DMA_DISABLE_IT(dma, mask) ((dma)->interrupts &= ~(mask))

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart, uint8_t *buf, uint16_t size);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *uart, const uint8_t *buf, uint16_t size);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, const uint8_t *buf, uint16_t size, uint32_t timeout);
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart, const uint8_t *buf, uint16_t size);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t mask);

#endif

HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart);
