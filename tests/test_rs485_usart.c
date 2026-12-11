/**
 * @file test_rs485_usart.c
 * @brief USART/RS485收发与UART错误恢复的主机回归。
 * @details
 * 由tests/run_offline_tests.py选择编译执行，合成物理参数只在fixtures/；通过不代表实车已验收。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include "bsp_usart.h"

static unsigned rx_arms;
static unsigned dma_tx_calls;
static unsigned it_tx_calls;
static unsigned blocking_tx_calls;
static HAL_StatusTypeDef dma_result = HAL_OK;
static bool expect_guard;
static const uint8_t *tx_buffer;
static uint16_t tx_size;
static uint32_t irq_mask;

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart, uint8_t *buf, uint16_t size)
{
    assert(buf != NULL && size > 0u);
    uart->RxState = HAL_UART_STATE_BUSY_RX;
    uart->ErrorCode = 0u;
    uart->hdmarx->interrupts |= DMA_IT_HT;
    ++rx_arms;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *uart, const uint8_t *buf, uint16_t size)
{
    assert(!expect_guard || irq_mask == 1u);
    ++dma_tx_calls;
    if (uart->gState != HAL_UART_STATE_READY)
        return HAL_BUSY;
    if (dma_result != HAL_OK)
        return dma_result;
    uart->gState = HAL_UART_STATE_BUSY_TX;
    tx_buffer = buf;
    tx_size = size;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart, const uint8_t *buf, uint16_t size)
{
    assert(uart != NULL && buf != NULL && size > 0u);
    ++it_tx_calls;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, const uint8_t *buf, uint16_t size, uint32_t timeout)
{
    assert(uart != NULL && buf != NULL && size > 0u && timeout == 100u);
    ++blocking_tx_calls;
    return HAL_OK;
}

uint32_t __get_PRIMASK(void)
{
    return irq_mask;
}

void __disable_irq(void)
{
    irq_mask = 1u;
}

void __set_PRIMASK(uint32_t mask)
{
    irq_mask = mask;
}

static USARTInstance *rs485;
static unsigned rx_events;
static uint16_t rx_size;
static uint8_t rx_first_byte;

static void ReceiveEvent(void)
{
    ++rx_events;
    rx_size = rs485->recv_size;
    if (rx_size != 0u)
        rx_first_byte = rs485->recv_buff[0];
}

int main(void)
{
    USART_TypeDef rs485_registers = {.CR3 = USART_CR3_DEM};
    USART_TypeDef uart_registers = {0};
    DMA_HandleTypeDef rs485_rx = {0};
    DMA_HandleTypeDef rs485_tx = {0};
    DMA_HandleTypeDef uart_rx = {0};
    DMA_HandleTypeDef uart_tx = {0};
    UART_HandleTypeDef rs485_uart = {
        .Instance = &rs485_registers, .hdmarx = &rs485_rx,
        .hdmatx = &rs485_tx, .gState = HAL_UART_STATE_READY,
    };
    UART_HandleTypeDef ordinary_uart = {
        .Instance = &uart_registers, .hdmarx = &uart_rx,
        .hdmatx = &uart_tx, .gState = HAL_UART_STATE_READY,
    };
    USART_Init_Config_s config = {
        .usart_handle = &rs485_uart, .recv_buff_size = 16u, .module_callback = ReceiveEvent,
    };
    rs485 = USARTRegister(&config);
    config.usart_handle = &ordinary_uart;
    config.module_callback = NULL;
    USARTInstance *ordinary = USARTRegister(&config);
    assert(rx_arms == 2u && (rs485_rx.interrupts & DMA_IT_HT) == 0u);
    assert(!USARTIsReady(NULL));
    assert(USARTIsReady(rs485) && rs485_uart.RxState == HAL_UART_STATE_BUSY_RX);

    uint8_t payload[] = {0xB1, 0xF2};
    uint8_t other[] = {0x1C};
    expect_guard = true;
    assert(USARTTryRS485Send(NULL, payload, sizeof(payload)) == USART_RS485_TX_ERROR);
    assert(USARTTryRS485Send(rs485, NULL, sizeof(payload)) == USART_RS485_TX_ERROR);
    assert(USARTTryRS485Send(rs485, payload, 0u) == USART_RS485_TX_ERROR);
    assert(USARTTryRS485Send(ordinary, payload, sizeof(payload)) == USART_RS485_TX_ERROR);
    rs485_uart.hdmatx = NULL;
    assert(USARTTryRS485Send(rs485, payload, sizeof(payload)) == USART_RS485_TX_ERROR);
    rs485_uart.hdmatx = &rs485_tx;
    rs485_tx.Init.Mode = DMA_CIRCULAR;
    assert(USARTTryRS485Send(rs485, payload, sizeof(payload)) == USART_RS485_TX_ERROR);
    rs485_tx.Init.Mode = DMA_NORMAL;
    rs485_tx.Init.MemDataAlignment = 1u;
    assert(USARTTryRS485Send(rs485, payload, sizeof(payload)) == USART_RS485_TX_ERROR);
    rs485_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    assert(dma_tx_calls == 0u);

    assert(USARTTryRS485Send(rs485, payload, sizeof(payload)) == USART_RS485_TX_ACCEPTED);
    assert(dma_tx_calls == 1u && irq_mask == 0u);
    assert(!USARTIsReady(rs485) && rs485_uart.RxState == HAL_UART_STATE_BUSY_RX && rx_arms == 2u);
    assert(tx_buffer == payload && tx_size == sizeof(payload));
    irq_mask = 1u;
    assert(USARTTryRS485Send(rs485, other, sizeof(other)) == USART_RS485_TX_BUSY);
    assert(dma_tx_calls == 2u && irq_mask == 1u && tx_buffer == payload);

    rs485_uart.gState = HAL_UART_STATE_READY; // Model HAL's UART-TC interrupt.
    assert(USARTIsReady(rs485));
    dma_result = HAL_ERROR;
    assert(USARTTryRS485Send(rs485, other, sizeof(other)) == USART_RS485_TX_ERROR);
    assert(dma_tx_calls == 3u && irq_mask == 1u && USARTIsReady(rs485));
    irq_mask = 0u;
    dma_result = HAL_OK;

    rs485->recv_buff[0] = 0x45;
    HAL_UARTEx_RxEventCallback(&rs485_uart, 3u);
    assert(rx_events == 1u && rx_size == 3u && rx_first_byte == 0x45 && rx_arms == 3u);
    HAL_UARTEx_RxEventCallback(&rs485_uart, 17u);
    assert(rx_events == 2u && rx_size == 0u && rx_arms == 4u);
    rs485_uart.ErrorCode = HAL_UART_ERROR_FE | HAL_UART_ERROR_ORE;
    HAL_UART_ErrorCallback(&rs485_uart);
    assert(rx_arms == 5u && USARTIsReady(rs485));
    assert(rs485_uart.ErrorCode == 0u && rs485->error_count == 1u);
    assert(rs485->last_error == (HAL_UART_ERROR_FE | HAL_UART_ERROR_ORE));
    assert(ordinary->error_count == 0u && ordinary->last_error == 0u);

    expect_guard = false;
    USARTSend(ordinary, payload, sizeof(payload), USART_TRANSFER_BLOCKING);
    USARTSend(ordinary, payload, sizeof(payload), USART_TRANSFER_IT);
    USARTSend(ordinary, payload, sizeof(payload), USART_TRANSFER_DMA);
    assert(blocking_tx_calls == 1u && it_tx_calls == 1u && dma_tx_calls == 4u);
    puts("RS485 USART tests passed");
    return 0;
}

HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart) { uart->RxState = HAL_UART_STATE_READY; return HAL_OK; }
