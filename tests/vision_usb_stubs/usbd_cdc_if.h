/**
 * @file usbd_cdc_if.h
 * @brief 主机测试使用的usbd_cdc_if.h接口替身。
 * @details
 * 仅提供目标模块在PC编译所需的最小声明/行为，不是STM32驱动或实物时序实现。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#pragma once

#include <stdint.h>

#define USBD_STATE_CONFIGURED 3u
#define USBD_OK 0u

typedef struct
{
    void *pClassData;
    uint8_t dev_state;
} USBD_HandleTypeDef;

typedef struct
{
    uint32_t TxState;
} USBD_CDC_HandleTypeDef;

uint8_t CDC_Transmit_HS(uint8_t *buffer, uint16_t length);
