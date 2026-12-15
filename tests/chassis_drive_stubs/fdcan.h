/**
 * @file fdcan.h
 * @brief 主机测试使用的fdcan.h接口替身。
 * @details
 * 仅提供目标模块在PC编译所需的最小声明/行为，不是STM32驱动或实物时序实现。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-15
 */
#pragma once

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

enum { HAL_OK, HAL_ERROR };

typedef struct {
    struct { uint32_t StdFiltersNbr; } Init;
    uint32_t ErrorCode;
} FDCAN_HandleTypeDef;

extern FDCAN_HandleTypeDef hfdcan1, hfdcan2, hfdcan3;

typedef struct {
    uint32_t Identifier, IdType, TxFrameType, DataLength;
    uint32_t ErrorStateIndicator, BitRateSwitch, FDFormat, TxEventFifoControl, MessageMarker;
} FDCAN_TxHeaderTypeDef;

typedef struct {
    uint32_t Identifier, IdType, RxFrameType, DataLength;
} FDCAN_RxHeaderTypeDef;

typedef struct {
    uint32_t FilterIndex, FilterType, FilterConfig, FilterID1, FilterID2, IdType, IsCalibrationMsg;
} FDCAN_FilterTypeDef;

enum {
    FDCAN_DLC_BYTES_0 = 0U << 16, FDCAN_DLC_BYTES_1 = 1U << 16, FDCAN_DLC_BYTES_2 = 2U << 16,
    FDCAN_DLC_BYTES_3 = 3U << 16, FDCAN_DLC_BYTES_4 = 4U << 16, FDCAN_DLC_BYTES_5 = 5U << 16,
    FDCAN_DLC_BYTES_6 = 6U << 16, FDCAN_DLC_BYTES_7 = 7U << 16, FDCAN_DLC_BYTES_8 = 8U << 16,
};

enum {
    FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, FDCAN_ESI_ACTIVE, FDCAN_BRS_OFF,
    FDCAN_CLASSIC_CAN, FDCAN_NO_TX_EVENTS, FDCAN_FILTER_DUAL,
    FDCAN_FILTER_TO_RXFIFO0, FDCAN_FILTER_TO_RXFIFO1, FDCAN_RX_FIFO0, FDCAN_RX_FIFO1,
    FDCAN_RX_FIFO_BLOCKING, FDCAN_RX_FIFO_OVERWRITE, FDCAN_REJECT, FDCAN_REJECT_REMOTE,
};

enum {
    FDCAN_IT_RX_FIFO0_NEW_MESSAGE = 1U << 0,
    FDCAN_IT_RX_FIFO0_FULL = 1U << 1,
    FDCAN_IT_RX_FIFO0_WATERMARK = 1U << 2,
    FDCAN_IT_RX_FIFO0_MESSAGE_LOST = 1U << 3,
    FDCAN_IT_RX_FIFO1_NEW_MESSAGE = 1U << 4,
    FDCAN_IT_RX_FIFO1_FULL = 1U << 5,
    FDCAN_IT_RX_FIFO1_WATERMARK = 1U << 6,
    FDCAN_IT_RX_FIFO1_MESSAGE_LOST = 1U << 7,
    FDCAN_IT_BUS_OFF = 1U << 8,
};

uint32_t HAL_GetTick(void);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t mask);

int HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *can, const FDCAN_FilterTypeDef *filter);
int HAL_FDCAN_ConfigRxFifoOverwrite(FDCAN_HandleTypeDef *can, uint32_t fifo, uint32_t mode);
int HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *can, uint32_t non_matching_std,
                                  uint32_t non_matching_ext, uint32_t remote_std, uint32_t remote_ext);
int HAL_FDCAN_Start(FDCAN_HandleTypeDef *can);
int HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *can, uint32_t interrupts, uint32_t buffer);
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *can);
int HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *can, FDCAN_TxHeaderTypeDef *header, uint8_t *data);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *can, uint32_t fifo);
int HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *can, uint32_t fifo, FDCAN_RxHeaderTypeDef *header,
                           uint8_t *data);
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *can, uint32_t interrupts);
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *can, uint32_t interrupts);

typedef struct { uint32_t TxErrorCnt, RxErrorCnt; } FDCAN_ErrorCountersTypeDef;
int HAL_FDCAN_Stop(FDCAN_HandleTypeDef *can);
int HAL_FDCAN_GetErrorCounters(FDCAN_HandleTypeDef *can, FDCAN_ErrorCountersTypeDef *counters);
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *can, uint32_t interrupts);

typedef struct { uint32_t BusOff; } FDCAN_ProtocolStatusTypeDef;
int HAL_FDCAN_GetProtocolStatus(FDCAN_HandleTypeDef *can, FDCAN_ProtocolStatusTypeDef *status);

int HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *can, uint32_t buffers);
