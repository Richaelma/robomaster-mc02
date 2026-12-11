/**
 * @file j4310_bench_main.c
 * @brief 独立J4310经典CAN只收诊断入口。
 * @details
 * 独立BENCH=j4310构建，不链接整车控制任务；身份/量程须读回，不发送FC、FD、FE或运动目标。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include "stm32h7xx_hal.h"
#include "dm_feedback.h"

#if !defined(MC02_J4310_BENCH_MASTER_ID) || !defined(MC02_J4310_BENCH_NODE_ID)
#error "Select the bench feedback Master ID and node ID explicitly"
#endif
#if defined(MC02_J4310_BENCH_PMAX) || defined(MC02_J4310_BENCH_VMAX) || defined(MC02_J4310_BENCH_TMAX)
#if !defined(MC02_J4310_BENCH_PMAX) || !defined(MC02_J4310_BENCH_VMAX) || !defined(MC02_J4310_BENCH_TMAX)
#error "All three measured limits are required for scaling bench feedback"
#endif
#endif

_Static_assert((uint32_t)MC02_J4310_BENCH_MASTER_ID <= 0x7FFU, "Expected an 11-bit Master ID");
_Static_assert((uint32_t)MC02_J4310_BENCH_NODE_ID <= 0x7FFU, "Expected an 11-bit device CAN ID");
_Static_assert(HSE_VALUE == 24000000U, "Bench CAN timing is based on the MC02 24 MHz HSE");

enum { FEEDBACK_TIMEOUT_MS = 100U, CAN_STATUS_PERIOD_MS = 100U };

typedef enum
{
    J4310_BENCH_BOOT,
    J4310_BENCH_CLOCK_ERROR,
    J4310_BENCH_CAN_ERROR,
    J4310_BENCH_MONITORING,
} J4310BenchState;

typedef struct
{
    J4310BenchState state;
    uint32_t candidate_frames;
    uint32_t ambiguous_frames;
    uint32_t rejected_frames;
    uint32_t fifo_loss_events;
    uint32_t hal_receive_errors;
    FDCAN_ProtocolStatusTypeDef can_status;
    FDCAN_ErrorCountersTypeDef can_errors;
    uint32_t last_feedback_ms;
    uint8_t feedback_recent;
    uint8_t last_matching_data[DM_FEEDBACK_LENGTH];
    DmFeedback last_feedback;
} J4310BenchDiagnostics;

/* Read this symbol from a debugger. The bench application has no output transport. */
volatile J4310BenchDiagnostics J4310_Bench;

static const DmFeedbackConfig feedback_config = {
    .master_id = MC02_J4310_BENCH_MASTER_ID,
    .device_can_id = MC02_J4310_BENCH_NODE_ID,
#ifdef MC02_J4310_BENCH_PMAX
    .position_limit_rad = MC02_J4310_BENCH_PMAX,
    .velocity_limit_rad_s = MC02_J4310_BENCH_VMAX,
    .torque_limit_nm = MC02_J4310_BENCH_TMAX,
#endif
};

static FDCAN_HandleTypeDef can3 = {
    .Instance = FDCAN3,
    .Init = {
        .FrameFormat = FDCAN_FRAME_CLASSIC,
        .Mode = FDCAN_MODE_BUS_MONITORING,
        .AutoRetransmission = DISABLE,
        .TransmitPause = DISABLE,
        .ProtocolException = ENABLE,
        .NominalPrescaler = 1,
        .NominalSyncJumpWidth = 3,
        .NominalTimeSeg1 = 17,
        .NominalTimeSeg2 = 6,
        .DataPrescaler = 1,
        .DataSyncJumpWidth = 3,
        .DataTimeSeg1 = 17,
        .DataTimeSeg2 = 6,
        .StdFiltersNbr = 1,
        .RxFifo0ElmtsNbr = 8,
        .RxFifo0ElmtSize = FDCAN_DATA_BYTES_64,
        .RxFifo1ElmtSize = FDCAN_DATA_BYTES_8,
        .RxBufferSize = FDCAN_DATA_BYTES_8,
        .TxBuffersNbr = 0,
        .TxFifoQueueElmtsNbr = 0,
        .TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION,
        .TxElmtSize = FDCAN_DATA_BYTES_8,
    },
};

void SysTick_Handler(void)
{
    HAL_IncTick();
}

static void ConfigureCanPins(void)
{
    __HAL_RCC_GPIOD_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_SET);
    GPIO_InitTypeDef tx_idle = {
        .Pin = GPIO_PIN_13,
        .Mode = GPIO_MODE_OUTPUT_PP,
        .Speed = GPIO_SPEED_FREQ_LOW,
    };
    HAL_GPIO_Init(GPIOD, &tx_idle);

    GPIO_InitTypeDef receive = {
        .Pin = GPIO_PIN_12,
        .Mode = GPIO_MODE_AF_PP,
        .Speed = GPIO_SPEED_FREQ_LOW,
        .Alternate = GPIO_AF5_FDCAN3,
    };
    HAL_GPIO_Init(GPIOD, &receive);
}

static HAL_StatusTypeDef StartCanMonitor(void)
{
    __HAL_RCC_FDCAN_CLK_ENABLE();
    FDCAN_FilterTypeDef filter = {
        .IdType = FDCAN_STANDARD_ID,
        .FilterIndex = 0,
        .FilterType = FDCAN_FILTER_MASK,
        .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
        .FilterID1 = MC02_J4310_BENCH_MASTER_ID,
        .FilterID2 = 0x7FFU,
    };
    if (HAL_FDCAN_Init(&can3) != HAL_OK ||
        HAL_FDCAN_ConfigFilter(&can3, &filter) != HAL_OK ||
        HAL_FDCAN_ConfigGlobalFilter(&can3, FDCAN_REJECT, FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK ||
        (can3.Instance->CCCR & FDCAN_CCCR_MON) == 0U ||
        (can3.Instance->TXBC & (FDCAN_TXBC_NDTB | FDCAN_TXBC_TFQS)) != 0U)
        return HAL_ERROR;
    return HAL_FDCAN_Start(&can3);
}

static void ReadFeedback(void)
{
    FDCAN_RxHeaderTypeDef header;
    uint8_t data[64]; // The HAL copies the DLC byte count before the caller can validate it.
    if (HAL_FDCAN_GetRxMessage(&can3, FDCAN_RX_FIFO0, &header, data) != HAL_OK)
    {
        ++J4310_Bench.hal_receive_errors;
        return;
    }

    if (header.IdType != FDCAN_STANDARD_ID || header.RxFrameType != FDCAN_DATA_FRAME ||
        header.FDFormat != FDCAN_CLASSIC_CAN || header.DataLength != FDCAN_DLC_BYTES_8)
    {
        ++J4310_Bench.rejected_frames;
        return;
    }

    for (size_t i = 0; i < DM_FEEDBACK_LENGTH; ++i)
        J4310_Bench.last_matching_data[i] = data[i];

    DmFeedback feedback;
    switch (DmFeedbackDecode(&feedback_config, header.Identifier, data, DM_FEEDBACK_LENGTH, &feedback))
    {
    case DM_FEEDBACK_CANDIDATE:
        J4310_Bench.last_feedback = feedback;
        J4310_Bench.last_feedback_ms = HAL_GetTick();
        J4310_Bench.feedback_recent = 1U;
        ++J4310_Bench.candidate_frames;
        break;
    case DM_FEEDBACK_AMBIGUOUS:
        ++J4310_Bench.ambiguous_frames;
        break;
    case DM_FEEDBACK_REJECTED:
        ++J4310_Bench.rejected_frames;
        break;
    }
}

int main(void)
{
    const HAL_StatusTypeDef hal_status = HAL_Init();
    ConfigureCanPins();

    RCC_OscInitTypeDef hse = {
        .OscillatorType = RCC_OSCILLATORTYPE_HSE,
        .HSEState = RCC_HSE_ON,
        .PLL.PLLState = RCC_PLL_NONE,
    };
    if (hal_status != HAL_OK || HAL_RCC_OscConfig(&hse) != HAL_OK)
        J4310_Bench.state = J4310_BENCH_CLOCK_ERROR;
    else
    {
        __HAL_RCC_FDCAN_CONFIG(RCC_FDCANCLKSOURCE_HSE);
        J4310_Bench.state = StartCanMonitor() == HAL_OK ? J4310_BENCH_MONITORING : J4310_BENCH_CAN_ERROR;
    }

    while (J4310_Bench.state != J4310_BENCH_MONITORING)
        __WFI();

    uint32_t last_can_status_ms = HAL_GetTick();
    for (;;)
    {
        if (__HAL_FDCAN_GET_FLAG(&can3, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST))
        {
            __HAL_FDCAN_CLEAR_FLAG(&can3, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST);
            ++J4310_Bench.fifo_loss_events;
        }
        if (HAL_FDCAN_GetRxFifoFillLevel(&can3, FDCAN_RX_FIFO0) != 0U)
            ReadFeedback();
        const uint32_t now_ms = HAL_GetTick();
        if (J4310_Bench.feedback_recent && now_ms - J4310_Bench.last_feedback_ms >= FEEDBACK_TIMEOUT_MS)
            J4310_Bench.feedback_recent = 0U;
        if (now_ms - last_can_status_ms >= CAN_STATUS_PERIOD_MS)
        {
            FDCAN_ProtocolStatusTypeDef status;
            FDCAN_ErrorCountersTypeDef errors;
            HAL_FDCAN_GetProtocolStatus(&can3, &status);
            HAL_FDCAN_GetErrorCounters(&can3, &errors);
            last_can_status_ms = now_ms;
            J4310_Bench.can_status = status;
            J4310_Bench.can_errors = errors;
        }
    }
}
