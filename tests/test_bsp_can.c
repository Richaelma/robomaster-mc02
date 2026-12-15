/**
 * @file test_bsp_can.c
 * @brief 真实CAN BSP登记、FIFO分发、错误和恢复的主机回归。
 * @details
 * 由tests/run_offline_tests.py选择编译执行，合成物理参数只在fixtures/；通过不代表实车已验收。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-15
 */
#include <assert.h>
#include <stdio.h>
#include "bsp_can.h"

FDCAN_HandleTypeDef hfdcan1 = {.Init.StdFiltersNbr = 2};
FDCAN_HandleTypeDef hfdcan2 = {.Init.StdFiltersNbr = 14};
FDCAN_HandleTypeDef hfdcan3 = {.Init.StdFiltersNbr = 14};
static unsigned fifo_count, received, filters, starts, stops, aborts;
static uint8_t filter_fails, bus_off[3], start_fails;
static uint8_t irq_mask;
static FDCAN_HandleTypeDef *notify_fail;
static FDCAN_HandleTypeDef *last_rx_bus;
static uint32_t dlc = FDCAN_DLC_BYTES_8;

uint32_t __get_PRIMASK(void) { return irq_mask; }
void __disable_irq(void) { irq_mask = 1; }
void __set_PRIMASK(uint32_t mask) { irq_mask = mask; }
static int BusOf(FDCAN_HandleTypeDef *can)
{
    return can == &hfdcan1 ? 0 : can == &hfdcan2 ? 1 : 2;
}
float DWT_GetTimeline_ms(void) { return 0; }
int HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *can, const FDCAN_FilterTypeDef *filter)
{
    assert(filter->FilterIndex < can->Init.StdFiltersNbr);
    ++filters;
    return filter_fails ? HAL_ERROR : HAL_OK;
}
int HAL_FDCAN_ConfigRxFifoOverwrite(FDCAN_HandleTypeDef *can, uint32_t fifo, uint32_t mode)
{
    assert((can == &hfdcan1 || can == &hfdcan2 || can == &hfdcan3) &&
           (fifo == FDCAN_RX_FIFO0 || fifo == FDCAN_RX_FIFO1) &&
           mode == FDCAN_RX_FIFO_BLOCKING);
    return HAL_OK;
}
int HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *can, uint32_t a, uint32_t b, uint32_t c, uint32_t d)
{ (void)can; (void)a; (void)b; (void)c; (void)d; return HAL_OK; }
int HAL_FDCAN_Start(FDCAN_HandleTypeDef *can) { ++starts; if (start_fails) { start_fails = 0; return HAL_ERROR; } bus_off[BusOf(can)] = 0; return HAL_OK; }
int HAL_FDCAN_Stop(FDCAN_HandleTypeDef *can) { (void)can; ++stops; return HAL_OK; }
int HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *can, uint32_t interrupts, uint32_t buffer)
{
    (void)interrupts; (void)buffer;
    if (can == notify_fail)
        return HAL_ERROR;
    return HAL_OK;
}
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *can) { (void)can; return 0; }
int HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *can, FDCAN_TxHeaderTypeDef *header, uint8_t *data)
{ (void)can; (void)header; (void)data; return HAL_ERROR; }
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *can, uint32_t fifo)
{ (void)can; (void)fifo; return fifo_count; }
int HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *can, uint32_t fifo, FDCAN_RxHeaderTypeDef *header, uint8_t *data)
{
    (void)can; (void)fifo;
    *header = (FDCAN_RxHeaderTypeDef){.Identifier = 0x201, .IdType = FDCAN_STANDARD_ID,
                                   .RxFrameType = FDCAN_DATA_FRAME, .DataLength = dlc};
    memset(data, 0x5a, 64);
    --fifo_count;
    return HAL_OK;
}
int HAL_FDCAN_GetErrorCounters(FDCAN_HandleTypeDef *can, FDCAN_ErrorCountersTypeDef *counters)
{ (void)can; *counters = (FDCAN_ErrorCountersTypeDef){.TxErrorCnt = 3, .RxErrorCnt = 5}; return HAL_OK; }
static void Receive(CANInstance *instance)
{
    assert(instance->rx_len == 8 && instance->rx_buff[7] == 0x5a);
    last_rx_bus = instance->can_handle;
    ++received;
}
int main(void)
{
    CAN_Init_Config_s config = {.can_handle = &hfdcan1, .tx_id = 1, .rx_id = 0x201,
                                .can_module_callback = Receive};

    assert(!CANRegister(NULL));
    assert(!CANTransmit(NULL, 0));
    CANSetDLC(NULL, 8);
    FDCAN_HandleTypeDef unknown = {0};
    CAN_Init_Config_s bad_config = {.can_handle = &unknown, .tx_id = 1, .rx_id = 0x201};
    assert(!CANRegister(&bad_config));
    CANInstance bad_instance = {.can_handle = &unknown};
    assert(!CANTransmit(&bad_instance, 0));
    CANSetDLC(&bad_instance, 8);
    HAL_FDCAN_RxFifo0Callback(&unknown, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    HAL_FDCAN_RxFifo1Callback(&unknown, FDCAN_IT_RX_FIFO1_NEW_MESSAGE);
    HAL_FDCAN_ErrorStatusCallback(&unknown, FDCAN_IT_BUS_OFF);

    notify_fail = &hfdcan2;
    CANServiceInit(); // Bus 2 notification fails after Start; roll it back and keep partial progress.
    assert(starts == 3 && stops == 1 && filters == 0);
    assert(mc02_can_diagnostics[0].started && !mc02_can_diagnostics[1].started &&
           mc02_can_diagnostics[2].started && mc02_can_diagnostics[1].init_errors == 1);
    notify_fail = NULL;
    CANServiceInit(); // Retry only the failed bus.
    assert(starts == 4 && mc02_can_diagnostics[1].started &&
           mc02_can_diagnostics[1].init_errors == 1);
    CANServiceInit();
    assert(starts == 4);

    CANInstance *first = CANRegister(&config);
    assert(first && starts == 4 && filters == 1);
    assert(!CANRegister(&config));
    config.rx_id++;
    filter_fails = 1;
    assert(!CANRegister(&config));
    filter_fails = 0;
    assert(CANRegister(&config));
    config.rx_id++;
    assert(!CANRegister(&config)); // Exactly two hardware filters, no off-by-one allocation.
    fifo_count = 3;
    HAL_FDCAN_RxFifo0Callback(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    assert(received == 3 && fifo_count == 0);
    dlc = 15u << 16;
    fifo_count = 1;
    HAL_FDCAN_RxFifo0Callback(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST);
    assert(received == 3 && mc02_can_diagnostics[0].invalid_frames == 1 &&
           mc02_can_diagnostics[0].rx_lost == 1);
    assert(!CANTransmit(first, 0));
    bus_off[0] = 1;
    HAL_FDCAN_ErrorStatusCallback(&hfdcan1, FDCAN_IT_BUS_OFF);
    assert(mc02_can_diagnostics[0].bus_off);
    assert(!CANTransmit(first, 0));
    start_fails = 1;
    CANServiceTask(); // Stop succeeds, first restart fails.
    CANServiceTask(); // Retry the restart without stopping an already stopped HAL.
    CANServiceTask(); // Observe the recovered hardware state.
    assert(starts == 6 && stops == 2 && aborts == 1 && !mc02_can_diagnostics[0].bus_off);
    assert(mc02_can_diagnostics[0].bus_off_events == 1 && mc02_can_diagnostics[0].tx_error_count == 3);

    bus_off[1] = 1;
    CANServiceTask(); // Poll observes bus-off before the error interrupt arrives.
    assert(mc02_can_diagnostics[1].bus_off_events == 1 && mc02_can_diagnostics[1].bus_off);
    HAL_FDCAN_ErrorStatusCallback(&hfdcan2, FDCAN_IT_BUS_OFF); // Late interrupt must not count twice.
    assert(mc02_can_diagnostics[1].bus_off_events == 1 && !mc02_can_diagnostics[1].bus_off);
    assert(starts == 7 && stops == 3 && aborts == 2);

    // Same RX ID on CAN2 and CAN3 is legal and dispatches only to the matching bus.
    CAN_Init_Config_s shared2 = {.can_handle = &hfdcan2, .tx_id = 2, .rx_id = 0x201,
                                 .can_module_callback = Receive};
    CAN_Init_Config_s shared3 = {.can_handle = &hfdcan3, .tx_id = 3, .rx_id = 0x201,
                                 .can_module_callback = Receive};
    assert(CANRegister(&shared2) && CANRegister(&shared3));
    assert(!CANRegister(&shared2)); // Same bus + same RX ID still rejected.
    const unsigned before = received;
    dlc = FDCAN_DLC_BYTES_8;
    fifo_count = 1;
    HAL_FDCAN_RxFifo0Callback(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    assert(received == before + 1 && last_rx_bus == &hfdcan2);
    fifo_count = 1;
    HAL_FDCAN_RxFifo0Callback(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    assert(received == before + 2 && last_rx_bus == &hfdcan3);
    puts("CAN registration, FIFO draining, invalid DLC, init retry, bus-off recovery passed");
    return 0;
}

int HAL_FDCAN_GetProtocolStatus(FDCAN_HandleTypeDef *can, FDCAN_ProtocolStatusTypeDef *status)
{ status->BusOff = bus_off[BusOf(can)]; return HAL_OK; }

int HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *can, uint32_t buffers)
{ (void)can; assert(buffers == 0xffffffffu); ++aborts; return HAL_OK; }
