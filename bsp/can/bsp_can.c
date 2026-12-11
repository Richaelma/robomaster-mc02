/* Based on the YueLu CAN service. MC02 uses classic CAN on all three buses. */
#include "bsp_can.h"
#include "bsp_dwt.h"
#include <string.h>

static CANInstance instances[CAN_MX_REGISTER_CNT];
static uint8_t instance_count;
static uint8_t filter_count[DEVICE_CAN_CNT];
static uint8_t service_initialized;
static uint8_t recovery_pending[DEVICE_CAN_CNT];
static FDCAN_HandleTypeDef *const buses[] = {&hfdcan1, &hfdcan2, &hfdcan3};
volatile CANBusDiagnostics mc02_can_diagnostics[DEVICE_CAN_CNT];

static int BusIndex(FDCAN_HandleTypeDef *handle)
{
    for (unsigned i = 0; i < DEVICE_CAN_CNT; ++i)
        if (handle == buses[i])
            return (int)i;
    return -1;
}

void CANServiceInit(void)
{
    if (service_initialized)
        return;
    service_initialized = 1;
    const uint32_t interrupts = FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
                                FDCAN_IT_RX_FIFO1_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_MESSAGE_LOST |
                                FDCAN_IT_BUS_OFF;
    for (unsigned i = 0; i < DEVICE_CAN_CNT; ++i)
    {
        FDCAN_HandleTypeDef *can = buses[i];
        if (HAL_FDCAN_ConfigRxFifoOverwrite(can, FDCAN_RX_FIFO0, FDCAN_RX_FIFO_OVERWRITE) != HAL_OK ||
            HAL_FDCAN_ConfigRxFifoOverwrite(can, FDCAN_RX_FIFO1, FDCAN_RX_FIFO_OVERWRITE) != HAL_OK ||
            HAL_FDCAN_ConfigGlobalFilter(can, FDCAN_REJECT, FDCAN_REJECT,
                                        FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK ||
            HAL_FDCAN_Start(can) != HAL_OK ||
            HAL_FDCAN_ActivateNotification(can, interrupts, 0) != HAL_OK)
        {
            ++mc02_can_diagnostics[i].init_errors;
            continue;
        }
        mc02_can_diagnostics[i].started = 1;
    }
}

CANInstance *CANRegister(CAN_Init_Config_s *config)
{
    int bus = BusIndex(config->can_handle);
    if (bus < 0)
        return NULL;
    volatile CANBusDiagnostics *diagnostics = &mc02_can_diagnostics[bus];
    if (instance_count >= CAN_MX_REGISTER_CNT || config->rx_id > 0x7ffu || config->tx_id > 0x7ffu ||
        filter_count[bus] >= config->can_handle->Init.StdFiltersNbr)
    {
        ++diagnostics->registration_errors;
        return NULL;
    }
    for (unsigned i = 0; i < instance_count; ++i)
        if (instances[i].can_handle == config->can_handle && instances[i].rx_id == config->rx_id)
        {
            ++diagnostics->registration_errors;
            return NULL;
        }
    CANServiceInit();
    if (!diagnostics->started)
        return NULL;

    FDCAN_FilterTypeDef filter = {
        .FilterIndex = filter_count[bus],
        .FilterType = FDCAN_FILTER_DUAL,
        .FilterConfig = (config->tx_id & 1u) ? FDCAN_FILTER_TO_RXFIFO0 : FDCAN_FILTER_TO_RXFIFO1,
        .FilterID1 = config->rx_id,
        .FilterID2 = config->rx_id,
        .IdType = FDCAN_STANDARD_ID,
    };
    if (HAL_FDCAN_ConfigFilter(config->can_handle, &filter) != HAL_OK)
    {
        ++diagnostics->registration_errors;
        return NULL;
    }
    ++filter_count[bus];
    CANInstance *instance = &instances[instance_count++];
    instance->can_handle = config->can_handle;
    instance->tx_id = config->tx_id;
    instance->rx_id = config->rx_id;
    instance->id = config->id;
    instance->can_module_callback = config->can_module_callback;
    instance->txconf = (FDCAN_TxHeaderTypeDef){
        .Identifier = config->tx_id,
        .IdType = FDCAN_STANDARD_ID,
        .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength = FDCAN_DLC_BYTES_8,
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
        .BitRateSwitch = FDCAN_BRS_OFF,
        .FDFormat = FDCAN_CLASSIC_CAN,
        .TxEventFifoControl = FDCAN_NO_TX_EVENTS,
    };
    return instance;
}

uint8_t CANTransmit(CANInstance *instance, float timeout)
{
    int bus = BusIndex(instance->can_handle);
    volatile CANBusDiagnostics *diagnostics = &mc02_can_diagnostics[bus];
    if (diagnostics->bus_off || recovery_pending[bus])
    {
        ++diagnostics->tx_errors;
        return 0;
    }
    float start = timeout > 0.0f ? DWT_GetTimeline_ms() : 0.0f;
    while (HAL_FDCAN_GetTxFifoFreeLevel(instance->can_handle) == 0)
    {
        if (timeout <= 0.0f || DWT_GetTimeline_ms() - start >= timeout)
        {
            ++diagnostics->tx_errors;
            return 0;
        }
    }
    if (HAL_FDCAN_AddMessageToTxFifoQ(instance->can_handle, &instance->txconf, instance->tx_buff) != HAL_OK)
    {
        ++diagnostics->tx_errors;
        return 0;
    }
    return 1;
}

void CANSetDLC(CANInstance *instance, uint8_t length)
{
    if (length > 8u)
    {
        ++mc02_can_diagnostics[BusIndex(instance->can_handle)].tx_errors;
        return;
    }
    instance->txconf.DataLength = DLC_LookUp_Table[length];
}

static void ReceiveFIFO(FDCAN_HandleTypeDef *can, uint32_t fifo)
{
    volatile CANBusDiagnostics *diagnostics = &mc02_can_diagnostics[BusIndex(can)];
    FDCAN_RxHeaderTypeDef header;
    /* HAL copies the full DLC before this layer can reject non-classic frames. */
    uint8_t data[64];
    while (HAL_FDCAN_GetRxFifoFillLevel(can, fifo))
    {
        if (HAL_FDCAN_GetRxMessage(can, fifo, &header, data) != HAL_OK)
        {
            ++diagnostics->rx_errors;
            break;
        }
        uint32_t size = (header.DataLength >> 16) & 0xfu;
        if (header.IdType != FDCAN_STANDARD_ID || header.RxFrameType != FDCAN_DATA_FRAME || size > 8u)
        {
            ++diagnostics->invalid_frames;
            continue;
        }
        ++diagnostics->rx_frames;
        for (unsigned i = 0; i < instance_count; ++i)
        {
            CANInstance *instance = &instances[i];
            if (instance->can_handle == can && instance->rx_id == header.Identifier)
            {
                instance->rx_len = (uint8_t)size;
                memcpy(instance->rx_buff, data, size);
                if (instance->can_module_callback)
                    instance->can_module_callback(instance);
                break;
            }
        }
    }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *can, uint32_t interrupts)
{
    if (interrupts & FDCAN_IT_RX_FIFO0_MESSAGE_LOST)
        ++mc02_can_diagnostics[BusIndex(can)].rx_lost;
    ReceiveFIFO(can, FDCAN_RX_FIFO0);
}

void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *can, uint32_t interrupts)
{
    if (interrupts & FDCAN_IT_RX_FIFO1_MESSAGE_LOST)
        ++mc02_can_diagnostics[BusIndex(can)].rx_lost;
    ReceiveFIFO(can, FDCAN_RX_FIFO1);
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *can, uint32_t interrupts)
{
    int bus = BusIndex(can);
    volatile CANBusDiagnostics *diagnostics = &mc02_can_diagnostics[bus];
    FDCAN_ProtocolStatusTypeDef status;
    if ((interrupts & FDCAN_IT_BUS_OFF) && HAL_FDCAN_GetProtocolStatus(can, &status) == HAL_OK)
    {
        if (status.BusOff && !diagnostics->bus_off)
        {
            ++diagnostics->bus_off_events;
            recovery_pending[bus] = 1;
        }
        diagnostics->bus_off = status.BusOff;
    }
}

void HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef *can)
{
    volatile CANBusDiagnostics *diagnostics = &mc02_can_diagnostics[BusIndex(can)];
    diagnostics->last_hal_error = can->ErrorCode;
    ++diagnostics->rx_errors;
}

void CANServiceTask(void)
{
    for (unsigned i = 0; i < DEVICE_CAN_CNT; ++i)
    {
        if (!mc02_can_diagnostics[i].started)
            continue;
        FDCAN_ErrorCountersTypeDef counters;
        if (HAL_FDCAN_GetErrorCounters(buses[i], &counters) == HAL_OK)
        {
            mc02_can_diagnostics[i].tx_error_count = counters.TxErrorCnt;
            mc02_can_diagnostics[i].rx_error_count = counters.RxErrorCnt;
        }
        FDCAN_ProtocolStatusTypeDef status;
        if (HAL_FDCAN_GetProtocolStatus(buses[i], &status) == HAL_OK)
            mc02_can_diagnostics[i].bus_off = status.BusOff;
        if (recovery_pending[i])
        {
            ++mc02_can_diagnostics[i].recovery_attempts;
            /* Cancel pre-fault commands before initiating ISO bus-off recovery. */
            if (recovery_pending[i] == 1u)
            {
                HAL_FDCAN_AbortTxRequest(buses[i], 0xffffffffu);
                if (HAL_FDCAN_Stop(buses[i]) == HAL_OK)
                    recovery_pending[i] = 2;
            }
            if (recovery_pending[i] == 2u && HAL_FDCAN_Start(buses[i]) == HAL_OK)
                recovery_pending[i] = 0;
        }
    }
}
