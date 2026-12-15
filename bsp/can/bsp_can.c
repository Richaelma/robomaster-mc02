/**
 * @file bsp_can.c
 * @brief MC02三路经典CAN静态登记、FIFO分发与bus-off服务。
 * @details
 * 模块启动期登记句柄/ID/回调，ISR清空FIFO并分发，Safety 10 ms执行恢复。
 * RX FIFO使用阻塞模式（满时硬件丢弃新帧），避开当前仓库HAL V1.11.1覆盖模式下的
 * GetRxMessage索引缺陷；HAL原始DLC处理与当前库版本匹配，更换HAL需重新核对。
 * 应用运动故障不由恢复服务清除。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-15
 */
/* Based on the YueLu CAN service. MC02 uses classic CAN on all three buses. */
#include "bsp_can.h"
#include "bsp_dwt.h"
#include <string.h>

static CANInstance instances[CAN_MX_REGISTER_CNT];
static uint8_t instance_count;
static uint8_t filter_count[DEVICE_CAN_CNT];
static uint8_t service_initialized;
static uint8_t recovery_pending[DEVICE_CAN_CNT];
static uint8_t bus_off_latched[DEVICE_CAN_CNT];
static FDCAN_HandleTypeDef *const buses[] = {&hfdcan1, &hfdcan2, &hfdcan3};
volatile CANBusDiagnostics mc02_can_diagnostics[DEVICE_CAN_CNT];

static int BusIndex(FDCAN_HandleTypeDef *handle)
{
    for (unsigned i = 0; i < DEVICE_CAN_CNT; ++i)
        if (handle == buses[i])
            return (int)i;
    return -1;
}

/**
 * @brief 统一更新硬件bus-off状态；首次观测到bus-off时累计事件并请求恢复。
 * @note ISR与Safety轮询共同调用，短临界区避免两者交错时重复累计事件。
 */
static void UpdateBusOff(unsigned bus, uint8_t active)
{
    volatile CANBusDiagnostics *diagnostics = &mc02_can_diagnostics[bus];
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (active)
    {
        if (!bus_off_latched[bus])
        {
            bus_off_latched[bus] = 1;
            ++diagnostics->bus_off_events;
            recovery_pending[bus] = 1;
        }
    }
    else if (!recovery_pending[bus])
    {
        bus_off_latched[bus] = 0;
    }
    diagnostics->bus_off = active;
    __set_PRIMASK(mask);
}

/**
 * @brief 首次登记时启动三路CAN服务和通知。
 * @note 已完成Cube外设初始化后调用，采用经典帧/标准ID/远程帧拒绝，不改变物理总线分配。
 *       某路失败保持started=0并累计init_errors；后续调用只重试未启动总线，
 *       全部成功后才置完整初始化标志service_initialized。
 */
void CANServiceInit(void)
{
    if (service_initialized)
        return;
    const uint32_t interrupts = FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
                                FDCAN_IT_RX_FIFO1_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_MESSAGE_LOST |
                                FDCAN_IT_BUS_OFF;
    uint8_t all_started = 1;
    for (unsigned i = 0; i < DEVICE_CAN_CNT; ++i)
    {
        volatile CANBusDiagnostics *diagnostics = &mc02_can_diagnostics[i];
        if (diagnostics->started)
            continue;
        FDCAN_HandleTypeDef *can = buses[i];
        /* 阻塞模式：FIFO满时硬件丢弃新帧并触发MESSAGE_LOST。
         * 当前HAL V1.11.1在覆盖模式下GetRxMessage的索引修正分支恒假，
         * 未升级HAL前保持阻塞模式，避免满队列读取时混用不同帧的头与载荷。 */
        if (HAL_FDCAN_ConfigRxFifoOverwrite(can, FDCAN_RX_FIFO0, FDCAN_RX_FIFO_BLOCKING) != HAL_OK ||
            HAL_FDCAN_ConfigRxFifoOverwrite(can, FDCAN_RX_FIFO1, FDCAN_RX_FIFO_BLOCKING) != HAL_OK ||
            HAL_FDCAN_ConfigGlobalFilter(can, FDCAN_REJECT, FDCAN_REJECT,
                                        FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK ||
            HAL_FDCAN_Start(can) != HAL_OK)
        {
            ++diagnostics->init_errors;
            all_started = 0;
            continue;
        }
        if (HAL_FDCAN_ActivateNotification(can, interrupts, 0) != HAL_OK)
        {
            ++diagnostics->init_errors;
            HAL_FDCAN_Stop(can);
            all_started = 0;
            continue;
        }
        diagnostics->started = 1;
    }
    service_initialized = all_started;
}

/**
 * @brief 从静态池登记一个句柄/反馈ID过滤器与模块回调。
 * @note 启动期调用；同总线rx_id不能重复，实例地址长期有效；tx_id奇偶只选择FIFO，非总线仲裁优先级。
 */
CANInstance *CANRegister(CAN_Init_Config_s *config)
{
    if (!config)
        return NULL;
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

/**
 * @brief 把实例tx_buff按当前头配置提交到HAL发送FIFO。
 * @note timeout单位ms，0只尝试一次、不等待；控制驱动在短锁内用0，成功只表示入队而非电机收到。
 */
uint8_t CANTransmit(CANInstance *instance, float timeout)
{
    if (!instance)
        return 0;
    int bus = BusIndex(instance->can_handle);
    if (bus < 0)
        return 0;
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
    if (!instance)
        return;
    int bus = BusIndex(instance->can_handle);
    if (bus < 0)
        return;
    if (length > 8u)
    {
        ++mc02_can_diagnostics[bus].tx_errors;
        return;
    }
    instance->txconf.DataLength = DLC_LookUp_Table[length];
}

/**
 * @brief 在IRQ内清空指定FIFO并按句柄/标准ID分发完整帧。
 * @note HAL可先复制完整DLC，因此本地64 B承接后才拒绝超8 B/非标准/远程帧；驱动回调不可阻塞。
 */
static void ReceiveFIFO(FDCAN_HandleTypeDef *can, uint32_t fifo, unsigned bus)
{
    volatile CANBusDiagnostics *diagnostics = &mc02_can_diagnostics[bus];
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

/**
 * @brief 记录FIFO0丢帧并处理待接收数据。
 * @note HAL中断入口，业务解析由注册回调执行，不在这里运行应用闭环。
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *can, uint32_t interrupts)
{
    int bus = BusIndex(can);
    if (bus < 0)
        return;
    if (interrupts & FDCAN_IT_RX_FIFO0_MESSAGE_LOST)
        ++mc02_can_diagnostics[bus].rx_lost;
    ReceiveFIFO(can, FDCAN_RX_FIFO0, (unsigned)bus);
}

/**
 * @brief 记录FIFO1丢帧并处理待接收数据。
 * @note 与FIFO0共同覆盖全部已登记实例，过滤器分配在CANRegister。
 */
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *can, uint32_t interrupts)
{
    int bus = BusIndex(can);
    if (bus < 0)
        return;
    if (interrupts & FDCAN_IT_RX_FIFO1_MESSAGE_LOST)
        ++mc02_can_diagnostics[bus].rx_lost;
    ReceiveFIFO(can, FDCAN_RX_FIFO1, (unsigned)bus);
}

/**
 * @brief 在IRQ记录bus-off状态，事件上升沿由UpdateBusOff统一累计并置恢复请求。
 * @note 不在ISR阻塞恢复，设备驱动同时观察事件计数以锁存运动故障。
 */
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *can, uint32_t interrupts)
{
    int bus = BusIndex(can);
    if (bus < 0)
        return;
    FDCAN_ProtocolStatusTypeDef status;
    if ((interrupts & FDCAN_IT_BUS_OFF) && HAL_FDCAN_GetProtocolStatus(can, &status) == HAL_OK)
        UpdateBusOff((unsigned)bus, status.BusOff != 0u);
}

void HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef *can)
{
    int bus = BusIndex(can);
    if (bus < 0)
        return;
    volatile CANBusDiagnostics *diagnostics = &mc02_can_diagnostics[bus];
    diagnostics->last_hal_error = can->ErrorCode;
    ++diagnostics->rx_errors;
}

/**
 * @brief 采样硬件错误计数并在请求时取消旧TX、停止/重启总线。
 * @note Safety任务目标10 ms；恢复不解除应用/电机本地故障，也不自动恢复运动。
 */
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
            UpdateBusOff(i, status.BusOff != 0u);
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
