/**
 * @file mg4005_bench_main.c
 * @brief MG4005E-i10 独立 CAN3 台架验证入口（只读诊断与可选空载运动测试）。
 * @details
 * 独立 BENCH=mg4005 镜像，不链接整车入口或比赛任务。默认 MODE=0 只读轮询
 * 0x9A/0x9C/0x92/0x94/0x90 与 V2.40 白名单参数，不发送 0x88/0x80/0x81/0xA2/0xA4。
 * MODE=1 空载低速速度、MODE=2 空载小范围位置、MODE=3 停止与失能序列需显式编译参数，
 * 运行时间到达后自动尝试 0x81 停止。调试器观察 volatile MG_Bench 即可。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-15
 */
#include "stm32h7xx_hal.h"
#include "mg_motor.h"
#include "motor_manager.h"

#include <string.h>

#if !defined(MC02_MG_BENCH_CAN_ID) || !defined(MC02_MG_BENCH_PROTOCOL_VERSION)
#error "Define MC02_MG_BENCH_CAN_ID and MC02_MG_BENCH_PROTOCOL_VERSION (236 or 240)"
#endif
#ifndef MC02_MG_BENCH_FEEDBACK_ID
#define MC02_MG_BENCH_FEEDBACK_ID 0u
#endif
#ifndef MC02_MG_BENCH_MODE
#define MC02_MG_BENCH_MODE 0u
#endif
#ifndef MC02_MG_BENCH_RUN_MS
#define MC02_MG_BENCH_RUN_MS 2000u
#endif
#if MC02_MG_BENCH_MODE < 0u || MC02_MG_BENCH_MODE > 3u
#error "MC02_MG_BENCH_MODE must be 0 read-only, 1 speed, 2 position or 3 stop/disable"
#endif
#if MC02_MG_BENCH_MODE != 0
#if !defined(MC02_MG_BENCH_DIRECTION) || !defined(MC02_MG_BENCH_REDUCTION_RATIO) || \
    !defined(MC02_MG_BENCH_CURRENT_A_PER_LSB) || !defined(MC02_MG_BENCH_CURRENT_LIMIT_A) || \
    !defined(MC02_MG_BENCH_MAX_OUTPUT_SPEED_RAD_S) || !defined(MC02_MG_BENCH_OUTPUT_ZERO_RAD)
#error "Motion bench modes require direction, ratio, current scale/limit, speed limit and zero"
#endif
#endif
#if MC02_MG_BENCH_MODE == 1u && !defined(MC02_MG_BENCH_TARGET_SPEED_RAD_S)
#error "Speed bench mode requires MC02_MG_BENCH_TARGET_SPEED_RAD_S (output shaft rad/s)"
#endif
#if MC02_MG_BENCH_MODE == 2u && (!defined(MC02_MG_BENCH_TARGET_POSITION_RAD) || \
    !defined(MC02_MG_BENCH_MIN_POSITION_RAD) || !defined(MC02_MG_BENCH_MAX_POSITION_RAD))
#error "Position bench mode requires target and min/max position in output shaft rad"
#endif
#ifndef MC02_MG_BENCH_TARGET_SPEED_RAD_S
#define MC02_MG_BENCH_TARGET_SPEED_RAD_S 0.0f
#endif
#ifndef MC02_MG_BENCH_TARGET_POSITION_RAD
#define MC02_MG_BENCH_TARGET_POSITION_RAD 0.0f
#endif

enum { CAN3_INDEX = 2 };
enum { BENCH_READ_ONLY = 0u, BENCH_SPEED = 1u, BENCH_POSITION = 2u, BENCH_STOP_DISABLE = 3u };
enum
{
    BENCH_STATE_BOOT = 0u,
    BENCH_STATE_DIAGNOSTIC = 1u,
    BENCH_STATE_MOTION = 2u,
    BENCH_STATE_STOPPING = 3u,
    BENCH_STATE_DONE = 4u,
    BENCH_STATE_ERROR = 5u,
};
enum { BENCH_ERR_NONE = 0u, BENCH_ERR_CAN = 1u, BENCH_ERR_CONFIG = 2u, BENCH_ERR_TIMEOUT = 3u };

typedef struct
{
    volatile uint32_t state;
    volatile uint32_t mode;
    volatile uint32_t step;
    volatile uint32_t error;
    volatile uint32_t uptime_ms;
    volatile uint32_t rx_poll_errors;
    volatile uint32_t rejected_frames;
    volatile uint32_t parameter_index;
    volatile uint32_t bus_off;
    volatile MGStatus status; // 目标/实际速度、位置、电流、温度、故障码、最后收发帧
} MGBenchDiagnostics;

/* 在 Ozone 的 Watch 窗口直接观察该结构。 */
volatile MGBenchDiagnostics MG_Bench;

FDCAN_HandleTypeDef hfdcan1, hfdcan2;
FDCAN_HandleTypeDef hfdcan3;
volatile CANBusDiagnostics mc02_can_diagnostics[DEVICE_CAN_CNT];

static CANInstance instance;
static bool can_ready;
static uint32_t bench_start_ms, last_command_ms, last_parameter_ms, phase_ms;
static uint32_t stop_disable_phase;

/* 24 MHz HSE 直出 FDCAN 时钟：24 MHz / (1 * (1 + 17 + 6)) = 1 Mbit/s，采样点 75%。 */
static FDCAN_HandleTypeDef *const can = &hfdcan3;

static void ConfigureCanPins(void)
{
    __HAL_RCC_GPIOD_CLK_ENABLE();
    GPIO_InitTypeDef pins = {
        .Pin = GPIO_PIN_12 | GPIO_PIN_13, // PD12 FDCAN3_RX, PD13 FDCAN3_TX
        .Mode = GPIO_MODE_AF_PP,
        .Pull = GPIO_NOPULL,
        .Speed = GPIO_SPEED_FREQ_LOW,
        .Alternate = GPIO_AF5_FDCAN3,
    };
    HAL_GPIO_Init(GPIOD, &pins);
}

static HAL_StatusTypeDef InitCan(void)
{
    __HAL_RCC_FDCAN_CLK_ENABLE();
    hfdcan3.Instance = FDCAN3;
    hfdcan3.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    hfdcan3.Init.Mode = FDCAN_MODE_NORMAL;
    hfdcan3.Init.AutoRetransmission = DISABLE;
    hfdcan3.Init.TransmitPause = DISABLE;
    hfdcan3.Init.ProtocolException = ENABLE;
    hfdcan3.Init.NominalPrescaler = 1;
    hfdcan3.Init.NominalSyncJumpWidth = 3;
    hfdcan3.Init.NominalTimeSeg1 = 17;
    hfdcan3.Init.NominalTimeSeg2 = 6;
    hfdcan3.Init.DataPrescaler = 1;
    hfdcan3.Init.DataSyncJumpWidth = 3;
    hfdcan3.Init.DataTimeSeg1 = 17;
    hfdcan3.Init.DataTimeSeg2 = 6;
    hfdcan3.Init.MessageRAMOffset = 0;
    hfdcan3.Init.StdFiltersNbr = 1;
    hfdcan3.Init.ExtFiltersNbr = 0;
    hfdcan3.Init.RxFifo0ElmtsNbr = 4;
    hfdcan3.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
    hfdcan3.Init.RxFifo1ElmtsNbr = 0;
    hfdcan3.Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_8;
    hfdcan3.Init.RxBuffersNbr = 0;
    hfdcan3.Init.RxBufferSize = FDCAN_DATA_BYTES_8;
    hfdcan3.Init.TxEventsNbr = 0;
    hfdcan3.Init.TxBuffersNbr = 0;
    hfdcan3.Init.TxFifoQueueElmtsNbr = 4;
    hfdcan3.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
    hfdcan3.Init.TxElmtSize = FDCAN_DATA_BYTES_8;
    if (HAL_FDCAN_Init(can) != HAL_OK)
        return HAL_ERROR;
    FDCAN_FilterTypeDef filter = {
        .IdType = FDCAN_STANDARD_ID,
        .FilterIndex = 0,
        .FilterType = FDCAN_FILTER_MASK,
        .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
        .FilterID1 = (MC02_MG_BENCH_FEEDBACK_ID != 0u) ?
            MC02_MG_BENCH_FEEDBACK_ID : (0x140u + MC02_MG_BENCH_CAN_ID),
        .FilterID2 = 0x7FFu,
    };
    if (HAL_FDCAN_ConfigFilter(can, &filter) != HAL_OK ||
        HAL_FDCAN_ConfigGlobalFilter(can, FDCAN_REJECT, FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK ||
        HAL_FDCAN_ConfigRxFifoOverwrite(can, FDCAN_RX_FIFO0, FDCAN_RX_FIFO_BLOCKING) != HAL_OK)
        return HAL_ERROR;
    return HAL_FDCAN_Start(can);
}

/* mg_motor.c 通过这两个 BSP 接口收发；台架镜像不链接整车 CAN 服务。 */
CANInstance *CANRegister(CAN_Init_Config_s *config)
{
    if (config == NULL || config->can_handle != can || !can_ready ||
        config->rx_id > 0x7FFu || config->tx_id > 0x7FFu)
        return NULL;
    instance = (CANInstance){
        .can_handle = can,
        .tx_id = config->tx_id,
        .rx_id = config->rx_id,
        .can_module_callback = config->can_module_callback,
        .id = config->id,
    };
    instance.txconf.Identifier = config->tx_id;
    instance.txconf.IdType = FDCAN_STANDARD_ID;
    instance.txconf.TxFrameType = FDCAN_DATA_FRAME;
    instance.txconf.DataLength = FDCAN_DLC_BYTES_8;
    instance.txconf.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    instance.txconf.BitRateSwitch = FDCAN_BRS_OFF;
    instance.txconf.FDFormat = FDCAN_CLASSIC_CAN;
    instance.txconf.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    instance.txconf.MessageMarker = 0u;
    return &instance;
}

uint8_t CANTransmit(CANInstance *can_instance, float timeout)
{
    (void)timeout;
    if (!can_ready || can_instance != &instance ||
        HAL_FDCAN_GetTxFifoFreeLevel(can) == 0u)
        return 0u;
    uint8_t data[8];
    memcpy(data, can_instance->tx_buff, sizeof(data));
    return HAL_FDCAN_AddMessageToTxFifoQ(can, &can_instance->txconf, data) == HAL_OK ? 1u : 0u;
}

static void PollReceive(void)
{
    while (HAL_FDCAN_GetRxFifoFillLevel(can, FDCAN_RX_FIFO0) != 0u)
    {
        FDCAN_RxHeaderTypeDef header;
        uint8_t data[64]; // HAL 按 DLC 复制，先给足容量再校验帧格式。
        if (HAL_FDCAN_GetRxMessage(can, FDCAN_RX_FIFO0, &header, data) != HAL_OK)
        {
            ++MG_Bench.rx_poll_errors;
            return;
        }
        if (header.IdType != FDCAN_STANDARD_ID || header.RxFrameType != FDCAN_DATA_FRAME ||
            header.FDFormat != FDCAN_CLASSIC_CAN || header.DataLength != FDCAN_DLC_BYTES_8 ||
            header.Identifier != instance.rx_id)
        {
            ++MG_Bench.rejected_frames;
            continue;
        }
        memcpy(instance.rx_buff, data, 8u);
        instance.rx_len = 8u;
        if (instance.can_module_callback != NULL)
            instance.can_module_callback(&instance);
    }
}

static void UpdateBusDiagnostics(void)
{
    FDCAN_ProtocolStatusTypeDef status;
    if (HAL_FDCAN_GetProtocolStatus(can, &status) != HAL_OK)
        return;
    volatile CANBusDiagnostics *diag = &mc02_can_diagnostics[CAN3_INDEX];
    if (status.BusOff && !diag->bus_off)
        ++diag->bus_off_events;
    diag->bus_off = status.BusOff ? 1u : 0u;
    MG_Bench.bus_off = diag->bus_off;
}

#if MC02_MG_BENCH_MODE == 0u
static const uint16_t bench_parameters[] = {
    0xE042u, 0xE040u, 0xE041u, 0x00A4u, 0x00BEu, 0x00BFu, 0x00C0u,
    0x00D9u, 0x00DAu, 0x00DBu, 0x00CCu, 0x008Cu, 0x008Eu,
};
#endif

static MGConfig BenchConfig(void)
{
    MGConfig config = {
        .can_handle = &hfdcan3,
        .device_id = MC02_MG_BENCH_CAN_ID,
        .feedback_id = MC02_MG_BENCH_FEEDBACK_ID,
        .protocol_version = MC02_MG_BENCH_PROTOCOL_VERSION,
        .output_enabled = MC02_MG_BENCH_MODE != 0u,
        .direction = 0,
        .reduction_ratio = 0.0f,
        .current_a_per_lsb = 0.0f,
        .current_limit_a = 0.0f,
        .max_output_speed_rad_s = 0.0f,
        .output_zero_rad = 0.0f,
        .min_output_position_rad = 0.0f,
        .max_output_position_rad = 0.0f,
        .control_period_ms = 5u,
        .feedback_timeout_ms = 100u,
        .command_timeout_ms = 100u,
    };
#if MC02_MG_BENCH_MODE != 0u
    config.direction = MC02_MG_BENCH_DIRECTION;
    config.reduction_ratio = MC02_MG_BENCH_REDUCTION_RATIO;
    config.current_a_per_lsb = MC02_MG_BENCH_CURRENT_A_PER_LSB;
    config.current_limit_a = MC02_MG_BENCH_CURRENT_LIMIT_A;
    config.max_output_speed_rad_s = MC02_MG_BENCH_MAX_OUTPUT_SPEED_RAD_S;
    config.output_zero_rad = MC02_MG_BENCH_OUTPUT_ZERO_RAD;
#if MC02_MG_BENCH_MODE == 2u
    config.min_output_position_rad = MC02_MG_BENCH_MIN_POSITION_RAD;
    config.max_output_position_rad = MC02_MG_BENCH_MAX_POSITION_RAD;
#endif
#endif
    return config;
}

static void StartMotionTest(void)
{
    if (MG_Bench.mode == BENCH_READ_ONLY)
        return;
    if (!MGReadStatus(HAL_GetTick()).configured)
    {
        MG_Bench.state = BENCH_STATE_ERROR;
        MG_Bench.error = BENCH_ERR_CONFIG;
        return;
    }
    MG_Bench.state = BENCH_STATE_MOTION;
    MG_Bench.step = 0u;
    bench_start_ms = phase_ms = HAL_GetTick();
    stop_disable_phase = 0u;
    if (MG_Bench.mode == BENCH_STOP_DISABLE)
        MGEnable(bench_start_ms);
    else if (MG_Bench.mode == BENCH_SPEED)
        MGSetSpeed(MC02_MG_BENCH_TARGET_SPEED_RAD_S, bench_start_ms);
    else
        MGSetPosition(MC02_MG_BENCH_TARGET_POSITION_RAD, bench_start_ms);
}

static void ServiceMotionTest(uint32_t now_ms)
{
    if (MG_Bench.state != BENCH_STATE_MOTION && MG_Bench.state != BENCH_STATE_STOPPING)
        return;
    const MGStatus status = MGReadStatus(now_ms);
    if (MG_Bench.state == BENCH_STATE_MOTION)
    {
        if (MG_Bench.mode == BENCH_STOP_DISABLE)
        {
            if (status.enabled && !status.stop_pending)
            {
                MG_Bench.step = 1u;
                MGStop();
                MG_Bench.state = BENCH_STATE_STOPPING;
                phase_ms = now_ms;
            }
            else if (now_ms - phase_ms >= 1000u)
            {
                MG_Bench.state = BENCH_STATE_ERROR;
                MG_Bench.error = BENCH_ERR_TIMEOUT;
            }
            return;
        }
        if (now_ms - bench_start_ms >= MC02_MG_BENCH_RUN_MS)
        {
            MG_Bench.step = 1u;
            MGStop();
            MG_Bench.state = BENCH_STATE_STOPPING;
            phase_ms = now_ms;
            return;
        }
        if (now_ms - last_command_ms >= 20u)
        {
            last_command_ms = now_ms;
            const bool accepted = MG_Bench.mode == BENCH_SPEED ?
                MGSetSpeed(MC02_MG_BENCH_TARGET_SPEED_RAD_S, now_ms) :
                MGSetPosition(MC02_MG_BENCH_TARGET_POSITION_RAD, now_ms);
            if (!accepted && !status.configured)
            {
                MG_Bench.state = BENCH_STATE_ERROR;
                MG_Bench.error = BENCH_ERR_CONFIG;
            }
        }
        return;
    }

    /* STOPPING：等待 81 回包；停止/失能模式接着显式发送 80。 */
    if (status.stop_pending)
    {
        if (now_ms - phase_ms >= 1000u)
        {
            MG_Bench.state = BENCH_STATE_ERROR;
            MG_Bench.error = BENCH_ERR_TIMEOUT;
        }
        return;
    }
    if (MG_Bench.mode == BENCH_STOP_DISABLE && stop_disable_phase == 0u)
    {
        stop_disable_phase = 1u;
        MG_Bench.step = 2u;
        MGDisable();
        phase_ms = now_ms;
        return;
    }
    MG_Bench.step = 3u;
    MG_Bench.state = BENCH_STATE_DONE;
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
    {
        MG_Bench.state = BENCH_STATE_ERROR;
        MG_Bench.error = BENCH_ERR_CAN;
    }
    else
    {
        __HAL_RCC_FDCAN_CONFIG(RCC_FDCANCLKSOURCE_HSE);
        can_ready = InitCan() == HAL_OK;
        if (!can_ready)
        {
            MG_Bench.state = BENCH_STATE_ERROR;
            MG_Bench.error = BENCH_ERR_CAN;
        }
    }

    MG_Bench.mode = MC02_MG_BENCH_MODE;
    if (can_ready)
    {
        const MGConfig config = BenchConfig();
        if (!MGInit(&config))
        {
            MG_Bench.state = BENCH_STATE_ERROR;
            MG_Bench.error = BENCH_ERR_CONFIG;
        }
        else
        {
            MG_Bench.state = MG_Bench.mode == BENCH_READ_ONLY ? BENCH_STATE_DIAGNOSTIC : BENCH_STATE_BOOT;
            StartMotionTest();
        }
    }

    for (;;)
    {
        const uint32_t now_ms = HAL_GetTick();
        MG_Bench.uptime_ms = now_ms;
        if (!can_ready)
            continue;
        PollReceive();
        UpdateBusDiagnostics();
        PollReceive(); // 先收后发，减少单周期内应答滞留。
        MGTask(now_ms, true);
        PollReceive();
        ServiceMotionTest(now_ms);
#if MC02_MG_BENCH_MODE == 0u
        if (MC02_MG_BENCH_PROTOCOL_VERSION == 240u &&
            MG_Bench.state == BENCH_STATE_DIAGNOSTIC &&
            now_ms - last_parameter_ms >= 200u)
        {
            last_parameter_ms = now_ms;
            const uint32_t count = sizeof(bench_parameters) / sizeof(bench_parameters[0]);
            const uint32_t index = MG_Bench.parameter_index % count;
            if (MGReadParameter(bench_parameters[index]))
                MG_Bench.parameter_index = (index + 1u) % count;
        }
#endif
        const MGStatus snapshot = MGReadStatus(now_ms);
        MG_Bench.status = snapshot;
    }
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}
