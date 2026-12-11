/**
 * @file rm_referee.c
 * @author kidneygood
 * @copyright Copyright (c) 2022
  * @brief 裁判USART1 DMA/IDLE接收、流解析与一致数据读取。
 * @details
 * UART回调送流解析和显式版本业务解码，应用只读快照；掉线/CRC错误不执行控制动作。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */

#include "rm_referee.h"

#include "bsp_usart.h"
#include "robot_def.h"
#include "referee_stream.h"
#include "../../config/communication_config.h"

#define RE_RX_BUFFER_SIZE 255u

static USARTInstance *referee_usart_instance;
static RefereeStream stream;
static uint16_t last_command;
static uint32_t last_byte_ms;
static uint32_t last_frame_ms;
static uint16_t last_payload_size;
static uint8_t received_frame;
static RefereeData referee_data;
static uint32_t uart_errors;

static void ConsumeFrame(const uint8_t *frame, uint16_t size)
{
    last_command = (uint16_t)(frame[5] | ((uint16_t)frame[6] << 8));
    last_frame_ms = HAL_GetTick();
    last_payload_size = size;
    received_frame = 1;
    RefereeDataDecode(&referee_data, last_command, frame + REFEREE_FRAME_DATA_OFFSET,
                      size, last_frame_ms);
}

/**
 * @brief 把当前DMA/IDLE数据块送入裁判流解析器。
 * @note USART接收回调上下文；UART错误或长间断清半包，CRC/长度通过后才进入ConsumeFrame。
 */
static void RefereeRxCallback(void)
{
    if (!referee_usart_instance || !referee_usart_instance->recv_size)
        return;

    uint32_t now = HAL_GetTick();
    if (referee_usart_instance->error_count != uart_errors)
    {
        uart_errors = referee_usart_instance->error_count;
        stream.size = 0;
        ++stream.invalid_frames;
    }
    if (stream.size && (uint32_t)(now - last_byte_ms) > MC02_REFEREE_TIMEOUT_MS)
    {
        stream.size = 0;
        ++stream.invalid_frames;
    }
    last_byte_ms = now;
    RefereeStreamFeed(&stream, referee_usart_instance->recv_buff, referee_usart_instance->recv_size,
                      ConsumeFrame);
}

/**
 * @brief 登记USART1裁判接收缓冲与回调。
 * @note RobotInit调用一次，真实波特率/帧格式在Cube UART配置中维护。
 */
void RefereeInit(UART_HandleTypeDef *referee_usart_handle)
{
    USART_Init_Config_s conf = {
        .module_callback = RefereeRxCallback,
        .usart_handle = referee_usart_handle,
        .recv_buff_size = RE_RX_BUFFER_SIZE,
    };
    referee_usart_instance = USARTRegister(&conf);
}

RefereeDiagnostics RefereeReadDiagnostics(void)
{
    uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();
    RefereeDiagnostics diagnostics = {
        .valid_frames = stream.valid_frames,
        .invalid_frames = stream.invalid_frames,
        .last_frame_ms = last_frame_ms,
        .protocol_version = MC02_REFEREE_PROTOCOL_VERSION,
        .layout_errors = referee_data.layout_errors,
        .uart_errors = referee_usart_instance ? referee_usart_instance->error_count : 0u,
        .command = last_command,
        .payload_size = last_payload_size,
        .online = received_frame && (uint32_t)(HAL_GetTick() - last_frame_ms) <= MC02_REFEREE_TIMEOUT_MS,
    };
    __set_PRIMASK(interrupt_mask);
    return diagnostics;
}

/**
 * @brief 原子复制业务字段并重新判定各类时效。
 * @note 应用只读接口；功率/热量旧数值必须配合有效位，不能因链路曾在线永久使用。
 */
RefereeData RefereeReadData(void)
{
    const uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();
    RefereeData snapshot = referee_data;
    __set_PRIMASK(interrupt_mask);
    RefereeDataCheckFreshness(&snapshot, HAL_GetTick());
    return snapshot;
}
