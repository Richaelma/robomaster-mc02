/**
 * @file vtm_operator.c
 * @brief 图传21字节人工操作帧解析与来源代次。
 * @details
 * USART10回调校验CRC、通道范围、模式和暂停，RobotCMD读取快照；错误/超时撤销旧使能。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include "vtm_operator.h"

#include <string.h>
#include "bsp_usart.h"
#include "crc_ref.h"
#include "robot_def.h"

#define VTM_SOF_FIRST 0xA9u
#define VTM_SOF_SECOND 0x53u
#define VTM_FRAME_SIZE 21u
#define VTM_RX_BUFFER_SIZE 255u
#define VTM_KEYBOARD_OFFSET 17u
#define VTM_STICK_MINIMUM 364u
#define VTM_STICK_CENTER 1024u
#define VTM_STICK_MAXIMUM 1684u

static USARTInstance *operator_usart;
static uint8_t frame[VTM_FRAME_SIZE];
static uint8_t frame_length;
static uint32_t last_rx_ms;
static uint32_t last_valid_ms;
static uint32_t last_uart_error_count;
static VtmOperatorSample_s latest;
static bool sample_valid;

static void InvalidateSample(void)
{
    if (sample_valid)
        ++latest.epoch;
    sample_valid = false;
}

static void CheckLink(uint32_t now)
{
    // 串口错误可发生在两个合法帧之间，也必须撤销此前的使能。
    const uint32_t error_count = operator_usart == NULL ? 0u : operator_usart->error_count;
    if (error_count != last_uart_error_count)
    {
        last_uart_error_count = error_count;
        InvalidateSample();
        frame_length = 0u;
    }
    if (sample_valid && (uint32_t)(now - last_valid_ms) >= MC02_OPERATOR_TIMEOUT_MS)
        InvalidateSample();
    if (frame_length != 0u && (uint32_t)(now - last_rx_ms) >= MC02_OPERATOR_TIMEOUT_MS)
        frame_length = 0u;
}

static bool DecodeFrame(VtmOperatorSample_s *sample)
{
    /* DJI's VT03 companion C example uses reflected CRC-16 (0x8408, init 0xFFFF),
     * low wire byte first. The repo's referee verifier implements the same check. */
    if (!Verify_CRC16_Check_Sum(frame, VTM_FRAME_SIZE))
        return false;

    uint8_t mode = (frame[7] >> 4u) & 0x03u;
    if (mode > VTM_OPERATOR_MODE_S)
        return false;

    bool sticks_neutral = true;
    for (uint8_t channel = 0u; channel < 4u; ++channel)
    {
        uint8_t bit = 16u + 11u * channel;
        uint8_t byte = bit / 8u;
        uint32_t data = frame[byte] | ((uint32_t)frame[byte + 1u] << 8u) |
                        ((uint32_t)frame[byte + 2u] << 16u);
        uint16_t stick = (uint16_t)((data >> (bit % 8u)) & 0x07FFu);
        if (stick < VTM_STICK_MINIMUM || stick > VTM_STICK_MAXIMUM)
            return false;
        if (stick < VTM_STICK_CENTER - MC02_OPERATOR_NEUTRAL_DEADBAND ||
            stick > VTM_STICK_CENTER + MC02_OPERATOR_NEUTRAL_DEADBAND)
            sticks_neutral = false;
    }

    sample->mode = (VtmOperatorMode_e)mode;
    sample->paused = (frame[7] & 0x40u) != 0u;
    sample->sticks_neutral = sticks_neutral;
    sample->motion_keys = frame[VTM_KEYBOARD_OFFSET] &
        (VTM_OPERATOR_KEY_W | VTM_OPERATOR_KEY_S | VTM_OPERATOR_KEY_A |
         VTM_OPERATOR_KEY_D | VTM_OPERATOR_KEY_Q | VTM_OPERATOR_KEY_E);
    return true;
}

static void RecoverFramePrefix(void)
{
    for (uint8_t start = 1u; start < VTM_FRAME_SIZE; ++start)
    {
        bool last_byte = start == VTM_FRAME_SIZE - 1u;
        if (frame[start] == VTM_SOF_FIRST && (last_byte || frame[start + 1u] == VTM_SOF_SECOND))
        {
            frame_length = VTM_FRAME_SIZE - start;
            memmove(frame, frame + start, frame_length);
            return;
        }
    }
    frame_length = 0u;
}

static void ReceiveByte(uint8_t byte, uint32_t now)
{
    if ((frame_length == 0u && byte != VTM_SOF_FIRST) ||
        (frame_length == 1u && byte != VTM_SOF_SECOND))
    {
        InvalidateSample();
        frame_length = byte == VTM_SOF_FIRST ? 1u : 0u;
        return;
    }

    frame[frame_length++] = byte;
    if (frame_length != VTM_FRAME_SIZE)
        return;

    VtmOperatorSample_s sample;
    if (!DecodeFrame(&sample))
    {
        InvalidateSample();
        RecoverFramePrefix();
        return;
    }

    /* A disarming frame must remain observable if multiple frames share one callback. */
    if (sample_valid && ((sample.paused && !latest.paused) ||
                         (latest.mode == VTM_OPERATOR_MODE_N && sample.mode != VTM_OPERATOR_MODE_N)))
        ++latest.epoch;
    sample.epoch = latest.epoch;
    latest = sample;
    last_valid_ms = now;
    sample_valid = true;
    frame_length = 0u;
}

static void ReceiveOperatorData(void)
{
    if (operator_usart == NULL)
        return;

    uint32_t now = HAL_GetTick();
    CheckLink(now);
    last_rx_ms = now;
    uint16_t size = operator_usart->recv_size;
    if (size == 0u || size > VTM_RX_BUFFER_SIZE)
    {
        InvalidateSample();
        frame_length = 0u;
        return;
    }

    for (uint16_t offset = 0u; offset < size; ++offset)
        ReceiveByte(operator_usart->recv_buff[offset], now);
}

bool VtmOperatorInit(UART_HandleTypeDef *handle)
{
    if (handle == NULL)
        return false;
    if (operator_usart != NULL)
        return operator_usart->usart_handle == handle;

    USART_Init_Config_s config = {
        .recv_buff_size = VTM_RX_BUFFER_SIZE,
        .usart_handle = handle,
        .module_callback = ReceiveOperatorData,
    };
    operator_usart = USARTRegister(&config);
    return operator_usart != NULL;
}

bool VtmOperatorRead(VtmOperatorSample_s *sample)
{
    if (sample == NULL)
        return false;

    uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    CheckLink(HAL_GetTick());
    bool available = sample_valid;
    *sample = available ? latest : (VtmOperatorSample_s){.epoch = latest.epoch};
    __set_PRIMASK(irq_mask);
    return available;
}
