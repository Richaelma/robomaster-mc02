/**
 * @file test_protocol_referee.c
 * @brief 实际裁判接收入口、流路由与时效回归。
 * @details
 * 由tests/run_offline_tests.py选择编译执行，合成物理参数只在fixtures/；通过不代表实车已验收。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "bsp_usart.h"
#include "crc_ref.h"
#include "referee_stream.h"
#include "rm_referee.h"

static USARTInstance serial;
static uint32_t now_ms;
static uint32_t interrupt_mask;

uint32_t HAL_GetTick(void) { return now_ms; }
uint32_t __get_PRIMASK(void) { return interrupt_mask; }
void __disable_irq(void) { interrupt_mask = 1u; }
void __set_PRIMASK(uint32_t mask) { interrupt_mask = mask; }

USARTInstance *USARTRegister(USART_Init_Config_s *config)
{
    serial.recv_buff_size = config->recv_buff_size;
    serial.module_callback = config->module_callback;
    serial.usart_handle = config->usart_handle;
    return &serial;
}

static size_t Build(uint8_t *frame, uint16_t length, uint16_t command)
{
    const size_t total = length + REFEREE_FRAME_OVERHEAD;
    memset(frame, 0, total);
    frame[0] = 0xa5u;
    frame[1] = (uint8_t)length;
    frame[2] = (uint8_t)(length >> 8);
    frame[5] = (uint8_t)command;
    frame[6] = (uint8_t)(command >> 8);
    Append_CRC8_Check_Sum(frame, REFEREE_FRAME_HEADER_SIZE);
    if (command == 0x0201u && length == 17u)
    {
        frame[7] = 3u;
        frame[17] = 80u;
        frame[23] = 2u;
    }
    Append_CRC16_Check_Sum(frame, (uint32_t)total);
    return total;
}

static void Receive(const uint8_t *bytes, size_t count)
{
    assert(count <= sizeof(serial.recv_buff));
    memcpy(serial.recv_buff, bytes, count);
    serial.recv_size = (uint16_t)count;
    serial.module_callback();
}

int main(void)
{
    UART_HandleTypeDef handle = {0};
    RefereeInit(&handle);
    assert(serial.recv_buff_size == 255u);
    assert(!RefereeReadDiagnostics().online);
    assert(!RefereeReadData().status_valid);

    uint8_t frame[64];
    const size_t total = Build(frame, 17u, 0x0201u);
    Receive(frame, 10u);
    assert(!RefereeReadDiagnostics().online);
    now_ms = 100u;
    Receive(frame + 10u, total - 10u);
    RefereeData data = RefereeReadData();
    assert(data.status_valid && data.robot_id == 3u && data.chassis_power_limit_w == 80u);
    assert(data.power_outputs == 2u && data.status_ms == 100u);
    assert(RefereeReadDiagnostics().valid_frames == 1u);
    assert(RefereeReadDiagnostics().protocol_version == 20270100u);

    Receive(frame, 10u);
    ++serial.error_count;
    Receive(frame, total);
    assert(RefereeReadDiagnostics().valid_frames == 2u);
    assert(RefereeReadDiagnostics().invalid_frames == 1u);
    assert(RefereeReadDiagnostics().uart_errors == 1u);

    const size_t legacy = Build(frame, 27u, 0x0201u);
    Receive(frame, legacy);
    assert(RefereeReadDiagnostics().online && RefereeReadDiagnostics().layout_errors == 1u);
    assert(!RefereeReadData().status_valid);
    Build(frame, 17u, 0x0201u);
    Receive(frame, total);
    assert(RefereeReadData().status_valid);

    now_ms = 1601u;
    interrupt_mask = 1u;
    assert(!RefereeReadData().status_valid && interrupt_mask == 1u);
    assert(!RefereeReadDiagnostics().online && interrupt_mask == 1u);
    Receive(frame, 10u);
    now_ms += 1600u;
    Receive(frame, total);
    assert(RefereeReadDiagnostics().online);
    assert(RefereeReadDiagnostics().invalid_frames == 2u);
    puts("USART referee runtime entry, payload routing, UART recovery and freshness passed");
    return 0;
}
