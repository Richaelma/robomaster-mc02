/**
 * @file test_dbus_operator.c
 * @brief DBUS人工输入解析、时效和使能条件回归。
 * @details
 * 由tests/run_offline_tests.py选择编译执行，合成物理参数只在fixtures/；通过不代表实车已验收。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include <assert.h>
#include <string.h>

#include "bsp_usart.h"
#include "daemon.h"
#include "remote_control.h"

static USARTInstance serial;
static DaemonInstance watchdog;
static uint32_t now_ms;
static uint32_t irq_mask;
static unsigned restart_count;

uint32_t HAL_GetTick(void) { return now_ms; }
uint32_t __get_PRIMASK(void) { return irq_mask; }
void __disable_irq(void) { irq_mask = 1; }
void __set_PRIMASK(uint32_t mask) { irq_mask = mask; }

USARTInstance *USARTRegister(USART_Init_Config_s *config)
{
    serial.recv_buff_size = config->recv_buff_size;
    serial.usart_handle = config->usart_handle;
    serial.module_callback = config->module_callback;
    return &serial;
}

void USARTServiceInit(USARTInstance *instance)
{
    assert(instance == &serial);
    ++restart_count;
}

DaemonInstance *DaemonRegister(Daemon_Init_Config_s *config)
{
    watchdog.reload_count = watchdog.temp_count = config->reload_count;
    watchdog.callback = config->callback;
    watchdog.owner_id = config->owner_id;
    return &watchdog;
}

void DaemonReload(DaemonInstance *instance) { instance->temp_count = instance->reload_count; }
uint8_t DaemonIsOnline(DaemonInstance *instance) { return instance->temp_count > 0; }

static void SetBits(uint8_t *frame, unsigned offset, unsigned count, unsigned value)
{
    for (unsigned bit = 0; bit < count; ++bit)
    {
        const unsigned index = offset + bit;
        const uint8_t mask = (uint8_t)(1u << (index % 8));
        frame[index / 8] = (uint8_t)((frame[index / 8] & ~mask) |
                                    ((value & (1u << bit)) ? mask : 0u));
    }
}

static void Receive(const uint8_t frame[18], uint16_t size)
{
    memcpy(serial.recv_buff, frame, 18);
    serial.recv_size = size;
    serial.module_callback();
}

int main(void)
{
    UART_HandleTypeDef handle = {0};
    RC_ctrl_t remote = {0};
    uint32_t epoch = 0;
    uint8_t frame[18] = {0};

    (void)RemoteControlInit(&handle);
    assert(serial.recv_buff_size > sizeof(frame));
    assert(!RemoteControlIsOnline()); // initial daemon countdown is not a received frame
    assert(!RemoteControlRead(&remote, &epoch));

    SetBits(frame, 0, 11, 1124);
    SetBits(frame, 11, 11, 824);
    SetBits(frame, 22, 11, 1024);
    SetBits(frame, 33, 11, 1024);
    SetBits(frame, 46, 2, RC_SW_DOWN); // S1/left in DJI's example and the existing driver
    SetBits(frame, 44, 2, RC_SW_UP);   // S2/right
    frame[14] = (uint8_t)((1u << 0) | (1u << 2));
    Receive(frame, sizeof(frame));
    assert(RemoteControlRead(&remote, &epoch) && epoch == 0);
    assert(remote.rc.rocker_r_ == 100 && remote.rc.rocker_r1 == -200);
    assert(remote.rc.switch_left == RC_SW_DOWN && remote.rc.switch_right == RC_SW_UP);
    assert(remote.key[KEY_PRESS].w && remote.key[KEY_PRESS].a && !remote.key[KEY_PRESS].d);
    assert(RemoteControlIsOnline());

    Receive(frame, sizeof(frame) - 1u);
    assert(!RemoteControlRead(&remote, &epoch) && epoch == 1);
    Receive(frame, sizeof(frame));
    Receive(frame, sizeof(frame) + 1u);
    assert(!RemoteControlRead(&remote, &epoch) && epoch == 2);

    Receive(frame, sizeof(frame));
    SetBits(frame, 0, 11, 363);
    Receive(frame, sizeof(frame));
    assert(!RemoteControlRead(&remote, &epoch) && epoch == 3);
    SetBits(frame, 0, 11, 1124);
    Receive(frame, sizeof(frame));
    SetBits(frame, 44, 2, 0);
    Receive(frame, sizeof(frame));
    assert(!RemoteControlRead(&remote, &epoch) && epoch == 4);
    SetBits(frame, 44, 2, RC_SW_UP);
    Receive(frame, sizeof(frame));
    frame[12] = 2;
    Receive(frame, sizeof(frame));
    assert(!RemoteControlRead(&remote, &epoch) && epoch == 5);
    frame[12] = 0;

    Receive(frame, sizeof(frame));
    now_ms += 100;
    assert(!RemoteControlRead(&remote, &epoch) && epoch == 5);
    Receive(frame, sizeof(frame));
    assert(RemoteControlRead(&remote, &epoch) && epoch == 6);
    watchdog.temp_count = 0;
    watchdog.callback(watchdog.owner_id);
    assert(restart_count == 1);
    assert(!RemoteControlRead(&remote, &epoch) && epoch == 7);

    now_ms = UINT32_MAX - 1u;
    Receive(frame, sizeof(frame));
    now_ms = 1;
    irq_mask = 1;
    assert(RemoteControlRead(&remote, &epoch) && epoch == 7 && irq_mask == 1);
    return 0;
}
