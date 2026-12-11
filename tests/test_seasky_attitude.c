/**
 * @file test_seasky_attitude.c
 * @brief SeaSky姿态帧、USB缓冲和断线恢复回归。
 * @details
 * 由tests/run_offline_tests.py选择编译执行，合成物理参数只在fixtures/；通过不代表实车已验收。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "master_process.h"
#include "task.h"
#include "usbd_cdc_if.h"

USBD_HandleTypeDef hUsbDeviceHS;
static USBD_CDC_HandleTypeDef cdc;
static TickType_t now;
static uint32_t irq_mask;
static unsigned submits;
static const uint8_t *in_flight;
static uint16_t in_flight_size;
static uint8_t submit_status;

TickType_t xTaskGetTickCount(void)
{
    return now;
}

uint32_t __get_PRIMASK(void)
{
    return irq_mask;
}

void __disable_irq(void)
{
    irq_mask = 1u;
}

void __set_PRIMASK(uint32_t mask)
{
    irq_mask = mask;
}

uint8_t CDC_Transmit_HS(uint8_t *buffer, uint16_t length)
{
    assert(irq_mask == 1u && cdc.TxState == 0u);
    if (submit_status != USBD_OK)
        return submit_status;
    in_flight = buffer;
    in_flight_size = length;
    cdc.TxState = 1u;
    ++submits;
    return 0u;
}

int main(void)
{
    // Recorded fixture shared with the NUC SeaSky parser test.
    const uint8_t expected[] = {
        0xa5, 0x0e, 0x00, 0xae, 0x02, 0x00, 0x01, 0x1e,
        0x00, 0x00, 0x48, 0x41, 0x00, 0x00, 0xe8, 0xc0,
        0x00, 0x00, 0x40, 0x40, 0x37, 0x85
    };
    SeaSkyFrame decoded;
    assert(SeaSkyDecodeFrame(expected, sizeof(expected), &decoded));
    assert(decoded.command == 0x02u && decoded.flags == 0x1e01u);
    assert(decoded.data_size == 12u && decoded.data == expected + 8);
    for (uint16_t size = 0; size < sizeof(expected); ++size)
        assert(!SeaSkyDecodeFrame(expected, size, &decoded));

    uint8_t corrupt[sizeof(expected)];
    memcpy(corrupt, expected, sizeof(expected));
    corrupt[3] ^= 1u;
    assert(!SeaSkyDecodeFrame(corrupt, sizeof(corrupt), &decoded));
    corrupt[3] ^= 1u;
    corrupt[8] ^= 1u;
    assert(!SeaSkyDecodeFrame(corrupt, sizeof(corrupt), &decoded));

    hUsbDeviceHS.dev_state = USBD_STATE_CONFIGURED;
    hUsbDeviceHS.pClassData = &cdc;
    // 一次发送检查消费一次样本，即使周期尚未到或传输繁忙。
    now = 9u;
    VisionSetAltitude(12.5f, -7.25f, 3.0f);
    VisionSend();
    assert(submits == 0u);
    now = 10u;
    VisionSend();
    assert(submits == 0u);
    VisionSetAltitude(12.5f, -7.25f, 3.0f);
    VisionSend();
    assert(submits == 1u && irq_mask == 0u && in_flight_size == sizeof(expected));
    assert(memcmp(in_flight, expected, sizeof(expected)) == 0);

    VisionSetAltitude(13.5f, -7.25f, 3.0f);
    now = 20u;
    VisionSend();
    assert(submits == 1u && memcmp(in_flight, expected, sizeof(expected)) == 0);

    cdc.TxState = 0u;
    hUsbDeviceHS.dev_state = 0u;
    now = 30u;
    VisionSetAltitude(15.0f, -7.25f, 3.0f);
    VisionSend();
    assert(submits == 1u);
    hUsbDeviceHS.dev_state = USBD_STATE_CONFIGURED;
    hUsbDeviceHS.pClassData = NULL;
    now = 40u;
    VisionSetAltitude(14.0f, -7.25f, 3.0f);
    VisionSend();
    assert(submits == 1u);

    hUsbDeviceHS.pClassData = &cdc;
    irq_mask = 1u;
    now = 50u;
    VisionSend();
    assert(submits == 1u && irq_mask == 1u);
    VisionSetAltitude(13.5f, -7.25f, 3.0f);
    VisionSend();
    assert(submits == 2u && irq_mask == 1u);
    assert(in_flight[10] == 0x58u);

    cdc.TxState = 0u;
    now = 60u;
    VisionSetAltitude(12.5f, -7.25f, 3.0f);
    VisionSetAltitude(NAN, -7.25f, 3.0f);
    VisionSend();
    VisionSetAltitude(12.5f, -INFINITY, 3.0f);
    VisionSend();
    VisionSetAltitude(12.5f, -7.25f, INFINITY);
    VisionSend();
    assert(submits == 2u);
    now = 70u;
    VisionSetAltitude(12.5f, -7.25f, 3.0f);
    VisionSend();
    assert(submits == 3u && memcmp(in_flight, expected, sizeof(expected)) == 0);

    const float data[] = {1.0f, -2.0f, 3.0f, 4.5f, 0.0f, -6.0f, 7.0f};
    assert(!MasterMachineTrySendSeaSky(0x0135u, 0x2468u, data, 6u)); // busy
    assert(memcmp(in_flight, expected, sizeof(expected)) == 0);
    cdc.TxState = 0u;
    assert(!MasterMachineTrySendSeaSky(0x0135u, 0x2468u, NULL, 1u));
    assert(!MasterMachineTrySendSeaSky(0x0135u, 0x2468u, data, 7u));
    submit_status = 1u;
    assert(!MasterMachineTrySendSeaSky(0x0135u, 0x2468u, data, 6u));
    submit_status = USBD_OK;
    assert(MasterMachineTrySendSeaSky(0x0135u, 0x2468u, data, 6u));
    assert(SeaSkyDecodeFrame(in_flight, in_flight_size, &decoded));
    assert(decoded.command == 0x0135u && decoded.flags == 0x2468u && decoded.data_size == 24u);
    assert(memcmp(decoded.data, data, decoded.data_size) == 0);
    cdc.TxState = 0u;
    assert(MasterMachineTrySendSeaSky(0u, 0x1357u, NULL, 0u));
    assert(SeaSkyDecodeFrame(in_flight, in_flight_size, &decoded));
    assert(decoded.command == 0u && decoded.flags == 0x1357u && decoded.data_size == 0u);

    cdc.TxState = 0u;
    now = 100u;
    VisionSetAltitude(1.0f, 2.0f, 3.0f);
    now = 121u;
    const unsigned before_stale = submits;
    VisionSend();
    assert(submits == before_stale);
    assert(MasterMachineReadUsbDiagnostics().stale_attitudes == 1u);
    VisionSetAltitude(12.5f, -7.25f, 3.0f);
    VisionSend();
    assert(submits == before_stale + 1u);
    assert(memcmp(in_flight, expected, sizeof(expected)) == 0);

    const MC02DiagnosticData diagnostics = {
        .timestamp_ms = 121u, .sequence = 8u, .validity = MC02_DIAGNOSTIC_INS_VALID,
        .faults = 4u, .can_errors = 2u, .uart_errors = 3u, .imu_errors = 5u,
        .usb_dropped = 6u,
    };
    assert(!MasterMachineTrySendDiagnostics(&diagnostics));
    assert(memcmp(in_flight, expected, sizeof(expected)) == 0);
    cdc.TxState = 0u;
    assert(MasterMachineTrySendDiagnostics(&diagnostics));
    MC02DiagnosticData diagnostic_frame;
    assert(MC02DiagnosticDecode(in_flight, in_flight_size, &diagnostic_frame));
    assert(diagnostic_frame.sequence == 8u && diagnostic_frame.timestamp_ms == 121u);
    assert(!MasterMachineTrySendSeaSky(0u, 0u, data, 1u));
    assert(MC02DiagnosticDecode(in_flight, in_flight_size, &diagnostic_frame));
    const UsbDiagnostics usb = MasterMachineReadUsbDiagnostics();
    assert(usb.connected && usb.tx_frames == submits && usb.tx_errors == 1u);
    assert(usb.busy_skips >= 2u && usb.disconnected_skips == 2u);
    assert(usb.invalid_attitudes == 3u && usb.stale_attitudes == 1u);
    hUsbDeviceHS.dev_state = 0u;
    assert(!MasterMachineReadUsbDiagnostics().connected);
    puts("SeaSky USB fixture, frame validation, bounded TX and reconnect passed");
    return 0;
}
