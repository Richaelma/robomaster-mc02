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
    assert(irq_mask == 1u && cdc.TxState == 0u && length == 22u);
    in_flight = buffer;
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
    assert(VisionInit(NULL)->target_state == NO_TARGET);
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
    assert(submits == 1u && irq_mask == 0u);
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
    puts("SeaSky USB fixture, fresh-sample gating and reconnect passed");
    return 0;
}
