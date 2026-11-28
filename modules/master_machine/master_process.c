/**
 * @file master_process.c
 * @author neozng
 * @brief USB CDC attitude telemetry
 * @version beta
 * @date 2022-11-03
 * @copyright Copyright (c) 2022
 *
 */
#include "master_process.h"
#include "main.h"
#include "robot_def.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "usbd_cdc_if.h"

extern USBD_HandleTypeDef hUsbDeviceHS;

static float attitude[3];
static bool attitude_pending;

bool MasterMachineTrySendSeaSky(uint16_t command, uint16_t flags,
                               const float *data, uint8_t count)
{
    if (count > (VISION_SEND_SIZE - SEASKY_MIN_FRAME_SIZE) / sizeof(float) ||
        (count != 0u && data == NULL))
        return false;

    uint8_t packet[VISION_SEND_SIZE];
    uint16_t tx_len;
    get_protocol_send_data(command, flags, data, count, packet, &tx_len);

    // USB 中断可能结束传输或断开设备。检查状态、复制和提交必须连续完成。
    static uint8_t send_buff[VISION_SEND_SIZE];
    const uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();
    const USBD_CDC_HandleTypeDef *cdc = hUsbDeviceHS.pClassData;
    bool sent = false;
    if (hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED && cdc != NULL && cdc->TxState == 0U)
    {
        memcpy(send_buff, packet, tx_len);
        sent = CDC_Transmit_HS(send_buff, tx_len) == USBD_OK;
    }
    __set_PRIMASK(interrupt_mask);
    return sent;
}

void VisionSetAltitude(float yaw, float pitch, float roll)
{
    attitude_pending = isfinite(yaw) && isfinite(pitch) && isfinite(roll);
    if (attitude_pending)
    {
        attitude[0] = yaw;
        attitude[1] = pitch;
        attitude[2] = roll;
    }
}

void VisionSend(void)
{
    static TickType_t previous_tx;
    // INS 任务每轮先提交样本再尝试发送。跳过的样本不留到下一轮重发。
    if (!attitude_pending)
        return;
    attitude_pending = false;

    const TickType_t now = xTaskGetTickCount();
    if ((TickType_t)(now - previous_tx) < pdMS_TO_TICKS(MC02_VISION_USB_INTERVAL_MS))
        return;
    previous_tx = now;

    const uint16_t flags = (30U << 8) | 1U;
    MasterMachineTrySendSeaSky(0x02, flags, attitude, 3u);
}
