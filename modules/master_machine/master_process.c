/**
 * @file master_process.c
 * @author neozng
 * @brief USB CDC姿态与诊断发送及共享缓冲所有权。
 * @version beta
 * @date 2022-11-03
 * @copyright Copyright (c) 2022
 *
 * @details
 * INS提交姿态，Telemetry提交帧；IN完成前静态发送缓存不得覆盖，忙/未枚举时跳过。
 * 此处无NUC视觉目标到执行器的调用链，旧SeaSky姿态角沿用历史度制字段。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include "master_process.h"
#include "main.h"
#include "robot_def.h"
#include "../../config/communication_config.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "usbd_cdc_if.h"

extern USBD_HandleTypeDef hUsbDeviceHS;

static float attitude[3];
static bool attitude_pending;
static TickType_t attitude_tick;
static UsbDiagnostics usb_diagnostics;

/**
 * @brief 共享静态USB缓冲，只有已枚举且IN空闲时复制并提交。
 * @note Telemetry上下文，短锁保持缓冲所有权；成功仅表示CDC接受入队。
 */
static bool TrySendPacket(const uint8_t *packet, uint16_t size)
{
    // Both telemetry formats share one USB-owned buffer until IN completion.
    static uint8_t send_buff[MC02_DIAGNOSTIC_FRAME_SIZE];
    const uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();
    const USBD_CDC_HandleTypeDef *cdc = hUsbDeviceHS.pClassData;
    bool sent = false;
    if (hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED || cdc == NULL)
        ++usb_diagnostics.disconnected_skips;
    else if (cdc->TxState != 0U)
        ++usb_diagnostics.busy_skips;
    else
    {
        memcpy(send_buff, packet, size);
        sent = CDC_Transmit_HS(send_buff, size) == USBD_OK;
        if (sent)
            ++usb_diagnostics.tx_frames;
        else
            ++usb_diagnostics.tx_errors;
    }
    __set_PRIMASK(interrupt_mask);
    return sent;
}

bool MasterMachineTrySendSeaSky(uint16_t command, uint16_t flags,
                               const float *data, uint8_t count)
{
    if (count > (VISION_SEND_SIZE - SEASKY_MIN_FRAME_SIZE) / sizeof(float) ||
        (count != 0u && data == NULL))
        return false;

    uint8_t packet[VISION_SEND_SIZE];
    uint16_t tx_len;
    get_protocol_send_data(command, flags, data, count, packet, &tx_len);

    return TrySendPacket(packet, tx_len);
}

bool MasterMachineTrySendDiagnostics(const MC02DiagnosticData *data)
{
    uint8_t packet[MC02_DIAGNOSTIC_FRAME_SIZE];
    MC02DiagnosticEncode(data, packet);
    return TrySendPacket(packet, sizeof(packet));
}

UsbDiagnostics MasterMachineReadUsbDiagnostics(void)
{
    const uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();
    UsbDiagnostics snapshot = usb_diagnostics;
    snapshot.connected = hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED &&
                         hUsbDeviceHS.pClassData != NULL;
    __set_PRIMASK(interrupt_mask);
    return snapshot;
}

/**
 * @brief 复制旧SeaSky格式的Yaw/Pitch/Roll度值和样本时间。
 * @note INS调用；非有限值撤销待发状态，坐标依INS安装确认，未确认时仅供诊断。
 */
void VisionSetAltitude(float yaw, float pitch, float roll)
{
    const uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();
    attitude_pending = isfinite(yaw) && isfinite(pitch) && isfinite(roll);
    if (attitude_pending)
    {
        attitude[0] = yaw;
        attitude[1] = pitch;
        attitude[2] = roll;
        attitude_tick = xTaskGetTickCount();
    }
    else
        ++usb_diagnostics.invalid_attitudes;
    __set_PRIMASK(interrupt_mask);
}

/**
 * @brief 发送最近未过期姿态，受最小间隔及USB状态限制。
 * @note Telemetry 10 ms调用；22 B SeaSky 0002包含3个小端float32度值，不是云台控制目标。
 */
void VisionSend(void)
{
    static TickType_t previous_tx;
    const uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();
    if (!attitude_pending)
    {
        __set_PRIMASK(interrupt_mask);
        return;
    }
    attitude_pending = false;
    float snapshot[3];
    memcpy(snapshot, attitude, sizeof(snapshot));
    const TickType_t sample_tick = attitude_tick;
    __set_PRIMASK(interrupt_mask);
    const TickType_t now = xTaskGetTickCount();
    if ((TickType_t)(now - sample_tick) > pdMS_TO_TICKS(MC02_VISION_SAMPLE_TIMEOUT_MS))
    {
        ++usb_diagnostics.stale_attitudes;
        return;
    }
    if ((TickType_t)(now - previous_tx) < pdMS_TO_TICKS(MC02_VISION_USB_INTERVAL_MS))
        return;
    previous_tx = now;

    const uint16_t flags = (30U << 8) | 1U;
    MasterMachineTrySendSeaSky(0x02, flags, snapshot, 3u);
}
