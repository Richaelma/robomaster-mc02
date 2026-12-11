/**
 * @file master_process.h
 * @brief SeaSky/诊断USB发送、姿态提交及统计接口。
 * @details
 * 调用者不得把TrySend成功当作NUC已消费；当前USB OUT仅统计与重装接收缓冲。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#ifndef MASTER_PROCESS_H
#define MASTER_PROCESS_H

#include "seasky_protocol.h"
#include "diagnostic_protocol.h"

#define VISION_SEND_SIZE 36u

// USB CDC 无阻塞发送。发送槽忙或参数超限时返回 false。
bool MasterMachineTrySendSeaSky(uint16_t command, uint16_t flags,
                               const float *data, uint8_t count);

typedef struct
{
    uint32_t tx_frames;
    uint32_t busy_skips;
    uint32_t disconnected_skips;
    uint32_t tx_errors;
    uint32_t invalid_attitudes;
    uint32_t stale_attitudes;
    bool connected;
} UsbDiagnostics;

bool MasterMachineTrySendDiagnostics(const MC02DiagnosticData *data);
UsbDiagnostics MasterMachineReadUsbDiagnostics(void);

// INS 欧拉角，单位为度；样本仅供下一次 VisionSend 使用。
void VisionSetAltitude(float yaw, float pitch, float roll);
void VisionSend(void);

#endif // MASTER_PROCESS_H
