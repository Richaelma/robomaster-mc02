/**
 * @file diagnostic_protocol.h
 * @brief USB诊断v1字段、有效位及固定帧大小。
 * @details
 * 字段保存诊断计数和状态，不承载执行器目标；字节布局见.Doc/COMMUNICATION_PROTOCOLS.md。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#ifndef DIAGNOSTIC_PROTOCOL_H
#define DIAGNOSTIC_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MC02_DIAGNOSTIC_VERSION 1u
#define MC02_DIAGNOSTIC_FRAME_SIZE 42u

enum
{
    MC02_DIAGNOSTIC_INS_VALID = 1u << 0,
    MC02_DIAGNOSTIC_CHASSIS_CONFIGURED = 1u << 1,
    MC02_DIAGNOSTIC_OPERATOR_ONLINE = 1u << 2,
    MC02_DIAGNOSTIC_REFEREE_ONLINE = 1u << 3,
    MC02_DIAGNOSTIC_IMU_MOUNT_CONFIRMED = 1u << 4,
};

typedef struct
{
    uint32_t timestamp_ms;
    uint32_t sequence;
    uint32_t validity;
    uint32_t faults;
    uint32_t can_errors;
    uint32_t uart_errors;
    uint32_t imu_errors;
    uint32_t usb_dropped;
} MC02DiagnosticData;

// Fixed little-endian wire format, separate from the legacy SeaSky attitude frame.
void MC02DiagnosticEncode(const MC02DiagnosticData *data,
                          uint8_t frame[MC02_DIAGNOSTIC_FRAME_SIZE]);
bool MC02DiagnosticDecode(const uint8_t *frame, size_t size, MC02DiagnosticData *data);

#endif
