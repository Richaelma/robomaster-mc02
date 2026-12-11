/**
 * @file diagnostic_protocol.c
 * @brief 独立MC02诊断v1帧的显式小端编解码。
 * @details
 * 固定42字节：MC02标识/版本/长度、32字节U32载荷及CRC16；与SeaSky姿态帧独立。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include "diagnostic_protocol.h"

#include <string.h>

#include "crc16.h"

static void WriteU32(uint8_t *bytes, uint32_t value)
{
    for (unsigned i = 0; i < 4; ++i)
        bytes[i] = (uint8_t)(value >> (8u * i));
}

static uint32_t ReadU32(const uint8_t *bytes)
{
    return (uint32_t)bytes[0] | ((uint32_t)bytes[1] << 8) |
           ((uint32_t)bytes[2] << 16) | ((uint32_t)bytes[3] << 24);
}

void MC02DiagnosticEncode(const MC02DiagnosticData *data,
                          uint8_t frame[MC02_DIAGNOSTIC_FRAME_SIZE])
{
    memcpy(frame, "MC02", 4);
    frame[4] = MC02_DIAGNOSTIC_VERSION;
    frame[5] = 1u; // diagnostics message
    frame[6] = 32u;
    frame[7] = 0u;
    const uint32_t fields[] = {
        data->timestamp_ms, data->sequence, data->validity, data->faults,
        data->can_errors, data->uart_errors, data->imu_errors, data->usb_dropped,
    };
    for (unsigned i = 0; i < 8; ++i)
        WriteU32(frame + 8u + 4u * i, fields[i]);
    const uint16_t crc = crc_16(frame, MC02_DIAGNOSTIC_FRAME_SIZE - 2u);
    frame[40] = (uint8_t)crc;
    frame[41] = (uint8_t)(crc >> 8);
}

bool MC02DiagnosticDecode(const uint8_t *frame, size_t size, MC02DiagnosticData *data)
{
    if (size != MC02_DIAGNOSTIC_FRAME_SIZE || memcmp(frame, "MC02", 4) != 0 ||
        frame[4] != MC02_DIAGNOSTIC_VERSION || frame[5] != 1u ||
        frame[6] != 32u || frame[7] != 0u)
        return false;
    const uint16_t crc = crc_16(frame, size - 2u);
    if (frame[40] != (uint8_t)crc || frame[41] != (uint8_t)(crc >> 8))
        return false;
    data->timestamp_ms = ReadU32(frame + 8);
    data->sequence = ReadU32(frame + 12);
    data->validity = ReadU32(frame + 16);
    data->faults = ReadU32(frame + 20);
    data->can_errors = ReadU32(frame + 24);
    data->uart_errors = ReadU32(frame + 28);
    data->imu_errors = ReadU32(frame + 32);
    data->usb_dropped = ReadU32(frame + 36);
    return true;
}
