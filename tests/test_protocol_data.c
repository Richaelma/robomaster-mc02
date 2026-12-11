/**
 * @file test_protocol_data.c
 * @brief 裁判字段与独立USB诊断帧的离线协议回归。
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

#include "referee_data.h"
#include "diagnostic_protocol.h"

int main(void)
{
    RefereeData referee = {0};
    // Synthetic 2027 V1.0.0 fixtures, unrelated to physical robot settings.
    uint8_t status[17] = {3, 2, 0x90, 1, 0xf4, 1, 20, 0, 100, 0, 80, 0, 0, 0, 0, 0, 7};
    float speed = 25.0f;
    memcpy(status + 12, &speed, sizeof(speed));
    assert(RefereeDataDecode(&referee, 0x0201u, status, sizeof(status), 100u));
    assert(referee.robot_id == 3 && referee.current_hp == 400 && referee.maximum_hp == 500);
    assert(referee.chassis_power_limit_w == 80 && referee.bullet_speed_limit_m_s == 25.0f);
    assert(referee.power_outputs == 7u && referee.status_valid);
    uint8_t power[14] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 45, 0, 12, 0, 24, 0};
    assert(RefereeDataDecode(&referee, 0x0202u, power, sizeof(power), 500u));
    assert(referee.buffer_energy_j == 45 && referee.barrel_heat_17mm == 12 && referee.barrel_heat_42mm == 24);
    RefereeDataCheckFreshness(&referee, 1601u);
    assert(!referee.status_valid && referee.power_valid);
    RefereeDataCheckFreshness(&referee, 2001u);
    assert(!referee.power_valid);
    assert(!RefereeDataDecode(&referee, 0x0201u, status, 27u, 2002u));
    assert(referee.layout_errors == 1 && !referee.status_valid);
    speed = NAN;
    memcpy(status + 12, &speed, sizeof(speed));
    assert(!RefereeDataDecode(&referee, 0x0201u, status, sizeof(status), 2003u));
    assert(referee.layout_errors == 2);
    assert(!RefereeDataDecode(&referee, 0x0202u, power, 16u, 2004u));
    assert(referee.layout_errors == 3 && !referee.power_valid);
    assert(!RefereeDataDecode(&referee, 0xffffu, power, 0u, 2004u));
    assert(referee.layout_errors == 3);
    assert(RefereeDataDecode(&referee, 0x0202u, power, sizeof(power), UINT32_MAX - 20u));
    RefereeDataCheckFreshness(&referee, 10u);
    assert(referee.power_valid);

    MC02DiagnosticData source = {
        .timestamp_ms = 0x12345678u, .sequence = 42u, .validity = 0x15u, .faults = 3u,
        .can_errors = 4u, .uart_errors = 5u, .imu_errors = 6u, .usb_dropped = 7u,
    };
    uint8_t frame[MC02_DIAGNOSTIC_FRAME_SIZE];
    MC02DiagnosticEncode(&source, frame);
    assert(frame[8] == 0x78u && frame[11] == 0x12u && frame[36] == 7u);
    MC02DiagnosticData decoded;
    assert(MC02DiagnosticDecode(frame, sizeof(frame), &decoded));
    assert(decoded.timestamp_ms == source.timestamp_ms && decoded.sequence == 42u);
    assert(decoded.validity == 0x15u && decoded.faults == 3u);
    assert(decoded.can_errors == 4u && decoded.uart_errors == 5u && decoded.imu_errors == 6u);
    assert(decoded.usb_dropped == 7u);
    for (size_t length = 0; length < sizeof(frame); ++length)
        assert(!MC02DiagnosticDecode(frame, length, &decoded));
    frame[4] = 2u;
    assert(!MC02DiagnosticDecode(frame, sizeof(frame), &decoded));
    frame[4] = 1u;
    frame[20] ^= 1u;
    assert(!MC02DiagnosticDecode(frame, sizeof(frame), &decoded));
    frame[20] ^= 1u;
    // Printed fixture is consumed by the independent Python codec regression.
    for (size_t index = 0; index < sizeof(frame); ++index)
        printf("%02x", frame[index]);
    puts("");
    puts("2027 referee layouts, freshness and versioned diagnostics passed");
    return 0;
}
