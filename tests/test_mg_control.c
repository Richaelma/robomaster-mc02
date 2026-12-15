/**
 * @file test_mg_control.c
 * @brief MG V2.36/V2.40 协议、只读诊断、控制单位、启停与联锁回归。
 * @details
 * 由 tests/run_offline_tests.py 编译执行；合成参数只在 fixtures/，不代表实车已验收。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-15
 */
#include "mg_motor.h"
#include "fixtures/mg_control_profile.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

FDCAN_HandleTypeDef hfdcan1, hfdcan2, hfdcan3;
volatile CANBusDiagnostics mc02_can_diagnostics[DEVICE_CAN_CNT];
static CANInstance instance;
static uint32_t clock_ms, transmit_count, registration_count;
static uint32_t control_transmits, run_transmits;
static uint32_t irq_mask;
static bool fail_transmit;
static uint8_t last_tx[8];
static uint8_t last_control[8];
static MotorFeedback published;
static uint8_t expected_bus = 3u, published_bus;

uint32_t HAL_GetTick(void) { return clock_ms; }
uint32_t __get_PRIMASK(void) { return irq_mask; }
void __disable_irq(void) { irq_mask = 1u; }
void __set_PRIMASK(uint32_t mask) { irq_mask = mask; }

CANInstance *CANRegister(CAN_Init_Config_s *config)
{
    ++registration_count;
    instance = (CANInstance){.can_handle = config->can_handle, .tx_id = config->tx_id,
        .rx_id = config->rx_id, .id = config->id,
        .can_module_callback = config->can_module_callback};
    return &instance;
}

uint8_t CANTransmit(CANInstance *motor, float timeout)
{
    assert(motor == &instance && timeout == 0.0f);
    if (motor->tx_buff[0] == 0x88u || motor->tx_buff[0] == 0xA2u || motor->tx_buff[0] == 0xA4u)
        assert(irq_mask == 1u); // STOP/Disable cannot interleave with motion validation and enqueue.
    memcpy(last_tx, motor->tx_buff, 8u);
    if (last_tx[0] == 0x88u)
        ++run_transmits;
    if (last_tx[0] == 0xA2u || last_tx[0] == 0xA4u)
    {
        ++control_transmits;
        memcpy(last_control, last_tx, 8u);
    }
    ++transmit_count;
    return !fail_transmit;
}

void MotorManagerPublish(uint8_t bus, uint16_t id, const MotorFeedback *feedback)
{
    assert(bus == expected_bus && id == instance.rx_id);
    published_bus = bus;
    published = *feedback;
}

static void Receive(const uint8_t data[8], uint32_t now)
{
    clock_ms = now;
    memcpy(instance.rx_buff, data, 8u);
    instance.rx_len = 8u;
    instance.can_module_callback(&instance);
}

static void Step(uint32_t now, bool allowed)
{
    clock_ms = now;
    MGTask(now, allowed);
}

static void Reset(void)
{
    transmit_count = registration_count = clock_ms = control_transmits = run_transmits = 0u;
    fail_transmit = false;
    memset((void *)mc02_can_diagnostics, 0, sizeof(mc02_can_diagnostics));
    assert(MGInit(&mg_test_config));
    assert(transmit_count == 0u && registration_count == 1u);
    assert(instance.can_handle == &hfdcan3);
    assert(instance.tx_id == 0x147u && instance.rx_id == 0x147u);
}

static void StartSpeed(void)
{
    const uint32_t enables = run_transmits;
    assert(MGSetSpeed(mg_test_target, 0u));
    Step(0u, true);
    assert(last_tx[0] == 0x9Au);
    Receive(mg_test_off, 0u);
    Step(2u, true);
    assert(last_tx[0] == 0x9Cu);
    Receive(mg_test_state2, 2u);
    Step(4u, true);
    assert(run_transmits == enables + 1u && last_tx[0] == 0x9Au); // 0x88 then status query.
    Receive(mg_test_run_ack, 4u);
    Step(6u, true);
    assert(last_tx[0] == 0x9Au); // An 0x88 echo alone does not confirm ON.
    Receive(mg_test_on, 6u);
    Step(8u, true);
    assert(memcmp(last_tx, mg_test_speed_command, 8u) == 0);
    Receive(mg_test_speed_reply, 8u);
}

static void ProtocolVersions(void)
{
    LKMGFeedback feedback = {0};
    assert(LKMGFeedbackDecodeVersion(&feedback, mg_test_fault, 8u, 1u, 240u) == LK_MG_FEEDBACK_STATUS1);
    assert(feedback.status1.motor_state == 1u && feedback.status1.fault_flags == 0x480u);
    assert(LKMGFeedbackDecodeVersion(&feedback, mg_test_fault, 8u, 2u, 236u) == LK_MG_FEEDBACK_STATUS1);
    assert(feedback.status1.motor_state == 0x14u && feedback.status1.fault_flags == 0x80u);
    assert(LKMGFeedbackDecodeVersion(&feedback, mg_test_encoder240, 8u, 3u, 240u) == LK_MG_FEEDBACK_ENCODER);
    assert(feedback.encoder.module_value == 0x12345678u && feedback.encoder.selector == 1u);
    assert(LKMGFeedbackDecodeVersion(&feedback, mg_test_encoder236, 8u, 4u, 236u) == LK_MG_FEEDBACK_ENCODER);
    assert(feedback.encoder.position_raw == 0x123u && feedback.encoder.encoder_raw == 0x456u &&
           feedback.encoder.offset_raw == 0x333u);
    assert(LKMGFeedbackDecodeVersion(&feedback, mg_test_zero_multi, 8u, 5u, 240u) == LK_MG_FEEDBACK_MULTI_ANGLE);
    assert(feedback.multi_angle.angle_centideg == 0);

    const uint8_t min_angle[8] = {0x92, 0, 0, 0, 0, 0, 0, 0x80};
    const uint8_t max_angle[8] = {0x92, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x7f};
    const uint8_t negative[8] = {0x92, 0xc0, 0x1d, 0xfe, 0xff, 0xff, 0xff, 0xff};
    const uint8_t single[8] = {0x94, 0, 0, 0, 0x78, 0x56, 0x34, 0x12};
    const uint8_t control_reply[8] = {0xA2, 42, 0xAA, 0xFE, 0xE8, 0x03, 0x21, 0xC3};
    assert(LKMGFeedbackDecodeVersion(&feedback, min_angle, 8u, 6u, 240u) == LK_MG_FEEDBACK_MULTI_ANGLE);
    assert(feedback.multi_angle.angle_centideg == -(INT64_C(1) << 55));
    assert(LKMGFeedbackDecodeVersion(&feedback, max_angle, 8u, 7u, 240u) == LK_MG_FEEDBACK_MULTI_ANGLE);
    assert(feedback.multi_angle.angle_centideg == (INT64_C(1) << 55) - 1);
    assert(LKMGFeedbackDecodeVersion(&feedback, negative, 8u, 8u, 240u) == LK_MG_FEEDBACK_MULTI_ANGLE);
    assert(feedback.multi_angle.angle_centideg == -123456);
    assert(LKMGFeedbackDecodeVersion(&feedback, single, 8u, 9u, 240u) == LK_MG_FEEDBACK_SINGLE_ANGLE);
    assert(feedback.single_angle.angle_centideg == 0x12345678u);
    assert(LKMGFeedbackDecodeVersion(&feedback, control_reply, 8u, 10u, 240u) == LK_MG_FEEDBACK_STATUS2);
    assert(feedback.status2.temperature_c == 42 && feedback.status2.torque_current_raw == -342 &&
           feedback.status2.speed_deg_s == 1000 && feedback.status2.encoder_pos_raw == 0xC321u);
    assert(LKMGFeedbackDecodeVersion(&feedback, mg_test_on, 8u, 11u, 0u) == LK_MG_FEEDBACK_IGNORED);
    assert(LKMGFeedbackDecodeVersion(&feedback, mg_test_on, 7u, 12u, 240u) == LK_MG_FEEDBACK_IGNORED);
    const uint8_t bad90[8] = {0x90, 2, 0, 0, 0, 0, 0, 0};
    assert(LKMGFeedbackDecodeVersion(&feedback, bad90, 8u, 13u, 240u) == LK_MG_FEEDBACK_IGNORED);
}

static void Configuration(void)
{
    MGConfig config = mg_test_config;
    config.protocol_version = 0u;
    registration_count = transmit_count = 0u;
    assert(!MGInit(&config) && registration_count == 0u);
    config = mg_test_config;
    config.device_id = 33u;
    assert(!MGInit(&config));
    config = mg_test_config;
    config.feedback_id = 0x183u; // Wrong ack family for V2.40.
    assert(!MGInit(&config));
    config.feedback_id = 0u; // Default 0x140+ID is accepted.
    assert(MGInit(&config) && instance.rx_id == 0x147u);
    config = mg_test_config;
    config.feedback_id = 0x187u; // V2.40 differentAckId=1 is accepted.
    assert(MGInit(&config) && instance.rx_id == 0x187u);
    config = mg_test_config;
    config.control_period_ms = 0u;
    assert(!MGInit(&config));
    config = mg_test_config;
    config.feedback_timeout_ms = 4u; // feedback_timeout/4 < control_period(2).
    assert(!MGInit(&config));
    config = mg_test_config;
    config.current_a_per_lsb = 0.0f;
    assert(MGInit(&config));
    MGStatus status = MGReadStatus(0u);
    assert(!status.configured && status.read_only);
    assert(!MGSetSpeed(mg_test_target, 0u) && !MGEnable(0u));
    config = mg_test_config;
    config.output_enabled = false;
    assert(MGInit(&config) && !MGReadStatus(0u).configured && MGReadStatus(0u).read_only);
    config = mg_test_config;
    config.min_output_position_rad = 1.0f;
    config.max_output_position_rad = -1.0f;
    assert(MGInit(&config));
    assert(!MGSetPosition(0.0f, 0u));
    const uint32_t registrations = registration_count;
    config = mg_test_config;
    config.can_handle = &hfdcan1; // Chassis bus is not an actuator MG bus.
    assert(!MGInit(&config) && registration_count == registrations);
    config.can_handle = NULL;
    assert(!MGInit(&config) && registration_count == registrations);
}

static void BusHandleMapping(void)
{
    MGConfig config = mg_test_config;
    config.can_handle = &hfdcan2;
    config.output_enabled = false;
    memset((void *)mc02_can_diagnostics, 0, sizeof(mc02_can_diagnostics));
    registration_count = transmit_count = clock_ms = 0u;
    expected_bus = 2u;
    assert(MGInit(&config) && instance.can_handle == &hfdcan2);
    Receive(mg_test_on, 0u);
    assert(published_bus == 2u);
    expected_bus = 3u;
}

static void ReadOnlyDiagnostics(void)
{
    MGConfig config = {
        .can_handle = &hfdcan3, .device_id = 7u, .protocol_version = 240u,
        .output_enabled = false, .control_period_ms = 2u,
        .feedback_timeout_ms = 40u, .command_timeout_ms = 100u,
    };
    transmit_count = registration_count = clock_ms = control_transmits = run_transmits = 0u;
    fail_transmit = false;
    memset((void *)mc02_can_diagnostics, 0, sizeof(mc02_can_diagnostics));
    assert(MGInit(&config));
    assert(MGReadStatus(0u).read_only && !MGReadStatus(0u).configured);
    assert(!MGSetSpeed(mg_test_target, 0u));
    assert(!MGEnable(0u));
    assert(!MGSetPosition(0.0f, 0u));
    MGStop();
    MGDisable();

    const uint8_t only_sel0[8] = {0x90, 0, 0, 0, 0x11, 0x22, 0x33, 0x44};
    const uint8_t only_sel1[8] = {0x90, 1, 0, 0, 0x55, 0x66, 0x77, 0x88};
    const uint8_t single[8] = {0x94, 0, 0, 0, 0x10, 0x27, 0, 0};
    unsigned seen = 0u;
    for (uint32_t now = 0u; now <= 240u; now += 2u)
    {
        Step(now, true);
        const uint8_t code = last_tx[0];
        if (code == 0x88u || code == 0x80u || code == 0x81u || code == 0xA2u || code == 0xA4u)
            assert(!"Read-only mode must not send management or motion frames");
        if (code == 0x9Au)
        {
            seen |= 1u << 0;
            Receive(mg_test_on, now);
        }
        else if (code == 0x9Cu)
        {
            seen |= 1u << 1;
            Receive(mg_test_state2, now);
        }
        else if (code == 0x92u)
        {
            seen |= 1u << 2;
            Receive(mg_test_multi, now);
        }
        else if (code == 0x94u)
        {
            seen |= 1u << 3;
            Receive(single, now);
        }
        else if (code == 0x90u)
        {
            seen |= last_tx[1] == 0u ? (1u << 4) : (1u << 5);
            Receive(last_tx[1] == 0u ? only_sel0 : only_sel1, now);
        }
    }
    assert(seen == 0x3fu);
    MGStatus status = MGReadStatus(240u);
    assert(status.online && !status.configured && status.read_only);
    assert(status.raw.encoder.selector == 1u && status.raw.encoder.module_value == 0x88776655u);
    assert(status.raw.single_angle.angle_centideg == 0x2710u);
    assert(status.feedback.valid & (MOTOR_VALID_TEMPERATURE | MOTOR_VALID_CURRENT | MOTOR_VALID_FAULT));
    assert(!(status.feedback.valid & (MOTOR_VALID_POSITION | MOTOR_VALID_VELOCITY)));

    // V2.40 parameter read works while stopped/receive-only and never uses motion frames.
    assert(MGReadParameter(0xE042u));
    assert(!MGReadParameter(0x1234u));
    Step(242u, true);
    assert(memcmp(last_tx, mg_test_read_version, 8u) == 0);
    assert(MGReadStatus(242u).read_only);
    Receive(mg_test_version_reply, 242u);
    status = MGReadStatus(242u);
    assert(status.parameter.id == 0xE042u && status.parameter.type == 3u &&
           status.parameter.status == 0u && status.parameter.raw_value == 240u);
}

static void ControlAndStop(void)
{
    Reset();
    StartSpeed();
    MGStatus status = MGReadStatus(8u);
    assert(status.online && status.enabled && status.feedback.current_kind == MOTOR_CURRENT_TORQUE);
    assert(fabsf(status.feedback.current_a - 5.0f) < 1e-5f);
    assert(fabsf(status.feedback.velocity_rad_s + 1.745329252f) < 1e-5f);
    assert(fabsf(status.target_speed_rad_s - mg_test_target) < 1e-6f);
    assert(status.last_tx[0] == 0xA2u && status.last_rx[0] == 0xA2u);
    assert(published.raw[0] == 0xA2u);
    assert(!MGReadParameter(0xE042u)); // Diagnostic reads cannot preempt a running control stream.
    assert(!MGSetSpeed(mg_test_config.max_output_speed_rad_s * 2.0f, 8u));
    assert(MGSetPosition(mg_test_target, 8u));
    Step(10u, true);
    assert(last_tx[0] == 0x92u); // Wait for a fresh 0x92 before first A4 in position mode.
    Receive(mg_test_multi, 10u);
    Step(12u, true);
    assert(memcmp(last_tx, mg_test_position_command, 8u) == 0);
    assert(fabsf(MGReadStatus(12u).target_position_rad - mg_test_target) < 1e-6f);
    Receive(mg_test_position_reply, 12u);
    status = MGReadStatus(12u);
    assert(status.feedback.valid & MOTOR_VALID_POSITION);
    assert(fabsf(status.feedback.position_rad + 0.1945329252f) < 1e-5f);
    MGStop();
    fail_transmit = true;
    Step(14u, true);
    assert(last_tx[0] == 0x81u && MGReadStatus(14u).stop_pending);
    fail_transmit = false;
    Step(16u, true);
    assert(last_tx[0] == 0x81u && MGReadStatus(16u).stop_pending);
    Receive(mg_test_stop_ack, 16u);
    assert(!MGReadStatus(16u).stop_pending && MGReadStatus(16u).mode == MG_STOPPED);
    MGDisable();
    Step(18u, true);
    assert(last_tx[0] == 0x80u);
    Receive(mg_test_off_ack, 18u);
    assert(MGReadStatus(18u).mode == MG_DISABLED);
}

static void LegacyActive(void)
{
    MGConfig config = mg_test_config;
    config.protocol_version = 236u;
    assert(MGInit(&config));
    assert(!MGReadParameter(0xE042u));
    Receive(mg_test_on236, 0u);
    Receive(mg_test_state2, 0u);
    assert(MGSetSpeed(mg_test_target, 0u));
    const uint32_t enables = run_transmits;
    Step(0u, true);
    assert(run_transmits == enables + 1u && last_tx[0] == 0x9Au);
    Receive(mg_test_on236, 2u);
    Step(2u, true);
    assert(memcmp(last_tx, mg_test_speed_command, 8u) == 0);
    Receive(mg_test_speed_reply, 2u);
    MGStatus status = MGReadStatus(2u);
    assert(status.enabled && status.online && status.raw.multi_angle.frames == 0u);
    for (uint32_t now = 4u; now <= 60u && status.raw.multi_angle.frames == 0u; now += 2u)
    {
        assert(MGSetSpeed(mg_test_target, now));
        Step(now, true);
        if (last_tx[0] == 0x9Au)
            Receive(mg_test_on236, now);
        else if (last_tx[0] == 0x92u)
            Receive(mg_test_multi, now);
        Receive(mg_test_speed_reply, now);
        status = MGReadStatus(now);
    }
    assert(status.raw.multi_angle.frames != 0u);
    assert(status.raw.multi_angle.angle_centideg == 10000);
}

static void PositionRangeGate(void)
{
    MGConfig config = mg_test_config;
    config.min_output_position_rad = 0.0f;
    config.max_output_position_rad = 0.0f;
    assert(MGInit(&config));
    assert(!MGSetPosition(0.0f, 0u));
    config = mg_test_config;
    config.min_output_position_rad = -0.5f;
    config.max_output_position_rad = 0.5f;
    assert(MGInit(&config));
    assert(!MGSetPosition(0.6f, 0u) && !MGSetPosition(-0.6f, 0u));
    assert(MGSetPosition(0.5f, 0u));
}

static void CadenceAndClock(void)
{
    Reset();
    MGConfig config = mg_test_config;
    config.feedback_timeout_ms = 20u;
    config.control_period_ms = 5u;
    assert(MGInit(&config));
    Receive(mg_test_on, 0u);
    Receive(mg_test_state2, 0u);
    Receive(mg_test_multi, 0u);
    assert(MGSetSpeed(mg_test_target, 0u));
    Step(0u, true);
    assert(run_transmits == 1u && last_tx[0] == 0x9Au);
    Receive(mg_test_on, 5u);
    Step(5u, true);
    assert(control_transmits == 1u && last_control[0] == 0xA2u);
    Receive(mg_test_speed_reply, 5u);
    for (uint32_t now = 10u; now <= 80u; now += 5u)
    {
        clock_ms = now;
        const bool position = now >= 50u;
        assert(position ? MGSetPosition(mg_test_target, now) : MGSetSpeed(mg_test_target, now));
        const uint32_t before = control_transmits;
        Step(now, true);
        assert(MGReadStatus(now).faults == 0u);
        assert(control_transmits == before + 1u); // One A2/A4 on every configured period.
        assert(last_control[0] == (position ? 0xA4u : 0xA2u));
        if (last_tx[0] == 0x9Au)
            Receive(mg_test_on, now);
        else if (last_tx[0] == 0x9Cu)
            Receive(mg_test_state2, now);
        else if (last_tx[0] == 0x92u)
            Receive(mg_test_multi, now);
        else if (last_tx[0] == 0x94u)
        {
            const uint8_t single[8] = {0x94, 0, 0, 0, 0x10, 0x27, 0, 0};
            Receive(single, now);
        }
        Receive(mg_test_multi, now); // Keep 0x92 fresh across speed/position switching.
        Receive(position ? mg_test_position_reply : mg_test_speed_reply, now);
    }

    Reset();
    StartSpeed();
    // A CAN IRQ and a higher-priority command refresh cross the caller's tick.
    const uint32_t caller_time = clock_ms;
    Receive(mg_test_on, caller_time + 1u);
    Receive(mg_test_speed_reply, caller_time + 1u);
    assert(MGSetSpeed(mg_test_target, caller_time + 1u));
    assert(MGReadStatus(caller_time).online);
    MGTask(caller_time, true);
    assert(MGReadStatus(clock_ms).faults == 0u);
    assert(irq_mask == 0u);

    Reset();
    assert(MGInit(&config));
    assert(MGSetPosition(mg_test_target, 0u));
    Step(0u, true);
    assert(last_tx[0] == 0x9Au);
    Receive(mg_test_off, 0u);
    Step(5u, true);
    assert(last_tx[0] == 0x9Cu);
    Receive(mg_test_state2, 5u);
    Step(10u, true);
    assert(last_tx[0] == 0x92u);
    Receive(mg_test_multi, 10u);
    Step(15u, true);
    assert(run_transmits == 1u && last_tx[0] == 0x9Au);
    Receive(mg_test_on, 15u);
    Step(20u, true);
    assert(MGReadStatus(20u).faults == 0u);
    assert(control_transmits == 1u && last_control[0] == 0xA4u);
}

static void Interlocks(void)
{
    Reset();
    StartSpeed();
    Step(9u, false); // Protection is evaluated even between transmit periods.
    assert(MGReadStatus(9u).faults & MG_FAULT_SAFETY);
    assert(last_tx[0] == 0x81u); // Emergency stop bypasses the ordinary period.
    assert(!MGSetSpeed(mg_test_target, 10u));
    Step(10u, false);
    assert(last_tx[0] == 0x81u);
    Receive(mg_test_stop_ack, 10u);
    assert(MGClearFault());

    Reset();
    StartSpeed();
    mc02_can_diagnostics[1].bus_off_events = 1u; // CAN2 event must not affect the CAN3 MG.
    Step(8u, true);
    assert(!(MGReadStatus(8u).faults & MG_FAULT_BUS));
    mc02_can_diagnostics[2].bus_off_events = 1u; // CAN3 event must still stop motion.
    Step(9u, true);
    assert((MGReadStatus(9u).faults & MG_FAULT_BUS) && last_tx[0] == 0x81u);
    Receive(mg_test_stop_ack, 9u);
    mc02_can_diagnostics[2].bus_off = 1u;
    assert(!MGClearFault()); // CAN3 bus-off blocks local clear.
    mc02_can_diagnostics[2].bus_off = 0u;
    mc02_can_diagnostics[1].bus_off = 1u;
    assert(MGClearFault()); // CAN2 bus-off does not block the CAN3 MG.
    mc02_can_diagnostics[1].bus_off = 0u;

    Reset();
    StartSpeed();
    Step(100u, true);
    assert((MGReadStatus(100u).faults & MG_FAULT_COMMAND) && last_tx[0] == 0x81u);
    assert(MGReadStatus(100u).faults & MG_FAULT_FEEDBACK);
    assert(!MGClearFault());

    Reset();
    StartSpeed();
    Receive(mg_test_fault, 12u);
    Step(12u, true);
    assert((MGReadStatus(12u).faults & MG_FAULT_MOTOR) && last_tx[0] == 0x81u);
    Receive(mg_test_stop_ack, 12u);
    assert(!MGClearFault()); // A local reset never clears a real device fault.
}

static void DisabledRecovery(void)
{
    Reset();
    StartSpeed();
    Receive(mg_test_fault, 12u);
    Step(12u, true);
    Receive(mg_test_stop_ack, 12u);
    MGDisable();
    Step(13u, true);
    assert(last_tx[0] == 0x80u);
    Receive(mg_test_off_ack, 13u);
    assert(MGReadStatus(13u).mode == MG_DISABLED);
    Receive(mg_test_on, 13u); // Simulate device fault cleared and ON.
    Receive(mg_test_speed_reply, 13u);
    assert(MGClearFault());
    assert(MGReadStatus(13u).mode == MG_DISABLED);
    assert(MGSetSpeed(mg_test_target, 14u));
}

int main(void)
{
    ProtocolVersions();
    Configuration();
    BusHandleMapping();
    ReadOnlyDiagnostics();
    ControlAndStop();
    PositionRangeGate();
    Interlocks();
    LegacyActive();
    CadenceAndClock();
    DisabledRecovery();
    puts("MG V236/V240 protocol, read-only diagnostics and active control interlocks passed");
    return 0;
}
