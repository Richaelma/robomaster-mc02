/**
 * @file test_mg_control.c
 * @brief MG V236/V240主动帧、物理单位、启动和停止回归。
 * @details
 * 由tests/run_offline_tests.py选择编译执行，合成物理参数只在fixtures/；通过不代表实车已验收。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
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
static uint32_t control_transmits;
static uint32_t run_transmits;
static uint32_t irq_mask;
static bool fail_transmit;
static uint8_t last_tx[8];
static uint8_t last_control[8];
static MotorFeedback published;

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
        assert(irq_mask == 1u); // STOP cannot interleave between motion validation and enqueue.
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
    assert(bus == 2u && id == instance.rx_id);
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
    assert(instance.tx_id == 0x147u && instance.rx_id == 0x147u);
}

static void Start(void)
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
    assert(run_transmits == enables + 1u && last_tx[0] == 0x9Au);
    Receive(mg_test_run_ack, 4u);
    Step(6u, true);
    assert(last_tx[0] == 0x9Au); // An 0x88 echo alone does not confirm ON.
    Receive(mg_test_on, 6u);
    Step(8u, true);
    assert(last_tx[0] == 0x92u);
    Receive(mg_test_multi, 8u);
    Step(10u, true);
    assert(memcmp(last_tx, mg_test_speed_command, 8u) == 0);
    Receive(mg_test_speed_reply, 10u);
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
    assert(feedback.encoder.position_raw == 0u && !feedback.dual_encoder_valid);
    assert(LKMGFeedbackDecodeVersion(&feedback, mg_test_encoder236, 8u, 4u, 236u) == LK_MG_FEEDBACK_ENCODER);
    assert(feedback.encoder.position_raw == 0x123u && feedback.encoder.encoder_raw == 0x456u &&
           feedback.encoder.offset_raw == 0x333u);
    assert(LKMGFeedbackDecodeVersion(&feedback, mg_test_zero_multi, 8u, 5u, 240u) == LK_MG_FEEDBACK_MULTI_ANGLE);
    assert(feedback.multi_angle.angle_centideg == 0);
    assert(LKMGFeedbackDecodeVersion(&feedback, mg_test_on, 8u, 6u, 0u) == LK_MG_FEEDBACK_IGNORED);
    assert(LKMGFeedbackDecodeVersion(&feedback, mg_test_on, 7u, 7u, 240u) == LK_MG_FEEDBACK_IGNORED);
}

static void Configuration(void)
{
    MGConfig config = mg_test_config;
    config.protocol_version = 0u;
    registration_count = transmit_count = 0u;
    assert(!MGInit(&config));
    assert(registration_count == 0u);
    Step(0u, true);
    assert(transmit_count == 0u && !MGSetSpeed(mg_test_target, 0u));
    config = mg_test_config;
    config.current_a_per_lsb = 0.0f;
    assert(MGInit(&config));
    assert(!MGReadStatus(0u).configured);
    Step(0u, true);
    assert(transmit_count == 0u && !MGSetSpeed(mg_test_target, 0u));
    config = mg_test_config;
    config.output_enabled = false;
    assert(MGInit(&config));
    MGStop();
    MGDisable();
    Step(0u, true);
    assert(transmit_count == 0u);
    assert(MGReadParameter(0xE042u));
    assert(!MGReadParameter(0xE040u));
    Step(2u, false);
    assert(memcmp(last_tx, mg_test_read_version, 8u) == 0);
    Receive(mg_test_version_reply, 2u);
    MGStatus status = MGReadStatus(2u);
    assert(status.parameter.id == 0xE042u && status.parameter.type == 3u &&
           status.parameter.status == 0u && status.parameter.raw_value == 240u);
    assert(!MGReadParameter(0x1234u));

    config = mg_test_config;
    config.position_control_confirmed = false;
    assert(MGInit(&config));
    assert(!MGSetPosition(mg_test_target, 0u));
}

static void ControlAndStop(void)
{
    Reset();
    Start();
    assert(!MGReadParameter(0xE042u)); // Diagnostic reads cannot preempt a running control stream.
    MGStatus status = MGReadStatus(10u);
    assert(status.online && status.enabled && status.feedback.current_kind == MOTOR_CURRENT_TORQUE);
    assert(fabsf(status.feedback.current_a - 5.0f) < 1e-5f);
    assert(fabsf(status.feedback.velocity_rad_s + 1.745329252f) < 1e-5f);
    assert(fabsf(status.feedback.position_rad + 0.1945329252f) < 1e-5f);
    assert(published.valid & MOTOR_VALID_POSITION);
    assert(!status.raw.dual_encoder_valid);
    assert(!MGSetSpeed(mg_test_config.max_output_speed_rad_s * 2.0f, 12u));
    assert(MGSetPosition(mg_test_target, 12u));
    Step(12u, true);
    assert(memcmp(last_tx, mg_test_position_command, 8u) == 0);
    MGStop();
    fail_transmit = true;
    Step(14u, true);
    assert(last_tx[0] == 0x81u && MGReadStatus(14u).stop_pending);
    fail_transmit = false;
    Step(16u, true);
    assert(last_tx[0] == 0x81u && MGReadStatus(16u).stop_pending);
    Receive(mg_test_stop_ack, 16u);
    assert(!MGReadStatus(16u).stop_pending);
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
    assert(last_tx[0] == 0x92u);
    Receive(mg_test_zero_multi, 2u);
    Step(4u, true);
    assert(memcmp(last_tx, mg_test_speed_command, 8u) == 0);
    Receive(mg_test_speed_reply, 4u);
    const MGStatus status = MGReadStatus(4u);
    assert(status.enabled && status.online && status.raw.multi_angle.angle_centideg == 0);
    assert(status.feedback.valid & MOTOR_VALID_POSITION);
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
        else if (last_tx[0] == 0x92u)
            Receive(mg_test_multi, now);
        Receive(position ? mg_test_position_reply : mg_test_speed_reply, now);
    }

    Reset();
    Start();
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
    Start();
    Step(11u, false); // Protection is evaluated even between transmit periods.
    assert(MGReadStatus(11u).faults & MG_FAULT_SAFETY);
    assert(last_tx[0] == 0x81u); // Emergency stop bypasses the ordinary 2 ms period.
    assert(!MGSetSpeed(mg_test_target, 12u));
    Step(12u, false);
    assert(last_tx[0] == 0x81u);
    Receive(mg_test_stop_ack, 12u);
    assert(MGClearFault());

    Reset();
    Start();
    mc02_can_diagnostics[1].bus_off_events = 1u; // Recovery before this task must still stop motion.
    Step(12u, true);
    assert((MGReadStatus(12u).faults & MG_FAULT_BUS) && last_tx[0] == 0x81u);

    Reset();
    Start();
    Step(100u, true);
    assert((MGReadStatus(100u).faults & MG_FAULT_COMMAND) && last_tx[0] == 0x81u);
    assert(MGReadStatus(100u).faults & MG_FAULT_FEEDBACK);
    assert(!MGClearFault());

    Reset();
    Start();
    Receive(mg_test_fault, 12u);
    Step(12u, true);
    assert((MGReadStatus(12u).faults & MG_FAULT_MOTOR) && last_tx[0] == 0x81u);
    Receive(mg_test_stop_ack, 12u);
    assert(!MGClearFault()); // A local reset never clears a real device fault.
}

int main(void)
{
    ProtocolVersions();
    Configuration();
    ControlAndStop();
    Interlocks();
    LegacyActive();
    CadenceAndClock();
    puts("MG V236/V240 protocol, active CAN control and stop interlocks passed");
    return 0;
}
