/**
 * @file test_dm_control.c
 * @brief 真实J4310主动驱动与CAN BSP的协议/停止回归。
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
#include "dmmotor.h"
#include "motor_manager.h"
#include "safety.h"
#include "fixtures/dm_control_profile.h"

FDCAN_HandleTypeDef hfdcan1 = {.Init.StdFiltersNbr = 14};
FDCAN_HandleTypeDef hfdcan2 = {.Init.StdFiltersNbr = 14};
FDCAN_HandleTypeDef hfdcan3 = {.Init.StdFiltersNbr = 14};
static uint32_t now, irq_mask;
static unsigned filters, tx_count, enable_count, stop_count, abort_count;
static uint16_t filter_ids[2];
static FDCAN_HandleTypeDef *filter_buses[2];
static uint8_t last_frame[2][8];
static unsigned axis_tx[2];
static bool fail_tx, rx_pending;
static uint8_t bus_off[3];
static FDCAN_RxHeaderTypeDef rx_header;
static uint8_t rx_data[8];
static DMMotorInstance *stop_at_unlock;
static bool feedback_before_lock;
static void Feedback(unsigned axis, unsigned state);

uint32_t HAL_GetTick(void) { return now; }
uint32_t __get_PRIMASK(void) { return irq_mask; }
void __disable_irq(void)
{
    if (!irq_mask && feedback_before_lock)
    {
        feedback_before_lock = false;
        ++now;
        Feedback(0, 1); // CAN RX preempts immediately before the task masks interrupts.
    }
    irq_mask = 1;
}
void __set_PRIMASK(uint32_t mask)
{
    irq_mask = mask;
    if (mask == 0 && stop_at_unlock)
    {
        DMMotorInstance *motor = stop_at_unlock;
        stop_at_unlock = NULL;
        DMMotorStop(motor);
    }
}
float DWT_GetTimeline_ms(void) { assert(!"CAN must use zero wait"); return (float)now; }

static int BusOf(FDCAN_HandleTypeDef *can)
{
    return can == &hfdcan1 ? 0 : can == &hfdcan2 ? 1 : can == &hfdcan3 ? 2 : -1;
}

static FDCAN_HandleTypeDef *AxisBus(unsigned axis)
{
    return axis ? &hfdcan2 : &hfdcan3; // Yaw on CAN3, Pitch on CAN2.
}

static uint16_t AxisMaster(unsigned axis)
{
    return axis ? MC02_PITCH_MASTER_ID : MC02_YAW_MASTER_ID;
}

static bool Management(const uint8_t data[8])
{
    for (unsigned i = 0; i < 7; ++i)
        if (data[i] != 0xFF)
            return false;
    return true;
}

int HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *can, const FDCAN_FilterTypeDef *filter)
{
    assert((can == &hfdcan2 || can == &hfdcan3) && filters < 2 &&
           filter->IdType == FDCAN_STANDARD_ID);
    filter_buses[filters] = can;
    filter_ids[filters++] = (uint16_t)filter->FilterID1;
    return HAL_OK;
}
int HAL_FDCAN_ConfigRxFifoOverwrite(FDCAN_HandleTypeDef *c, uint32_t f, uint32_t m)
{ (void)c; (void)f; (void)m; return HAL_OK; }
int HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *c, uint32_t a, uint32_t b, uint32_t d, uint32_t e)
{ (void)c; (void)a; (void)b; (void)d; (void)e; return HAL_OK; }
int HAL_FDCAN_Start(FDCAN_HandleTypeDef *c)
{
    const int bus = BusOf(c);
    if (bus >= 0)
        bus_off[bus] = 0u;
    return HAL_OK;
}
int HAL_FDCAN_Stop(FDCAN_HandleTypeDef *c) { (void)c; return HAL_OK; }
int HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *c, uint32_t i, uint32_t b)
{ (void)c; (void)i; (void)b; return HAL_OK; }
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *c) { (void)c; return 1; }
int HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *can, FDCAN_TxHeaderTypeDef *header, uint8_t *data)
{
    assert(irq_mask && header->IdType == FDCAN_STANDARD_ID &&
           header->FDFormat == FDCAN_CLASSIC_CAN && header->DataLength == FDCAN_DLC_BYTES_8);
    const unsigned axis = (can == &hfdcan3 && header->Identifier == MC02_YAW_CAN_ID) ? 0u :
                          (can == &hfdcan2 && header->Identifier == MC02_PITCH_CAN_ID) ? 1u : 2u;
    assert(axis < 2u);
    if (fail_tx)
        return HAL_ERROR;
    memcpy(last_frame[axis], data, 8);
    ++tx_count;
    ++axis_tx[axis];
    if (Management(data))
    {
        assert(data[7] == 0xFC || data[7] == 0xFD); // Never save zero or clear an error.
        if (data[7] == 0xFC) ++enable_count; else ++stop_count;
    }
    return HAL_OK;
}
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *c, uint32_t f)
{ (void)c; (void)f; return rx_pending; }
int HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *c, uint32_t f, FDCAN_RxHeaderTypeDef *h, uint8_t *d)
{ (void)c; (void)f; *h = rx_header; memcpy(d, rx_data, 8); rx_pending = false; return HAL_OK; }
int HAL_FDCAN_GetErrorCounters(FDCAN_HandleTypeDef *c, FDCAN_ErrorCountersTypeDef *e)
{ (void)c; *e = (FDCAN_ErrorCountersTypeDef){0}; return HAL_OK; }
int HAL_FDCAN_GetProtocolStatus(FDCAN_HandleTypeDef *c, FDCAN_ProtocolStatusTypeDef *s)
{
    const int bus = BusOf(c);
    s->BusOff = bus >= 0 ? bus_off[bus] : 0u;
    return HAL_OK;
}
int HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *c, uint32_t buffers)
{
    assert((c == &hfdcan2 || c == &hfdcan3) && buffers == 0xFFFFFFFFu);
    ++abort_count;
    return HAL_OK;
}

static DMMotorConfig Config(unsigned axis)
{
    return (DMMotorConfig){
        .can_handle = AxisBus(axis),
        .device_id = axis ? MC02_PITCH_CAN_ID : MC02_YAW_CAN_ID,
        .master_id = axis ? MC02_PITCH_MASTER_ID : MC02_YAW_MASTER_ID,
        .position_limit_rad = DM_TEST_POSITION_LIMIT_RAD,
        .velocity_limit_rad_s = DM_TEST_VELOCITY_LIMIT_RAD_S,
        .torque_scale_nm = DM_TEST_TORQUE_SCALE_NM,
        .torque_limit_nm = axis ? DM_TEST_TORQUE_SCALE_NM : DM_TEST_TORQUE_LIMIT_NM,
        .feedback_timeout_ms = DM_TEST_FEEDBACK_TIMEOUT_MS,
        .command_timeout_ms = DM_TEST_COMMAND_TIMEOUT_MS,
        .control_period_ms = DM_TEST_CONTROL_PERIOD_MS,
        .protocol_confirmed = true,
    };
}

static void Receive(unsigned axis, const uint8_t data[8], unsigned size)
{
    rx_header = (FDCAN_RxHeaderTypeDef){.Identifier = AxisMaster(axis), .IdType = FDCAN_STANDARD_ID,
        .RxFrameType = FDCAN_DATA_FRAME, .DataLength = size << 16};
    memcpy(rx_data, data, 8);
    rx_pending = true;
    HAL_FDCAN_RxFifo0Callback(AxisBus(axis), FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    assert(!rx_pending && irq_mask == 0);
}

static void Feedback(unsigned axis, unsigned state)
{
    const uint8_t id = axis ? MC02_PITCH_CAN_ID : MC02_YAW_CAN_ID;
    const uint8_t frame[8] = {(uint8_t)((state << 4) | (id & 0xF)), 0x80, 0, 0x80, 0x08, 0,
                              30, 35};
    Receive(axis, frame, 8);
}

static void Step(void) { now += DM_TEST_CONTROL_PERIOD_MS; DMMotorControl(); }

static void Start(DMMotorInstance *motor, unsigned axis, const DMMITCommand *command)
{
    const unsigned previous = enable_count;
    assert(DMMotorSetMITCommand(motor, command));
    DMMotorControl();
    assert(enable_count == previous + 1 && last_frame[axis][7] == 0xFC);
    Feedback(axis, 1);
    Step();
    assert(DMMotorReadStatus(motor).state == DM_MOTOR_RUNNING);
}

static void AcknowledgeStop(DMMotorInstance *motor, unsigned axis)
{
    DMMotorStop(motor);
    DMMotorControl();
    assert(Management(last_frame[axis]) && last_frame[axis][7] == 0xFD);
    Feedback(axis, 0);
    assert(DMMotorReadStatus(motor).state == DM_MOTOR_STOPPED);
}

int main(void)
{
    DMMotorConfig config = Config(0), invalid = config;
    invalid.protocol_confirmed = false; assert(!DMMotorInit(&invalid));
    invalid = config; invalid.position_limit_rad = 0; assert(!DMMotorInit(&invalid));
    invalid = config; invalid.velocity_limit_rad_s = NAN; assert(!DMMotorInit(&invalid));
    invalid = config; invalid.torque_scale_nm = 0; assert(!DMMotorInit(&invalid));
    invalid = config; invalid.torque_limit_nm = 2 * config.torque_scale_nm; assert(!DMMotorInit(&invalid));
    invalid = config; invalid.control_period_ms = 0; assert(!DMMotorInit(&invalid));
    invalid = config; invalid.can_handle = &hfdcan1; assert(!DMMotorInit(&invalid));
    FDCAN_HandleTypeDef unknown = {0};
    invalid = config; invalid.can_handle = &unknown; assert(!DMMotorInit(&invalid));
    assert(filters == 0 && tx_count == 0);
    DMMotorInstance *yaw = DMMotorInit(&config);
    assert(yaw);
    invalid = Config(1); invalid.can_handle = &hfdcan3;
    invalid.device_id = config.device_id + 0x100; assert(!DMMotorInit(&invalid));
    invalid = Config(1); invalid.can_handle = &hfdcan3;
    invalid.master_id = config.master_id; assert(!DMMotorInit(&invalid));
    config = Config(1);
    DMMotorInstance *pitch = DMMotorInit(&config);
    assert(pitch && filters == 2 &&
           filter_buses[0] == &hfdcan3 && filter_ids[0] == MC02_YAW_MASTER_ID &&
           filter_buses[1] == &hfdcan2 && filter_ids[1] == MC02_PITCH_MASTER_ID &&
           !DMMotorInit(&config));
    DMMotorControl();
    DMMotorStop(yaw);
    DMMotorControl();
    assert(tx_count == 0);

    const uint8_t ambiguous[8] = {MC02_YAW_CAN_ID, 0, 0x33, 0, 0, 0, 0, 0};
    Receive(0, ambiguous, 8);
    assert(DMMotorReadStatus(yaw).rx_ambiguous == 1 && DMMotorReadStatus(yaw).frames == 0);
    uint8_t frame[8] = {MC02_PITCH_CAN_ID, 0, 0, 0, 0, 0, 20, 21};
    Receive(0, frame, 8);
    frame[0] = MC02_YAW_CAN_ID;
    Receive(0, frame, 7);
    assert(DMMotorReadStatus(yaw).frames == 0);
    Receive(0, frame, 8);
    DMMotorStatus status = DMMotorReadStatus(yaw);
    MotorDeviceStatus manager = MotorManagerRead(MOTOR_YAW, now, DM_TEST_FEEDBACK_TIMEOUT_MS);
    assert(status.online && status.feedback.position_rad == -DM_TEST_POSITION_LIMIT_RAD &&
           status.feedback.velocity_rad_s == -DM_TEST_VELOCITY_LIMIT_RAD_S &&
           status.feedback.torque_nm == -DM_TEST_TORQUE_SCALE_NM && manager.online &&
           manager.feedback.torque_nm == status.feedback.torque_nm &&
           memcmp(status.raw, manager.feedback.raw, 8) == 0);

    const DMMITCommand command = {.position_rad = DM_TEST_POSITION_LIMIT_RAD,
        .velocity_rad_s = -DM_TEST_VELOCITY_LIMIT_RAD_S, .kp = 500, .kd = 5,
        .torque_nm = 2 * DM_TEST_TORQUE_SCALE_NM};
    Start(yaw, 0, &command);
    const uint8_t expected[8] = {0xFF, 0xFF, 0x00, 0x0F, 0xFF, 0xFF, 0xF9, 0xFF};
    assert(memcmp(last_frame[0], expected, 8) == 0);
    const unsigned before_period = tx_count;
    DMMotorControl();
    assert(tx_count == before_period);
    feedback_before_lock = true;
    Step();
    assert(!DMMotorReadStatus(yaw).faults &&
           DMMotorReadStatus(yaw).state == DM_MOTOR_RUNNING);
    const DMMITCommand pure_torque = {.torque_nm = -2 * DM_TEST_TORQUE_SCALE_NM};
    Start(pitch, 1, &pure_torque);
    const uint8_t expected_pitch[8] = {0x7F, 0xFF, 0x7F, 0xF0, 0, 0, 0, 0};
    assert(memcmp(last_frame[1], expected_pitch, 8) == 0 && axis_tx[0] && axis_tx[1]);
    assert(!DMMotorClearFault(yaw));
    AcknowledgeStop(pitch, 1);

    DMMotorStop(yaw);
    fail_tx = true;
    DMMotorControl();
    assert(DMMotorReadStatus(yaw).faults & DM_FAULT_CAN_TX);
    const unsigned stops_before_retry = stop_count;
    const uint32_t failed_stop_ms = now;
    DMMotorEmergencyStop();
    fail_tx = false;
    DMMotorControl(); // Force retry even though the configured period has not elapsed.
    assert(now == failed_stop_ms && stop_count == stops_before_retry + 1);
    assert(last_frame[0][7] == 0xFD && !DMMotorSetMITCommand(yaw, &command));
    Feedback(0, 0);
    assert(DMMotorClearFault(yaw));
    unsigned previous = tx_count;
    Step();
    assert(tx_count == previous); // Clear does not replay the old target.
    Start(yaw, 0, &pure_torque);
    assert((last_frame[0][6] & 0xF) == 5 && last_frame[0][7] == 0xFF);

    now += DM_TEST_COMMAND_TIMEOUT_MS - 1;
    Feedback(0, 1);
    ++now;
    DMMotorControl();
    assert(DMMotorReadStatus(yaw).faults & DM_FAULT_COMMAND_TIMEOUT);
    assert(last_frame[0][7] == 0xFD);
    previous = enable_count;
    for (unsigned i = 0; i < 3; ++i)
    {
        Feedback(0, 0);
        assert(!DMMotorSetMITCommand(yaw, &pure_torque));
        Step();
    }
    assert(enable_count == previous);
    assert(DMMotorClearFault(yaw));
    Start(yaw, 0, &pure_torque);
    now = DMMotorReadStatus(yaw).timestamp_ms + DM_TEST_FEEDBACK_TIMEOUT_MS - 1;
    assert(DMMotorSetMITCommand(yaw, &pure_torque));
    ++now;
    DMMotorControl();
    assert(DMMotorReadStatus(yaw).faults & DM_FAULT_FEEDBACK_TIMEOUT);
    Feedback(0, 0);
    assert(DMMotorClearFault(yaw));

    assert(DMMotorSetMITCommand(yaw, &pure_torque));
    DMMotorControl(); // No acknowledgement after FC: do not send a normal target.
    previous = enable_count;
    now += DM_TEST_FEEDBACK_TIMEOUT_MS;
    DMMotorControl();
    assert(DMMotorReadStatus(yaw).faults & DM_FAULT_FEEDBACK_TIMEOUT);
    assert(enable_count == previous && last_frame[0][7] == 0xFD);
    Feedback(0, 0);
    assert(DMMotorClearFault(yaw));
    Start(yaw, 0, &pure_torque);
    Feedback(0, 8);
    assert(DMMotorReadStatus(yaw).faults & DM_FAULT_DEVICE);
    DMMotorControl();
    assert(last_frame[0][7] == 0xFD && !DMMotorClearFault(yaw));
    manager = MotorManagerRead(MOTOR_YAW, now, DM_TEST_FEEDBACK_TIMEOUT_MS);
    assert(manager.feedback.fault_code == 8 && manager.feedback.raw[0] == (0x80 | MC02_YAW_CAN_ID));
    Feedback(0, 0);
    assert(DMMotorClearFault(yaw));

    Start(yaw, 0, &pure_torque);
    bus_off[2] = 1u; // CAN3 belongs to Yaw.
    HAL_FDCAN_ErrorStatusCallback(&hfdcan3, FDCAN_IT_BUS_OFF);
    DMMotorControl();
    assert(DMMotorReadStatus(yaw).faults & DM_FAULT_BUS_OFF);
    assert(!(DMMotorReadStatus(pitch).faults & DM_FAULT_BUS_OFF));
    assert(!DMMotorClearFault(yaw));
    assert(DMMotorClearFault(pitch)); // CAN3 bus-off must not block the CAN2 axis.
    CANServiceTask();
    CANServiceTask(); // Observe the hardware state after the service restart.
    assert(abort_count == 1 && mc02_can_diagnostics[2].bus_off_events == 1 &&
           !mc02_can_diagnostics[2].bus_off);
    Step();
    assert(last_frame[0][7] == 0xFD);
    Feedback(0, 0);
    assert(DMMotorClearFault(yaw));
    assert(DMMotorClearFault(pitch));

    Start(pitch, 1, &pure_torque);
    bus_off[1] = 1u; // CAN2 belongs to Pitch.
    HAL_FDCAN_ErrorStatusCallback(&hfdcan2, FDCAN_IT_BUS_OFF);
    DMMotorControl();
    assert(DMMotorReadStatus(pitch).faults & DM_FAULT_BUS_OFF);
    assert(!(DMMotorReadStatus(yaw).faults & DM_FAULT_BUS_OFF));
    assert(!DMMotorClearFault(pitch));
    assert(DMMotorClearFault(yaw)); // CAN2 bus-off must not block the CAN3 axis.
    CANServiceTask();
    CANServiceTask();
    assert(abort_count == 2 && mc02_can_diagnostics[1].bus_off_events == 1 &&
           !mc02_can_diagnostics[1].bus_off && mc02_can_diagnostics[2].bus_off_events == 1);
    Step();
    assert(last_frame[1][7] == 0xFD);
    Feedback(1, 0);
    assert(DMMotorClearFault(pitch));
    assert(DMMotorClearFault(yaw));

    Start(yaw, 0, &pure_torque);
    mc02_safety.critical_faults = SAFETY_FAULT_ASSERT;
    DMMotorControl();
    assert(DMMotorReadStatus(yaw).faults & DM_FAULT_SAFETY);
    assert(last_frame[0][7] == 0xFD);
    mc02_safety.critical_faults = 0; // Host fixture only; production critical faults require reset.
    Feedback(0, 0);
    assert(DMMotorClearFault(yaw) && DMMotorClearFault(pitch));
    Start(yaw, 0, &pure_torque);
    DMMotorEmergencyStop();
    DMMotorControl();
    assert(DMMotorReadStatus(yaw).faults & DM_FAULT_SAFETY);
    assert(last_frame[0][7] == 0xFD);
    Feedback(0, 0);
    assert(DMMotorClearFault(yaw) && DMMotorClearFault(pitch));
    Start(yaw, 0, &pure_torque);
    stop_at_unlock = yaw;
    Step(); // A task stops the motor after the command snapshot and before the enqueue.
    assert(Management(last_frame[0]) && last_frame[0][7] == 0xFD);
    Feedback(0, 0);

    DMMITCommand invalid_command = pure_torque;
    invalid_command.kp = 501;
    assert(!DMMotorSetMITCommand(yaw, &invalid_command));
    assert(DMMotorReadStatus(yaw).faults & DM_FAULT_COMMAND);
    assert(DMMotorClearFault(yaw));
    DMMITCommand reserved = {.position_rad = DM_TEST_POSITION_LIMIT_RAD,
        .velocity_rad_s = DM_TEST_VELOCITY_LIMIT_RAD_S, .kp = 500, .kd = 5,
        .torque_nm = DM_TEST_TORQUE_SCALE_NM * (1.0f - 1.0f / 4095.0f)};
    assert(DMMotorSetMITCommand(pitch, &reserved));
    DMMotorControl();
    Feedback(1, 1);
    Step();
    assert(DMMotorReadStatus(pitch).faults & DM_FAULT_COMMAND);
    assert(Management(last_frame[1]) && last_frame[1][7] == 0xFD);
    assert(stop_count && enable_count && irq_mask == 0);
    puts("DM real CAN path, MIT packing, explicit enable/stop, timeouts and fault latches passed");
    return 0;
}
