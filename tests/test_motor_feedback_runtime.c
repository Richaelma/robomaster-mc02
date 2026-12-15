/**
 * @file test_motor_feedback_runtime.c
 * @brief 新拓扑下只收登记、候选反馈、总线隔离和时效回归。
 * @details
 * 由tests/run_offline_tests.py选择编译执行，合成物理参数只在fixtures/；通过不代表实车已验收。
 * CAN2登记摩擦轮与Pitch，CAN3登记Yaw与MG；同一Master ID跨总线不得串扰。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-15
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "motor_task.h"
#include "motor_manager.h"
#include "dji_motor.h"
#include "safety.h"
#include "robot_def.h"

FDCAN_HandleTypeDef hfdcan1, hfdcan2, hfdcan3;
static CANInstance listeners[3];
static DJIMotorInstance passive_p630[2];
static unsigned listener_count, p630_count;
static uint32_t now, irq_mask;
static uint32_t tx_count, active_tx;
static uint8_t last_tx[8];
volatile CANBusDiagnostics mc02_can_diagnostics[3];
uint32_t HAL_GetTick(void) { return now; }
uint32_t __get_PRIMASK(void) { return irq_mask; }
void __disable_irq(void) { irq_mask = 1; }
void __set_PRIMASK(uint32_t value) { irq_mask = value; }
void DJIMotorControl(void) { }
void DJIMotorEmergencyStop(void) { }
uint8_t CANTransmit(CANInstance *instance, float timeout)
{
    (void)timeout;
    assert(instance != NULL);
    memcpy(last_tx, instance->tx_buff, sizeof(last_tx));
    ++tx_count;
    // Read-only polling may send query frames but never management/motion frames.
    if (last_tx[0] == 0x88u || last_tx[0] == 0x80u || last_tx[0] == 0x81u ||
        last_tx[0] == 0xA2u || last_tx[0] == 0xA4u)
        ++active_tx;
    return 1;
}
DJIMotorInstance *DJIMotorInitP630Feedback(CAN_Init_Config_s config, uint32_t timeout_ms)
{
    assert(config.can_handle == &hfdcan2 && timeout_ms > 0);
    assert(config.rx_id == 0x205u + p630_count);
    assert(p630_count < 2);
    return &passive_p630[p630_count++];
}
CANInstance *CANRegister(CAN_Init_Config_s *config)
{
    assert(config->can_handle == &hfdcan2 || config->can_handle == &hfdcan3);
    for (unsigned i = 0; i < listener_count; ++i)
        assert(listeners[i].can_handle != config->can_handle || listeners[i].rx_id != config->rx_id);
    assert(listener_count < 3);
    CANInstance *can = &listeners[listener_count++];
    can->can_handle = config->can_handle;
    can->tx_id = config->tx_id;
    can->rx_id = config->rx_id;
    can->id = config->id;
    can->can_module_callback = config->can_module_callback;
    return can;
}

static CANInstance *FindListener(FDCAN_HandleTypeDef *bus, uint16_t rx_id)
{
    for (unsigned i = 0; i < listener_count; ++i)
        if (listeners[i].can_handle == bus && listeners[i].rx_id == rx_id)
            return &listeners[i];
    assert(!"Expected CAN listener on the configured bus");
    return NULL;
}

static void Deliver(CANInstance *can, const uint8_t data[8], uint8_t length)
{
    memcpy(can->rx_buff, data, length);
    can->rx_len = length;
    can->can_module_callback(can);
}

int main(void)
{
    MotorFeedbackInit();
    assert(SafetySystemReady() && p630_count == 2 && listener_count == 3);
    // CAN2: two friction P630 listeners plus Pitch; CAN3: Yaw plus MG.
    CANInstance *pitch = FindListener(&hfdcan2, MC02_PITCH_MASTER_ID);
    CANInstance *yaw = FindListener(&hfdcan3, MC02_YAW_MASTER_ID);
    CANInstance *loader = FindListener(&hfdcan3, MC02_MG_FEEDBACK_ID);
    assert(pitch && yaw && loader && loader->tx_id == 0x143u);

    const uint8_t yaw_frame[8] = {0x17, 0x80, 0, 0x80, 0, 0, 20, 21};
    Deliver(yaw, yaw_frame, sizeof(yaw_frame));
    assert(mc02_motors[MOTOR_YAW].frames == 1 && mc02_motors[MOTOR_YAW].online &&
           mc02_motors[MOTOR_YAW].feedback.temperature_c == 21 &&
           mc02_motors[MOTOR_YAW].isolated);
    assert(!(mc02_motors[MOTOR_YAW].feedback.valid & MOTOR_VALID_POSITION));
    assert(mc02_motors[MOTOR_PITCH].frames == 0 && mc02_motors[MOTOR_LOADER].frames == 0);

    // Same Master ID on CAN2 as Yaw has on CAN3 must register independently and stay isolated.
    const uint8_t pitch_frame[8] = {0x18, 0x80, 0, 0x80, 0, 0, 22, 23};
    Deliver(pitch, pitch_frame, sizeof(pitch_frame));
    assert(mc02_motors[MOTOR_PITCH].frames == 1 &&
           mc02_motors[MOTOR_PITCH].feedback.temperature_c == 23);
    assert(mc02_motors[MOTOR_YAW].frames == 1 &&
           mc02_motors[MOTOR_YAW].feedback.temperature_c == 21);

    const uint8_t mg_frame[8] = {0x9A, 35, 0x60, 0x09, 0, 0, 0, 0};
    Deliver(loader, mg_frame, sizeof(mg_frame));
    assert(mc02_motors[MOTOR_LOADER].frames == 1 && mc02_motors[MOTOR_LOADER].online &&
           mc02_motors[MOTOR_LOADER].feedback.temperature_c == 35 &&
           mc02_motors[MOTOR_LOADER].feedback.raw[0] == 0x9A);
    assert(mc02_motors[MOTOR_YAW].frames == 1 && mc02_motors[MOTOR_PITCH].frames == 1);

    now = 1;
    Deliver(yaw, yaw_frame, 7);
    assert(mc02_motors[MOTOR_YAW].frames == 1);

    now = MC02_ACTUATOR_FEEDBACK_TIMEOUT_MS + 1u;
    MotorFeedbackTask();
    assert(!mc02_motors[MOTOR_YAW].online && !mc02_motors[MOTOR_PITCH].online &&
           !mc02_motors[MOTOR_LOADER].online && irq_mask == 0);
    assert(!MotorManagerRead(MOTOR_YAW, now, 20).feedback.valid);

    MotorControlTask();
    assert(irq_mask == 0 && tx_count != 0u && active_tx == 0u);
    assert(last_tx[0] == 0x9Au); // Only a read-only status query is sent.
    puts("CAN2/CAN3 receive-only registration, bus isolation, raw validity and timeout passed");
    return 0;
}
