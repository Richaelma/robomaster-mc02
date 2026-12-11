/**
 * @file test_motor_feedback_runtime.c
 * @brief CAN2/CAN3只收登记、候选反馈和时效回归。
 * @details
 * 由tests/run_offline_tests.py选择编译执行，合成物理参数只在fixtures/；通过不代表实车已验收。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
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
volatile CANBusDiagnostics mc02_can_diagnostics[3];
uint32_t HAL_GetTick(void) { return now; }
uint32_t __get_PRIMASK(void) { return irq_mask; }
void __disable_irq(void) { irq_mask = 1; }
void __set_PRIMASK(uint32_t value) { irq_mask = value; }
void DJIMotorControl(void) { }
void DJIMotorEmergencyStop(void) { }
uint8_t CANTransmit(CANInstance *instance, float timeout)
{
    (void)instance; (void)timeout;
    assert(!"receive-only runtime must not transmit");
    return 0;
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
    assert(listener_count < 3);
    CANInstance *can = &listeners[listener_count++];
    can->can_handle = config->can_handle;
    can->rx_id = config->rx_id;
    can->id = config->id;
    can->can_module_callback = config->can_module_callback;
    return can;
}

int main(void)
{
    MotorFeedbackInit();
    assert(SafetySystemReady() && p630_count == 2 && listener_count == 3);
    assert(listeners[0].rx_id == 0x143);
    assert(listeners[1].rx_id == 0x123 && listeners[2].rx_id == 0x124);
    // Only CAN listeners are registered. The protocol can request no enable/zero/control operation.
    CANInstance *yaw = &listeners[1];
    const uint8_t frame[8] = {0x17, 0x80, 0, 0x80, 0, 0, 20, 21};
    memcpy(yaw->rx_buff, frame, 8);
    yaw->rx_len = 8;
    yaw->can_module_callback(yaw);
    MotorDeviceStatus status = MotorManagerRead(MOTOR_YAW, 0, 20);
    assert(status.online && status.isolated && status.feedback.temperature_c == 21);
    assert(!(status.feedback.valid & MOTOR_VALID_POSITION));
    yaw->rx_len = 7;
    now = 1;
    yaw->can_module_callback(yaw);
    assert(mc02_motors[MOTOR_YAW].frames == 1);
    now = MC02_ACTUATOR_FEEDBACK_TIMEOUT_MS+1u;
    MotorFeedbackTask();
    assert(!mc02_motors[MOTOR_YAW].online && irq_mask == 0);
    assert(!MotorManagerRead(MOTOR_YAW, now, 20).feedback.valid);
    puts("CAN2/CAN3 receive-only runtime registration, raw validity and timeout passed");
    return 0;
}
