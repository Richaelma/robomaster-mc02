/**
 * @file test_p630_speed.c
 * @brief 独立P630速度实例、分组槽位与故障隔离回归。
 * @details
 * 由tests/run_offline_tests.py选择编译执行，合成物理参数只在fixtures/；通过不代表实车已验收。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "dji_motor.h"
#include "motor_manager.h"
#include "safety.h"

FDCAN_HandleTypeDef hfdcan1, hfdcan2, hfdcan3;
volatile CANBusDiagnostics mc02_can_diagnostics[DEVICE_CAN_CNT];
static CANInstance listeners[DJI_MOTOR_CNT];
static DaemonInstance daemons[DJI_MOTOR_CNT];
static unsigned listener_count, daemon_count;
static uint32_t now_ms, irq_mask;
static int16_t current_commands[3][2][4];
static bool fail_low_group;
static DJIMotorInstance *stop_during_pid;
static unsigned pid_calls_until_stop;

uint32_t HAL_GetTick(void) { return now_ms; }
uint32_t __get_PRIMASK(void) { return irq_mask; }
void __disable_irq(void) { irq_mask = 1; }
void __set_PRIMASK(uint32_t value) { irq_mask = value; }
void StubLog(const char *format, ...) { (void)format; }
float DWT_GetTimeline_ms(void) { return (float)now_ms; }
float DWT_GetDeltaT(uint32_t *counter)
{
    (void)counter;
    if (pid_calls_until_stop && --pid_calls_until_stop == 0)
        DJIMotorStop(stop_during_pid);
    return 0.001f;
}

DaemonInstance *DaemonRegister(Daemon_Init_Config_s *config)
{
    assert(daemon_count < DJI_MOTOR_CNT);
    DaemonInstance *daemon = &daemons[daemon_count++];
    daemon->reload_count = config->reload_count;
    return daemon;
}
void DaemonReload(DaemonInstance *daemon) { daemon->temp_count = daemon->reload_count; }

CANInstance *CANRegister(CAN_Init_Config_s *config)
{
    for (unsigned i = 0; i < listener_count; ++i)
        if (listeners[i].can_handle == config->can_handle && listeners[i].rx_id == config->rx_id)
            return NULL;
    assert(listener_count < DJI_MOTOR_CNT);
    CANInstance *can = &listeners[listener_count++];
    can->can_handle = config->can_handle;
    can->tx_id = config->tx_id;
    can->rx_id = config->rx_id;
    can->id = config->id;
    can->can_module_callback = config->can_module_callback;
    return can;
}

uint8_t CANTransmit(CANInstance *can, float timeout)
{
    assert(irq_mask && timeout == 0.0f);
    assert(can->txconf.FDFormat == FDCAN_CLASSIC_CAN && can->txconf.DataLength == FDCAN_DLC_BYTES_8);
    const unsigned bus = can->can_handle == &hfdcan1 ? 0 : can->can_handle == &hfdcan2 ? 1 : 2;
    const unsigned group = can->txconf.Identifier == 0x200u ? 1 : 0;
    assert(can->txconf.Identifier == 0x200u || can->txconf.Identifier == 0x1ffu);
    if (bus == 1 && group == 1 && fail_low_group)
        return 0;
    for (unsigned slot = 0; slot < 4; ++slot)
        current_commands[bus][group][slot] = (int16_t)((uint16_t)can->tx_buff[2 * slot] << 8 |
                                                     can->tx_buff[2 * slot + 1]);
    return 1;
}

static Motor_Init_Config_s SpeedConfig(FDCAN_HandleTypeDef *bus, unsigned id)
{
    return (Motor_Init_Config_s){
        .motor_type = M3508,
        .can_init_config = {.can_handle = bus, .tx_id = id},
        .controller_setting_init_config = {.outer_loop_type = SPEED_LOOP, .close_loop_type = SPEED_LOOP,
            .speed_feedback_source = MOTOR_FEED},
        .controller_param_init_config.speed_PID = {.Kp = 1, .MaxOut = 1000},
    };
}

static void Feedback(DJIMotorInstance *motor, int16_t rpm, uint8_t fault)
{
    CANInstance *can = motor->motor_can_instance;
    const uint8_t frame[8] = {0, 0, (uint8_t)((uint16_t)rpm >> 8), (uint8_t)rpm, 0, 0, 30, fault};
    memcpy(can->rx_buff, frame, sizeof(frame));
    can->rx_len = sizeof(frame);
    can->can_module_callback(can);
}

static void ClearStoppedFault(DJIMotorInstance *motor)
{
    DJIMotorStop(motor);
    __disable_irq();
    (void)DJIMotorTakeDriveFault(motor);
    __set_PRIMASK(0);
}

static void RunRPM(DJIMotorInstance *motor, float rpm)
{
    DJIMotorSetRef(motor, rpm * 6.0f);
    DJIMotorEnable(motor);
}

static void ExpectLow(int16_t left, int16_t right)
{
    assert(current_commands[1][1][0] == left && current_commands[1][1][1] == right);
    assert(current_commands[1][1][2] == 0 && current_commands[1][1][3] == 0);
    assert(current_commands[0][1][0] == 0); // The stopped CAN1 wheel has an independent CAN buffer.
    assert(irq_mask == 0);
}

int main(void)
{
    Motor_Init_Config_s config = SpeedConfig(&hfdcan2, 0);
    assert(!DJIMotorInitP630Speed(&config, 1000, 20, 30));
    config.can_init_config.tx_id = 9;
    assert(!DJIMotorInitP630Speed(&config, 1000, 20, 30));
    config.can_init_config.tx_id = 5;
    assert(!DJIMotorInitP630Wheel(&config, 1000, 20, 30));

    DJIMotorInstance *motors[4];
    const unsigned ids[4] = {1, 2, 5, 8};
    for (unsigned i = 0; i < 4; ++i)
    {
        config = SpeedConfig(&hfdcan2, ids[i]);
        motors[i] = DJIMotorInitP630Speed(&config, 1000, 20, 30);
        assert(motors[i] && !motors[i]->group_interlock && motors[i]->stop_flag == MOTOR_STOP);
    }
    config = SpeedConfig(&hfdcan1, 1);
    DJIMotorInstance *wheel = DJIMotorInitP630Wheel(&config, 1000, 20, 30);
    assert(wheel && wheel->group_interlock);

    mc02_motors[MOTOR_FRICTION_LEFT].configured = true;
    mc02_motors[MOTOR_FRICTION_LEFT].device_id = 1;
    mc02_motors[MOTOR_FRICTION_LEFT].feedback_id = 0x201;
    mc02_motors[MOTOR_FRICTION_RIGHT].configured = true;
    mc02_motors[MOTOR_FRICTION_RIGHT].device_id = 2;
    mc02_motors[MOTOR_FRICTION_RIGHT].feedback_id = 0x202;

    RunRPM(motors[0], 60);
    DJIMotorControl();
    ExpectLow(0, 0);
    assert(motors[0]->drive_fault);
    for (unsigned i = 0; i < 4; ++i)
    {
        Feedback(motors[i], 0, 0);
        ClearStoppedFault(motors[i]);
    }

    RunRPM(motors[0], 60);
    RunRPM(motors[2], 30);
    DJIMotorControl();
    ExpectLow(360, 0);
    assert(current_commands[1][0][0] == 180 && current_commands[1][0][3] == 0);
    RunRPM(motors[1], 120);
    RunRPM(motors[3], -60);
    DJIMotorControl();
    ExpectLow(360, 720);
    assert(current_commands[1][0][0] == 180 && current_commands[1][0][3] == -360);

    stop_during_pid = motors[0];
    pid_calls_until_stop = 2;
    DJIMotorControl();
    ExpectLow(0, 720);
    assert(!pid_calls_until_stop && !motors[0]->motor_controller.speed_PID.HasHistory);
    RunRPM(motors[0], 60);
    DJIMotorControl();
    ExpectLow(360, 720);

    Feedback(motors[0], 0, 7);
    DJIMotorControl();
    ExpectLow(0, 720);
    Feedback(motors[0], 0, 0);
    DJIMotorControl();
    ExpectLow(0, 720);
    ClearStoppedFault(motors[0]);
    RunRPM(motors[0], 60);
    for (now_ms = 10; now_ms <= 20; now_ms += 10)
        for (unsigned i = 0; i < 4; ++i)
            Feedback(motors[i], 0, 0);
    now_ms = 31;
    for (unsigned i = 0; i < 4; ++i)
        Feedback(motors[i], 0, 0);
    RunRPM(motors[1], 120);
    RunRPM(motors[2], 30);
    RunRPM(motors[3], -60);
    DJIMotorControl();
    ExpectLow(0, 720); // Only the left reference expired.
    ClearStoppedFault(motors[0]);
    RunRPM(motors[0], 60);
    DJIMotorControl();
    ExpectLow(360, 720);

    for (now_ms = 40; now_ms <= 52; now_ms += 12)
        for (unsigned i = 1; i < 4; ++i)
            Feedback(motors[i], 0, 0);
    now_ms = 52;
    for (unsigned i = 0; i < 4; ++i)
        DJIMotorSetRef(motors[i], i == 1 ? 720 : 360);
    DJIMotorControl();
    ExpectLow(0, 720); // Only the left feedback expired.

    ++mc02_can_diagnostics[1].bus_off_events;
    DJIMotorControl();
    ExpectLow(0, 0);
    for (unsigned i = 0; i < 4; ++i)
    {
        Feedback(motors[i], 0, 0);
        ClearStoppedFault(motors[i]);
        RunRPM(motors[i], i == 1 ? 120 : 60);
    }
    DJIMotorControl();
    ExpectLow(360, 720);
    fail_low_group = true;
    DJIMotorControl();
    assert(motors[0]->drive_fault && motors[1]->drive_fault && !motors[2]->drive_fault);
    fail_low_group = false;
    DJIMotorControl();
    ExpectLow(0, 0);
    assert(current_commands[1][0][0] != 0 && current_commands[1][0][3] != 0);

    Feedback(motors[0], 12, 0);
    assert(motors[0]->measure.speed_aps > 60);
    MotorDeviceStatus status = MotorManagerRead(MOTOR_FRICTION_LEFT, now_ms, 20);
    assert(status.online && (status.feedback.valid & MOTOR_VALID_VELOCITY));
    assert(status.feedback.current_kind == MOTOR_CURRENT_TORQUE && status.feedback.velocity_rad_s > 1);
    SafetyLatchCritical(SAFETY_FAULT_ASSERT);
    DJIMotorControl();
    ExpectLow(0, 0);
    assert(current_commands[1][0][0] == 0 && current_commands[1][0][3] == 0);
    __disable_irq();
    DJIMotorEmergencyStop();
    __set_PRIMASK(0);
    for (unsigned i = 0; i < 4; ++i)
        assert(motors[i]->stop_flag == MOTOR_STOP);
    puts("P630 independent speed motors, both command groups, feedback and fault protection passed");
    return 0;
}
