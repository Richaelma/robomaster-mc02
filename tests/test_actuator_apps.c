/**
 * @file test_actuator_apps.c
 * @brief 真实Gimbal/Shoot应用的离线控制、反馈、时序和联锁验证。
 * @details
 * 由tests/run_offline_tests.py选择编译执行，合成物理参数只在fixtures/；通过不代表实车已验收。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-15
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "fixtures/actuator_profile.h"
#include "gimbal.h"
#include "shoot.h"
#include "dmmotor.h"
#include "dji_motor.h"
#include "mg_motor.h"
#include "ins_task.h"
#include "controller.h"
#include "control_math.h"
#include "motor_manager.h"
#include "safety.h"

FDCAN_HandleTypeDef hfdcan1, hfdcan2, hfdcan3;
volatile CANBusDiagnostics mc02_can_diagnostics[DEVICE_CAN_CNT];
static CANInstance listeners[CAN_MX_REGISTER_CNT];
static DaemonInstance daemons[DJI_MOTOR_CNT];
static unsigned listener_count, daemon_count;
static uint32_t now_ms = ACT_TEST_START_MS, irq_mask;
static INS_Snapshot sensor;
static bool refresh_during_ins_read;
static uint8_t stop_on_unlock; // 1=Gimbal, 2=Shoot: a newer upper command after the task snapshot.

typedef struct
{
    FDCAN_HandleTypeDef *bus;
    uint16_t id;
    uint8_t data[8];
    uint8_t last_control[8];
    unsigned count, enables, stops, controls;
} CapturedCAN;

static CapturedCAN transmitted[CAN_MX_REGISTER_CNT];
static unsigned transmitter_count, total_tx;

uint32_t HAL_GetTick(void) { return now_ms; }
uint32_t __get_PRIMASK(void) { return irq_mask; }
void __disable_irq(void) { irq_mask = 1; }
void __set_PRIMASK(uint32_t value)
{
    irq_mask = value;
    if (value == 0 && stop_on_unlock)
    {
        const uint8_t action = stop_on_unlock;
        stop_on_unlock = 0;
        if (action == 1) GimbalStop(); else ShootStop();
    }
}
void StubLog(const char *format, ...) { (void)format; }
float DWT_GetTimeline_ms(void) { return (float)now_ms; }
float DWT_GetDeltaT(uint32_t *counter) { (void)counter; return 0.001f; }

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
    assert(config->can_handle == &hfdcan2 || config->can_handle == &hfdcan3);
    for (unsigned i = 0; i < listener_count; ++i)
        assert(listeners[i].can_handle != config->can_handle || listeners[i].rx_id != config->rx_id);
    assert(listener_count < CAN_MX_REGISTER_CNT);
    CANInstance *can = &listeners[listener_count++];
    can->can_handle = config->can_handle;
    can->tx_id = config->tx_id;
    can->rx_id = config->rx_id;
    can->id = config->id;
    can->can_module_callback = config->can_module_callback;
    can->txconf.Identifier = config->tx_id;
    can->txconf.IdType = FDCAN_STANDARD_ID;
    can->txconf.TxFrameType = FDCAN_DATA_FRAME;
    can->txconf.FDFormat = FDCAN_CLASSIC_CAN;
    can->txconf.DataLength = FDCAN_DLC_BYTES_8;
    return can;
}

static CapturedCAN *Captured(FDCAN_HandleTypeDef *bus, uint16_t id)
{
    for (unsigned i = 0; i < transmitter_count; ++i)
        if (transmitted[i].bus == bus && transmitted[i].id == id)
            return &transmitted[i];
    assert(transmitter_count < CAN_MX_REGISTER_CNT);
    CapturedCAN *result = &transmitted[transmitter_count++];
    result->bus = bus;
    result->id = id;
    return result;
}

#if ACTUATOR_TEST_CONFIGURED
static FDCAN_HandleTypeDef *DmBus(unsigned axis)
{
    return axis ? &hfdcan2 : &hfdcan3; // Yaw on CAN3, Pitch on CAN2.
}

static uint16_t DmId(unsigned axis)
{
    return axis ? ACT_TEST_PITCH_ID : ACT_TEST_YAW_ID;
}

static uint16_t DmMaster(unsigned axis)
{
    return axis ? ACT_TEST_PITCH_MASTER : ACT_TEST_YAW_MASTER;
}

static CapturedCAN *DmFrame(unsigned axis)
{
    return Captured(DmBus(axis), DmId(axis));
}
#endif

static bool DMManagement(const uint8_t data[8])
{
    for (unsigned i = 0; i < 7; ++i)
        if (data[i] != 0xFF)
            return false;
    return true;
}

uint8_t CANTransmit(CANInstance *can, float timeout)
{
    assert(timeout == 0.0f);
    assert(can->txconf.FDFormat == FDCAN_CLASSIC_CAN && can->txconf.DataLength == FDCAN_DLC_BYTES_8);
    CapturedCAN *frame = Captured(can->can_handle, can->txconf.Identifier);
    memcpy(frame->data, can->tx_buff, sizeof(frame->data));
    ++frame->count;
    ++total_tx;
    const uint16_t id = (uint16_t)can->txconf.Identifier;
    const bool dm_frame = (can->can_handle == &hfdcan3 && id == ACT_TEST_YAW_ID) ||
                          (can->can_handle == &hfdcan2 && id == ACT_TEST_PITCH_ID);
    if (dm_frame)
    {
        assert(irq_mask);
        if (DMManagement(frame->data))
        {
            assert(frame->data[7] == 0xFC || frame->data[7] == 0xFD);
            if (frame->data[7] == 0xFC) ++frame->enables; else ++frame->stops;
        }
        else
            ++frame->controls;
    }
    else if (can->can_handle == &hfdcan3 && id == 0x140u + ACT_TEST_MG_ID)
    {
        const unsigned command = frame->data[0];
        assert(command != 0x80 && command != 0x9B); // App Stop preserves angle and never clears a device error.
        if (command == 0xA2 || command == 0xA4 || command == 0x88)
            assert(irq_mask);
        if (command == 0xA2 || command == 0xA4)
        {
            memcpy(frame->last_control, frame->data, sizeof(frame->data));
            ++frame->controls;
        }
        if (command == 0x88) ++frame->enables;
        if (command == 0x81) ++frame->stops;
    }
    else
        assert(irq_mask);
    return 1;
}

bool INSReadSnapshot(INS_Snapshot *snapshot, uint32_t sample_now)
{
    // A higher-priority INS publication can cross a tick unless snapshot+time are locked together.
    if (refresh_during_ins_read)
    {
        if (!irq_mask)
            ++now_ms;
        sensor.sample_time_ms = now_ms;
        refresh_during_ins_read = false;
    }
    *snapshot = sensor;
    snapshot->valid = snapshot->valid &&
        (uint32_t)(sample_now - snapshot->sample_time_ms) <= ACT_TEST_INS_STALE_MS;
    return snapshot->valid != 0;
}

static void ControlTick(void)
{
    DMMotorControl();
    DJIMotorControl();
    MGTask(now_ms, SafetySystemReady());
    assert(irq_mask == 0);
}

#if ACTUATOR_TEST_CONFIGURED
static const int directions[2] = ACT_TEST_DIRECTIONS;
static const float ratios[2] = ACT_TEST_RATIOS;
static const float zeros[2] = ACT_TEST_ZEROS;
static const float minimum[2] = ACT_TEST_MINIMUM;
static const float maximum[2] = ACT_TEST_MAXIMUM;

static void ExpectNear(float actual, float expected)
{
    if (!isfinite(actual) || fabsf(actual - expected) > ACT_TEST_FLOAT_TOLERANCE)
    {
        fprintf(stderr, "Expected %.6f, got %.6f at %lu ms\n", expected, actual, (unsigned long)now_ms);
        assert(0);
    }
}

static CANInstance *Listener(FDCAN_HandleTypeDef *bus, uint16_t id)
{
    for (unsigned i = 0; i < listener_count; ++i)
        if (listeners[i].can_handle == bus && listeners[i].rx_id == id)
            return &listeners[i];
    assert(!"Expected a registered feedback listener");
    return NULL;
}

static uint16_t Encode(float value, float scale, unsigned full_scale)
{
    assert(fabsf(value) <= scale);
    return (uint16_t)lroundf((value / scale + 1.0f) * 0.5f * full_scale);
}

static void ReceiveDM(unsigned axis, float joint, float rate, unsigned state)
{
    const uint16_t position = Encode(zeros[axis] + directions[axis]*ratios[axis]*joint,
                                     ACT_TEST_POSITION_SCALE, 65535u);
    const uint16_t velocity = Encode(directions[axis]*ratios[axis]*rate,
                                     ACT_TEST_VELOCITY_SCALE, 4095u);
    const uint16_t torque = Encode(0, ACT_TEST_TORQUE_SCALE, 4095u);
    const uint8_t device = axis ? ACT_TEST_PITCH_ID : ACT_TEST_YAW_ID;
    const uint8_t data[8] = {(uint8_t)((state << 4) | device), position >> 8, position,
        velocity >> 4, (uint8_t)((velocity << 4) | (torque >> 8)), torque, 30, 35};
    CANInstance *can = Listener(DmBus(axis), DmMaster(axis));
    memcpy(can->rx_buff, data, sizeof(data));
    can->rx_len = sizeof(data);
    can->can_module_callback(can);
}

static void ReceiveJoints(float yaw, float pitch, float yaw_rate, float pitch_rate, unsigned state)
{
    ReceiveDM(0, yaw, yaw_rate, state);
    ReceiveDM(1, pitch, pitch_rate, state);
}

static void SetINS(float yaw, float pitch, const float gyro[3])
{
    sensor = (INS_Snapshot){.valid = 1, .installation_confirmed = 1, .bias_confirmed = 1,
        .sensor_ready = 1, .sample_time_ms = now_ms};
    QuaternionFromEuler(yaw, pitch, 0, sensor.quaternion);
    memcpy(sensor.attitude.Gyro, gyro, sizeof(sensor.attitude.Gyro));
}

static float SentTorque(unsigned axis)
{
    const CapturedCAN *frame = DmFrame(axis);
    assert(!DMManagement(frame->data));
    assert((frame->data[3] & 0xFu) == 0 && frame->data[4] == 0 && frame->data[5] == 0);
    const unsigned raw = ((unsigned)(frame->data[6] & 0xFu) << 8) | frame->data[7];
    return ((float)raw * (2.0f / 4095.0f) - 1.0f) * ACT_TEST_TORQUE_SCALE;
}

static void AssertBothStopped(void)
{
    assert(GimbalReadFeedback()->mode == GIMBAL_ZERO_FORCE);
    for (unsigned axis = 0; axis < 2; ++axis)
    {
        const CapturedCAN *frame = DmFrame(axis);
        assert(DMManagement(frame->data) && frame->data[7] == 0xFD);
        assert(GimbalReadFeedback()->torque_command_nm[axis] == 0);
    }
}

static void ClearGimbal(void)
{
    GimbalStop();
    GimbalTask();
    ControlTick();
    ReceiveJoints(0, 0, 0, 0, 0);
    const Gimbal_Ctrl_Cmd_s clear = {.clear_fault = true};
    GimbalSetCommand(&clear);
    GimbalTask();
    assert(!GimbalReadFeedback()->faults);
    const unsigned enables = DmFrame(0)->enables + DmFrame(1)->enables;
    ++now_ms;
    ControlTick();
    assert(enables == DmFrame(0)->enables + DmFrame(1)->enables);
}

static void StartGimbal(const Gimbal_Ctrl_Cmd_s *command, float joint_pitch)
{
    const float stationary[3] = {0};
    SetINS(0, 0, stationary);
    ReceiveJoints(0, joint_pitch, 0, 0, 0);
    GimbalSetCommand(command);
    GimbalTask();
    assert(!GimbalReadFeedback()->faults);
    const unsigned enables = DmFrame(0)->enables + DmFrame(1)->enables;
    ControlTick();
    assert(enables + 2 == DmFrame(0)->enables + DmFrame(1)->enables);
    ReceiveJoints(0, joint_pitch, 0, 0, 1);
    ++now_ms;
    ControlTick();
    assert(DmFrame(0)->controls && DmFrame(1)->controls);
}

static Gimbal_Ctrl_Cmd_s FreeCommand(void)
{
    return (Gimbal_Ctrl_Cmd_s){.gimbal_mode = GIMBAL_FREE_MODE,
        .yaw_rad = ACT_TEST_FREE_YAW, .pitch_rad = ACT_TEST_FREE_PITCH,
        .rate_feedforward_rad_s = {ACT_TEST_YAW_FF, ACT_TEST_PITCH_FF}};
}

static void TestGimbal(void)
{
    assert(GimbalReadFeedback()->configured && !GimbalReadFeedback()->isolated);
    assert(listener_count == 2 && !total_tx);
    ControlTick();
    assert(!total_tx); // Registration and no upper command remain silent.

    Gimbal_Ctrl_Cmd_s command = FreeCommand();
    StartGimbal(&command, 0);
    const float rates[2] = {ACT_TEST_POSITION_KP*ACT_TEST_FREE_YAW + ACT_TEST_YAW_FF,
                           ACT_TEST_POSITION_KP*ACT_TEST_FREE_PITCH + ACT_TEST_PITCH_FF};
    for (unsigned i = 0; i < 2; ++i)
    {
        ExpectNear(GimbalReadFeedback()->joint_angle_rad[i], 0);
        ExpectNear(GimbalReadFeedback()->reference_joint_rate_rad_s[i], rates[i]);
        ExpectNear(SentTorque(i), directions[i]*ACT_TEST_VELOCITY_KP*rates[i]);
    }
    uint8_t held[8];
    memcpy(held, DmFrame(0)->data, sizeof(held));
    const unsigned count = DmFrame(0)->count;
    for (unsigned i = 0; i < 4; ++i)
    {
        ++now_ms;
        ControlTick();
        assert(!memcmp(held, DmFrame(0)->data, sizeof(held)));
    }
    assert(DmFrame(0)->count == count + 4);
    GimbalTask(); // The existing 5 ms application period updates the held 1 ms torque command.
    command.yaw_rad = ACT_TEST_OUTSIDE_TARGET;
    command.pitch_rad = -ACT_TEST_OUTSIDE_TARGET;
    ReceiveJoints(maximum[0]+ACT_TEST_LIMIT_MARGIN, minimum[1]-ACT_TEST_LIMIT_MARGIN, 0, 0, 1);
    GimbalSetCommand(&command);
    GimbalTask();
    ExpectNear(GimbalReadFeedback()->reference_joint_rate_rad_s[0], 0);
    ExpectNear(GimbalReadFeedback()->reference_joint_rate_rad_s[1], 0);
    ClearGimbal();

    command = (Gimbal_Ctrl_Cmd_s){.gimbal_mode = GIMBAL_GYRO_MODE,
        .yaw_rad = ACT_TEST_INS_YAW, .pitch_rad = ACT_TEST_INS_PITCH};
    StartGimbal(&command, ACT_TEST_JOINT_PITCH);
    const float stationary[3] = {0};
    SetINS(ACT_TEST_INS_YAW, ACT_TEST_INS_PITCH, stationary);
    ReceiveJoints(0, ACT_TEST_JOINT_PITCH, -ACT_TEST_SPIN, 0, 1);
    refresh_during_ins_read = true;
    GimbalTask();
    assert(!GimbalReadFeedback()->faults && GimbalReadFeedback()->base_rate_valid);
    ExpectNear(GimbalReadFeedback()->reference_joint_rate_rad_s[0], -ACT_TEST_SPIN);
    ExpectNear(GimbalReadFeedback()->torque_command_nm[0], 0);
    const float yaw_axis[3] = {-sinf(ACT_TEST_JOINT_PITCH), 0, cosf(ACT_TEST_JOINT_PITCH)};
    for (unsigned i = 0; i < 3; ++i)
        ExpectNear(GimbalReadFeedback()->base_rate_body_rad_s[i], yaw_axis[i]*ACT_TEST_SPIN);
    float spin_gyro[3];
    for (unsigned i = 0; i < 3; ++i)
        spin_gyro[i] = yaw_axis[i]*ACT_TEST_SPIN;
    SetINS(ACT_TEST_INS_YAW, ACT_TEST_INS_PITCH, spin_gyro);
    ReceiveJoints(0, ACT_TEST_JOINT_PITCH, 0, 0, 1);
    GimbalTask();
    ExpectNear(GimbalReadFeedback()->reference_joint_rate_rad_s[0], -ACT_TEST_SPIN);
    ExpectNear(GimbalReadFeedback()->torque_command_nm[0], -ACT_TEST_VELOCITY_KP*ACT_TEST_SPIN);

    const float wrap = ACT_TEST_WRAP_DEGREES*(CONTROL_PI/180.0f);
    SetINS(wrap, 0, stationary);
    ReceiveJoints(0, 0, 0, 0, 1);
    command.yaw_rad = -wrap;
    command.pitch_rad = 0;
    GimbalSetCommand(&command);
    GimbalTask();
    ExpectNear(GimbalReadFeedback()->reference_joint_rate_rad_s[0],
               ACT_TEST_POSITION_KP*(2.0f*CONTROL_PI-2.0f*wrap));
    sensor.valid = 0;
    GimbalTask();
    assert(GimbalReadFeedback()->faults & GIMBAL_FAULT_IMU);
    ControlTick();
    AssertBothStopped();
    ClearGimbal();

    command = FreeCommand();
    StartGimbal(&command, 0);
    for (unsigned i = 0; i < ACT_TEST_FEEDBACK_MS; ++i)
    {
        ++now_ms;
        ReceiveDM(0, 0, 0, 1); // Only Pitch loses feedback.
        ControlTick();
    }
    GimbalTask();
    assert(GimbalReadFeedback()->faults & GIMBAL_FAULT_MOTOR);
    ControlTick();
    AssertBothStopped();
    ClearGimbal();

    StartGimbal(&command, 0);
    ReceiveDM(0, 0, 0, 2);
    GimbalTask();
    ControlTick();
    AssertBothStopped();
    const Gimbal_Ctrl_Cmd_s clear = {.clear_fault = true};
    GimbalSetCommand(&clear);
    GimbalTask();
    assert(GimbalReadFeedback()->faults); // A real device error cannot be acknowledged locally.
    ClearGimbal();

    StartGimbal(&command, 0);
    now_ms += ACT_TEST_COMMAND_MS;
    ReceiveJoints(0, 0, 0, 0, 1);
    GimbalTask();
    assert(GimbalReadFeedback()->faults & GIMBAL_FAULT_COMMAND);
    ControlTick();
    AssertBothStopped();
    ClearGimbal();
    StartGimbal(&command, 0);
    stop_on_unlock = 1;
    GimbalTask();
    ControlTick();
    GimbalTask();
    AssertBothStopped(); // The old application snapshot must not undo a newer Stop.
    ClearGimbal();
}

static void ReceiveOn(FDCAN_HandleTypeDef *bus, uint16_t id, const uint8_t data[8])
{
    CANInstance *can = Listener(bus, id);
    memcpy(can->rx_buff, data, sizeof(can->rx_buff));
    can->rx_len = sizeof(can->rx_buff);
    can->can_module_callback(can);
}

static void ReceiveCAN2(uint16_t id, const uint8_t data[8])
{
    ReceiveOn(&hfdcan2, id, data);
}

static void ReceiveCAN3(uint16_t id, const uint8_t data[8])
{
    ReceiveOn(&hfdcan3, id, data);
}

static void ReceiveFriction(int16_t left_rpm, int16_t right_rpm, uint8_t left_fault)
{
    const int16_t rpm[2] = {left_rpm, right_rpm};
    for (unsigned i = 0; i < 2; ++i)
    {
        const uint8_t data[8] = {0, 0, (uint8_t)((uint16_t)rpm[i] >> 8), (uint8_t)rpm[i],
            0, 0, 30, i == 0 ? left_fault : 0};
        ReceiveCAN2(0x200u + (i ? ACT_TEST_RIGHT_ID : ACT_TEST_LEFT_ID), data);
    }
}

static void ReceiveLoader(bool running)
{
    const uint8_t status1[8] = {0x9A, 30, 0x60, 0x09, 0, 0, running ? 0x30 : 0x20, 0};
    const int16_t speed = (int16_t)lroundf(ACT_TEST_MG_SPEED*ACT_TEST_MG_DIRECTION*
                                          ACT_TEST_MG_RATIO*(180.0f/CONTROL_PI));
    const uint8_t status2[8] = {0x9C, 30, 0, 0, (uint8_t)speed,
        (uint8_t)((uint16_t)speed >> 8), 0x23, 0x01};
    const int64_t angle = llroundf((ACT_TEST_MG_MEASURED_POSITION + ACT_TEST_MG_ZERO)*
        ACT_TEST_MG_DIRECTION*ACT_TEST_MG_RATIO*(18000.0f/CONTROL_PI));
    uint8_t position[8] = {0x92};
    for (unsigned i = 0; i < 7; ++i)
        position[i+1] = (uint8_t)((uint64_t)angle >> (8u*i));
    ReceiveCAN3(ACT_TEST_MG_FEEDBACK_ID, status1);
    ReceiveCAN3(ACT_TEST_MG_FEEDBACK_ID, status2);
    ReceiveCAN3(ACT_TEST_MG_FEEDBACK_ID, position);
}

static int16_t FrictionCommand(unsigned side)
{
    const CapturedCAN *frame = Captured(&hfdcan2, 0x200u);
    const unsigned slot = (side ? ACT_TEST_RIGHT_ID : ACT_TEST_LEFT_ID)-1;
    return (int16_t)((uint16_t)frame->data[2*slot] << 8 | frame->data[2*slot+1]);
}

static int32_t ReadSigned32(const uint8_t data[4])
{
    return (int32_t)((uint32_t)data[0] | (uint32_t)data[1] << 8 |
                     (uint32_t)data[2] << 16 | (uint32_t)data[3] << 24);
}

static void ClearShoot(void)
{
    ShootStop();
    ShootTask();
    now_ms += ACT_TEST_MG_PERIOD_MS;
    ControlTick();
    const uint8_t stop_ack[8] = {0x81};
    ReceiveCAN3(ACT_TEST_MG_FEEDBACK_ID, stop_ack);
    ReceiveFriction(0, 0, 0);
    ReceiveLoader(false);
    const Shoot_Ctrl_Cmd_s clear = {.clear_fault = true};
    ShootSetCommand(&clear);
    ShootTask();
    assert(!ShootReadFeedback()->faults && !ShootReadFeedback()->enabled_mask);
}

static void RunLoader(const Shoot_Ctrl_Cmd_s *command, unsigned expected_code)
{
    CapturedCAN *loader = Captured(&hfdcan3, 0x140u + ACT_TEST_MG_ID);
    const unsigned initial_controls = loader->controls;
    bool running = MGReadStatus(now_ms).enabled;
    ShootSetCommand(command);
    for (unsigned i = 0; i < 8u*ACT_TEST_MG_PERIOD_MS; ++i)
    {
        ++now_ms;
        ReceiveFriction(0, 0, 0);
        ReceiveLoader(running);
        if (i % 5u == 0)
        {
            ShootSetCommand(command);
            ShootTask();
        }
        ControlTick();
        running = loader->enables != 0;
        if (loader->controls > initial_controls && loader->last_control[0] == expected_code)
            return;
    }
    assert(!"MG queries must leave transmit slots for actual motion commands");
}

static void TestShoot(void)
{
    const unsigned before_init = total_tx;
    ShootInit();
    assert(listener_count == 5 && total_tx == before_init);
    assert(ShootReadFeedback()->configured_mask == 7 && !ShootReadFeedback()->isolated);
    ReceiveFriction(0, 0, 0);
    ReceiveLoader(false);
    Shoot_Ctrl_Cmd_s command = {.shoot_mode = SHOOT_ON, .friction_enable_mask = 1,
        .friction_rpm = {ACT_TEST_LEFT_RPM, ACT_TEST_RIGHT_RPM}};
    ShootSetCommand(&command);
    ShootTask();
    ControlTick();
    assert(FrictionCommand(0) == (int16_t)(6*ACT_TEST_LEFT_RPM) && FrictionCommand(1) == 0);
    command.friction_enable_mask = 2;
    ShootSetCommand(&command);
    ShootTask();
    ControlTick();
    assert(FrictionCommand(0) == 0 && FrictionCommand(1) == -(int16_t)(6*ACT_TEST_RIGHT_RPM));
    command.friction_enable_mask = 3;
    ShootSetCommand(&command);
    ShootTask();
    ControlTick();
    assert(FrictionCommand(0) == (int16_t)(6*ACT_TEST_LEFT_RPM) &&
           FrictionCommand(1) == -(int16_t)(6*ACT_TEST_RIGHT_RPM));

    command.loader_mode = LOAD_SPEED;
    command.loader_speed_rad_s = ACT_TEST_MG_SPEED;
    RunLoader(&command, 0xA2);
    CapturedCAN *loader = Captured(&hfdcan3, 0x140u + ACT_TEST_MG_ID);
    assert(loader->enables && loader->controls);
    assert((loader->last_control[2] | (unsigned)loader->last_control[3] << 8) ==
           (unsigned)(ACT_TEST_MG_CURRENT_LIMIT/ACT_TEST_MG_CURRENT_SCALE));
    assert(ReadSigned32(loader->last_control+4) ==
           (int32_t)lroundf(ACT_TEST_MG_SPEED*ACT_TEST_MG_DIRECTION*ACT_TEST_MG_RATIO*(18000.0f/CONTROL_PI)));
    ShootTask();
    assert(ShootReadFeedback()->loader_enabled && ShootReadFeedback()->loader_position_valid);
    ExpectNear(ShootReadFeedback()->loader_speed_rad_s, ACT_TEST_MG_SPEED);
    ExpectNear(ShootReadFeedback()->loader_position_rad, ACT_TEST_MG_MEASURED_POSITION);
    const MotorDeviceStatus motor = MotorManagerRead(MOTOR_LOADER, now_ms, ACT_TEST_FEEDBACK_MS);
    assert(motor.online && motor.feedback_id == ACT_TEST_MG_FEEDBACK_ID && !motor.isolated);
    ExpectNear(motor.feedback.position_rad, ACT_TEST_MG_MEASURED_POSITION);

    command.loader_mode = LOAD_POSITION;
    command.loader_position_rad = ACT_TEST_MG_POSITION;
    RunLoader(&command, 0xA4);
    assert(ReadSigned32(loader->last_control+4) ==
           (int32_t)lroundf((ACT_TEST_MG_POSITION + ACT_TEST_MG_ZERO)*ACT_TEST_MG_DIRECTION*
                            ACT_TEST_MG_RATIO*(18000.0f/CONTROL_PI)));
    ReceiveFriction(ACT_TEST_LEFT_MEASURED_RPM, ACT_TEST_RIGHT_MEASURED_RPM, 0);
    ShootTask();
    assert(ShootReadFeedback()->friction_rpm[0] > 0 && ShootReadFeedback()->friction_rpm[1] > 0);
    ReceiveFriction(0, 0, 7);
    ControlTick();
    ShootTask();
    ControlTick();
    assert(ShootReadFeedback()->faults & SHOOT_FAULT_LEFT);
    assert(!(ShootReadFeedback()->faults & SHOOT_FAULT_RIGHT));
    assert(FrictionCommand(0) == 0 && FrictionCommand(1) != 0);
    ReceiveFriction(0, 0, 0);
    ShootTask();
    ControlTick();
    assert(FrictionCommand(0) == 0); // Fresh feedback does not silently clear the application latch.
    ClearShoot();

    command.loader_mode = LOAD_STOP;
    ShootSetCommand(&command);
    ShootTask();
    ControlTick();
    stop_on_unlock = 2;
    ShootTask();
    ControlTick();
    assert(FrictionCommand(0) == 0 && FrictionCommand(1) == 0);
    ShootTask();
    assert(!ShootReadFeedback()->enabled_mask);
    ClearShoot();

    ShootSetCommand(&command);
    ShootTask();
    ControlTick();
    now_ms += ACT_TEST_COMMAND_MS;
    ReceiveFriction(0, 0, 0);
    ReceiveLoader(false);
    ShootTask();
    ControlTick();
    assert(ShootReadFeedback()->faults & SHOOT_FAULT_COMMAND);
    assert(FrictionCommand(0) == 0 && FrictionCommand(1) == 0);
    ClearShoot();

    command.loader_mode = LOAD_SPEED;
    RunLoader(&command, 0xA2);
}
#endif

int main(void)
{
    GimbalInit();
#if ACTUATOR_TEST_CONFIGURED
    TestGimbal();
    TestShoot();
    ClearGimbal();
    const Gimbal_Ctrl_Cmd_s command = FreeCommand();
    StartGimbal(&command, 0);
    SafetyLatchCritical(SAFETY_FAULT_ASSERT);
    GimbalTask();
    ShootTask();
    now_ms += ACT_TEST_MG_PERIOD_MS;
    ControlTick();
    AssertBothStopped();
    assert(FrictionCommand(0) == 0 && FrictionCommand(1) == 0);
    assert(MGReadStatus(now_ms).mode == MG_STOPPED);
    puts("Real Gimbal/Shoot apps and five motor drivers: control, feedback, cadence and fault recovery passed");
#else
    ShootInit();
    const Gimbal_Ctrl_Cmd_s command = {.gimbal_mode = GIMBAL_GYRO_MODE,
        .yaw_rad = ACT_TEST_FREE_YAW, .pitch_rad = ACT_TEST_FREE_PITCH};
    GimbalSetCommand(&command);
    GimbalTask();
    const Shoot_Ctrl_Cmd_s shoot = {.shoot_mode = SHOOT_ON, .friction_enable_mask = 3,
        .friction_rpm = {ACT_TEST_LEFT_RPM, ACT_TEST_RIGHT_RPM}, .loader_mode = LOAD_SPEED,
        .loader_speed_rad_s = ACT_TEST_MG_SPEED};
    ShootSetCommand(&shoot);
    ShootTask();
    ControlTick();
    GimbalStop();
    ShootStop();
    GimbalTask();
    ShootTask();
    ControlTick();
    assert(!listener_count && !total_tx && !GimbalReadFeedback()->configured &&
           !ShootReadFeedback()->configured_mask);
    puts("Unconfigured actuator applications registered no motors and sent no CAN frames");
#endif
    return 0;
}
