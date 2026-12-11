#include "dmmotor.h"

#include <math.h>
#include <string.h>
#include "motor_manager.h"
#include "safety.h"

enum { DM_ENABLE = 0xFC, DM_DISABLE = 0xFD };

struct DMMotorInstance
{
    DMMotorConfig config;
    DmFeedbackConfig decode_config;
    CANInstance *can;
    DMMITCommand command;
    DMMotorStatus status;
    uint32_t last_command_ms;
    uint32_t start_ms;
    uint32_t last_send_ms;
    uint32_t enable_feedback_frames;
    uint32_t bus_off_epoch;
    uint32_t command_generation;
    bool enable_queued;
    bool stop_pending;
    bool stop_queued;
    bool send_due;
};

static DMMotorInstance motors[DM_MOTOR_CNT];
static unsigned motor_count;

static bool FeedbackFresh(const DMMotorInstance *motor, uint32_t now)
{
    return motor->status.frames != 0 &&
           (uint32_t)(now - motor->status.timestamp_ms) < motor->config.feedback_timeout_ms;
}

// Caller holds the short interrupt lock used for task/ISR shared state.
static void StopLocked(DMMotorInstance *motor)
{
    const bool active = motor->status.state != DM_MOTOR_STOPPED ||
                        (motor->status.frames != 0 && motor->status.feedback.status == 1);
    if (active)
    {
        if (!motor->stop_pending)
        {
            motor->stop_pending = true;
            motor->stop_queued = false;
            motor->send_due = true;
        }
        ++motor->command_generation;
    }
    motor->status.state = DM_MOTOR_STOPPED;
}

static void LatchFaultLocked(DMMotorInstance *motor, uint32_t faults)
{
    motor->status.faults |= faults;
    StopLocked(motor);
}

static void ObserveSystemFaultsLocked(DMMotorInstance *motor)
{
    const uint32_t epoch = mc02_can_diagnostics[2].bus_off_events;
    if (epoch != motor->bus_off_epoch || mc02_can_diagnostics[2].bus_off)
        LatchFaultLocked(motor, DM_FAULT_BUS_OFF);
    motor->bus_off_epoch = epoch;
    if (!SafetySystemReady())
        LatchFaultLocked(motor, DM_FAULT_SAFETY);
}

static void ObserveTimeoutsLocked(DMMotorInstance *motor, uint32_t now)
{
    if (motor->status.state == DM_MOTOR_STOPPED)
        return;
    if ((uint32_t)(now - motor->last_command_ms) >= motor->config.command_timeout_ms)
        LatchFaultLocked(motor, DM_FAULT_COMMAND_TIMEOUT);
    else if ((motor->status.state == DM_MOTOR_STARTING &&
              (uint32_t)(now - motor->start_ms) >= motor->config.feedback_timeout_ms) ||
             (motor->status.state == DM_MOTOR_RUNNING && !FeedbackFresh(motor, now)))
        LatchFaultLocked(motor, DM_FAULT_FEEDBACK_TIMEOUT);
}

static void DecodeDMFeedback(CANInstance *can)
{
    DMMotorInstance *motor = can->id;
    DmFeedback sample;
    const DmFeedbackResult result = DmFeedbackDecode(
        &motor->decode_config, can->rx_id, can->rx_buff, can->rx_len, &sample);
    if (result == DM_FEEDBACK_REJECTED)
        return;

    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (result == DM_FEEDBACK_AMBIGUOUS)
    {
        ++motor->status.rx_ambiguous;
        __set_PRIMASK(mask);
        return;
    }

    const uint32_t now = HAL_GetTick();
    motor->status.feedback = sample;
    motor->status.timestamp_ms = now;
    ++motor->status.frames;
    memcpy(motor->status.raw, can->rx_buff, sizeof(motor->status.raw));

    if (sample.status > 1 || (sample.status == 0 && motor->status.state == DM_MOTOR_RUNNING))
        LatchFaultLocked(motor, DM_FAULT_DEVICE);
    if (sample.status == 0 && motor->stop_pending && motor->stop_queued)
    {
        motor->stop_pending = false;
        motor->stop_queued = false;
    }

    MotorFeedback feedback = {
        .timestamp_ms = now,
        .valid = MOTOR_VALID_POSITION | MOTOR_VALID_VELOCITY | MOTOR_VALID_TORQUE |
                 MOTOR_VALID_TEMPERATURE | MOTOR_VALID_FAULT,
        .position_rad = sample.position_rad,
        .velocity_rad_s = sample.velocity_rad_s,
        .torque_nm = sample.torque_nm,
        .temperature_c = sample.mos_temperature_c > sample.winding_temperature_c ?
                         sample.mos_temperature_c : sample.winding_temperature_c,
        .fault_code = sample.status > 1 ? sample.status : 0,
    };
    memcpy(feedback.raw, can->rx_buff, sizeof(feedback.raw));
    MotorManagerPublish(3, motor->config.master_id, &feedback);
    __set_PRIMASK(mask);
}

static bool PositiveFinite(float value) { return isfinite(value) && value > 0.0f; }

DMMotorInstance *DMMotorInit(const DMMotorConfig *config)
{
    if (!config || motor_count == DM_MOTOR_CNT || !config->protocol_confirmed ||
        config->can_handle != &hcan3 || config->device_id == 0 || config->device_id > 0x7FF ||
        config->master_id == 0 || config->master_id > 0x7FF ||
        !PositiveFinite(config->position_limit_rad) || !PositiveFinite(config->velocity_limit_rad_s) ||
        !PositiveFinite(config->torque_scale_nm) || !PositiveFinite(config->torque_limit_nm) ||
        config->torque_limit_nm > config->torque_scale_nm || config->feedback_timeout_ms == 0 ||
        config->command_timeout_ms == 0 || config->control_period_ms == 0)
        return NULL;
    for (unsigned i = 0; i < motor_count; ++i)
        // The manufacturer's control matching uses the low eight CAN-ID bits.
        if ((motors[i].config.device_id & 0xFFu) == (config->device_id & 0xFFu) ||
            motors[i].config.master_id == config->master_id)
            return NULL;

    DMMotorInstance *motor = &motors[motor_count];
    *motor = (DMMotorInstance){
        .config = *config,
        .decode_config = {
            .master_id = config->master_id,
            .device_can_id = config->device_id,
            .position_limit_rad = config->position_limit_rad,
            .velocity_limit_rad_s = config->velocity_limit_rad_s,
            .torque_limit_nm = config->torque_scale_nm,
        },
        .bus_off_epoch = mc02_can_diagnostics[2].bus_off_events,
    };
    CAN_Init_Config_s can_config = {
        .can_handle = config->can_handle,
        .tx_id = config->device_id,
        .rx_id = config->master_id,
        .can_module_callback = DecodeDMFeedback,
        .id = motor,
    };
    motor->can = CANRegister(&can_config);
    if (!motor->can)
        return NULL;
    ++motor_count;
    return motor;
}

bool DMMotorSetMITCommand(DMMotorInstance *motor, const DMMITCommand *command)
{
    const bool valid = isfinite(command->position_rad) && isfinite(command->velocity_rad_s) &&
                       isfinite(command->torque_nm) && isfinite(command->kp) && isfinite(command->kd) &&
                       command->kp >= 0.0f && command->kp <= 500.0f &&
                       command->kd >= 0.0f && command->kd <= 5.0f;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    ObserveSystemFaultsLocked(motor);
    ObserveTimeoutsLocked(motor, HAL_GetTick());
    if (!valid)
        LatchFaultLocked(motor, DM_FAULT_COMMAND);
    if (motor->status.faults || motor->stop_pending)
    {
        __set_PRIMASK(mask);
        return false;
    }

    const uint32_t now = HAL_GetTick();
    motor->command = *command;
    motor->last_command_ms = now;
    ++motor->command_generation;
    if (motor->status.state == DM_MOTOR_STOPPED)
    {
        motor->status.state = DM_MOTOR_STARTING;
        motor->start_ms = now;
        motor->enable_queued = false;
        motor->send_due = true;
    }
    __set_PRIMASK(mask);
    return true;
}

void DMMotorStop(DMMotorInstance *motor)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    StopLocked(motor);
    __set_PRIMASK(mask);
}

bool DMMotorClearFault(DMMotorInstance *motor)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    ObserveSystemFaultsLocked(motor);
    const bool allowed = motor->status.state == DM_MOTOR_STOPPED &&
                         SafetySystemReady() && !mc02_can_diagnostics[2].bus_off &&
                         (motor->status.frames == 0 || motor->status.feedback.status <= 1);
    if (allowed)
        motor->status.faults = 0;
    __set_PRIMASK(mask);
    return allowed;
}

DMMotorStatus DMMotorReadStatus(const DMMotorInstance *motor)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    DMMotorStatus status = motor->status;
    __set_PRIMASK(mask);
    status.online = status.frames != 0 &&
                    (uint32_t)(HAL_GetTick() - status.timestamp_ms) < motor->config.feedback_timeout_ms;
    return status;
}

static float Clamp(float value, float minimum, float maximum)
{
    return value < minimum ? minimum : value > maximum ? maximum : value;
}

static uint16_t EncodeSymmetric(float value, float limit, uint16_t full_scale)
{
    return (uint16_t)((Clamp(value, -limit, limit) / limit + 1.0f) * 0.5f * full_scale);
}

static void PackMIT(const DMMotorConfig *config, const DMMITCommand *command, uint8_t data[8])
{
    const uint16_t p = EncodeSymmetric(command->position_rad, config->position_limit_rad, 65535);
    const uint16_t v = EncodeSymmetric(command->velocity_rad_s, config->velocity_limit_rad_s, 4095);
    const uint16_t kp = (uint16_t)(command->kp / 500.0f * 4095.0f);
    const uint16_t kd = (uint16_t)(command->kd / 5.0f * 4095.0f);
    const uint16_t t = EncodeSymmetric(
        Clamp(command->torque_nm, -config->torque_limit_nm, config->torque_limit_nm),
        config->torque_scale_nm, 4095);
    data[0] = p >> 8;
    data[1] = p;
    data[2] = v >> 4;
    data[3] = (v << 4) | (kp >> 8);
    data[4] = kp;
    data[5] = kd >> 4;
    data[6] = (kd << 4) | (t >> 8);
    data[7] = t;
}

static bool IsReservedCommand(const uint8_t data[8])
{
    for (unsigned i = 0; i < 7; ++i)
        if (data[i] != 0xFF)
            return false;
    return data[7] >= 0xFB && data[7] <= 0xFE;
}

static void ControlMotor(DMMotorInstance *motor)
{
    enum { NO_FRAME, ENABLE_FRAME, MIT_FRAME, STOP_FRAME } action = NO_FRAME;
    DMMITCommand command;
    uint32_t generation;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = HAL_GetTick();
    ObserveSystemFaultsLocked(motor);
    ObserveTimeoutsLocked(motor, now);

    if (motor->send_due || (uint32_t)(now - motor->last_send_ms) >= motor->config.control_period_ms)
    {
        if (motor->stop_pending)
            action = STOP_FRAME;
        else if (motor->status.state != DM_MOTOR_STOPPED)
        {
            if (motor->enable_queued && FeedbackFresh(motor, now) &&
                motor->status.frames != motor->enable_feedback_frames && motor->status.feedback.status == 1)
                motor->status.state = DM_MOTOR_RUNNING;
            action = motor->status.state == DM_MOTOR_RUNNING ? MIT_FRAME : ENABLE_FRAME;
        }
    }
    command = motor->command;
    generation = motor->command_generation;
    __set_PRIMASK(mask);
    if (action == NO_FRAME)
        return;

    uint8_t data[8];
    if (action == MIT_FRAME)
        PackMIT(&motor->config, &command, data);

    mask = __get_PRIMASK();
    __disable_irq();
    ObserveSystemFaultsLocked(motor);
    ObserveTimeoutsLocked(motor, HAL_GetTick());
    if (motor->stop_pending)
        action = STOP_FRAME;
    else if (generation != motor->command_generation || motor->status.state == DM_MOTOR_STOPPED)
    {
        __set_PRIMASK(mask);
        return;
    }
    if (action == MIT_FRAME && IsReservedCommand(data))
    {
        LatchFaultLocked(motor, DM_FAULT_COMMAND);
        action = STOP_FRAME;
    }
    if (action != MIT_FRAME)
    {
        memset(data, 0xFF, sizeof(data));
        data[7] = action == STOP_FRAME ? DM_DISABLE : DM_ENABLE;
    }
    memcpy(motor->can->tx_buff, data, sizeof(data));
    motor->last_send_ms = HAL_GetTick();
    motor->send_due = false;
    // No waiting while interrupts are masked; prevents Stop racing the enqueue.
    if (!CANTransmit(motor->can, 0.0f))
    {
        ++motor->status.tx_failures;
        LatchFaultLocked(motor, DM_FAULT_CAN_TX);
    }
    else if (action == ENABLE_FRAME)
    {
        motor->enable_queued = true;
        motor->enable_feedback_frames = motor->status.frames;
    }
    else if (action == STOP_FRAME)
        motor->stop_queued = true;
    __set_PRIMASK(mask);
}

void DMMotorControl(void)
{
    for (unsigned i = 0; i < motor_count; ++i)
        ControlMotor(&motors[i]);
}

void DMMotorEmergencyStop(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    for (unsigned i = 0; i < motor_count; ++i)
    {
        LatchFaultLocked(&motors[i], DM_FAULT_SAFETY);
        // A fatal path may call Control in this same tick with scheduling stopped.
        if (motors[i].stop_pending)
            motors[i].send_due = true;
    }
    __set_PRIMASK(mask);
}
