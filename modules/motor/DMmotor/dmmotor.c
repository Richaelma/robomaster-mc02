/**
 * @file dmmotor.c
 * @brief 两台J4310的显式启动、MIT发送与故障停止。
 * @details
 * 固定两实例，各实例按配置句柄使用CAN2/CAN3，TX=ESC_ID、RX=MST_ID；Init仅注册，显式目标才FC，确认新status=1后MIT。
 * 1 ms Motor任务更新；FD失败/未确认保持停止请求，不自动发送FB清错、FE校零或写寄存器。
 * MIT及反馈依据J4310-2EC V1.1/V1.2手册，版本/页码和量程来源见.Doc/MOTOR_CONTROL_CHAIN.md。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-15
 */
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
    uint8_t bus; // 物理CAN总线1..3，由配置句柄确定；诊断索引为bus-1。
    bool enable_queued;
    bool stop_pending;
    bool stop_queued;
    bool send_due;
};

static DMMotorInstance motors[DM_MOTOR_CNT];
static unsigned motor_count;

static int BusNumber(const FDCAN_HandleTypeDef *handle)
{
    if (handle == &hcan1)
        return 1;
    if (handle == &hcan2)
        return 2;
    if (handle == &hcan3)
        return 3;
    return 0;
}

static volatile CANBusDiagnostics *DeviceDiagnostics(const DMMotorInstance *motor)
{
    return &mc02_can_diagnostics[motor->bus - 1u];
}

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
    volatile CANBusDiagnostics *diagnostics = DeviceDiagnostics(motor);
    const uint32_t epoch = diagnostics->bus_off_events;
    if (epoch != motor->bus_off_epoch || diagnostics->bus_off)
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

/**
 * @brief 解析本轴CAN反馈、维护启停确认和故障，并发布SI值。
 * @note 所属总线CAN ISR；运动字段位置见dm_feedback.c，同总线MST_ID必须唯一。
 */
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
    MotorManagerPublish(motor->bus, motor->config.master_id, &feedback);
    __set_PRIMASK(mask);
}

static bool PositiveFinite(float value) { return isfinite(value) && value > 0.0f; }

/**
 * @brief 校验实机协议配置并登记一个固定J4310实例，零发送。
 * @note GimbalInit调用一次；句柄决定CAN2/CAN3，TX=ESC_ID、RX=MST_ID，PMAX/VMAX/TMAX来自本机读回。
 */
DMMotorInstance *DMMotorInit(const DMMotorConfig *config)
{
    if (!config || motor_count == DM_MOTOR_CNT)
        return NULL;
    const int bus = BusNumber(config->can_handle);
    if (bus < 2 || !config->protocol_confirmed ||
        config->device_id == 0 || config->device_id > 0x7FF ||
        config->master_id == 0 || config->master_id > 0x7FF ||
        !PositiveFinite(config->position_limit_rad) || !PositiveFinite(config->velocity_limit_rad_s) ||
        !PositiveFinite(config->torque_scale_nm) || !PositiveFinite(config->torque_limit_nm) ||
        config->torque_limit_nm > config->torque_scale_nm || config->feedback_timeout_ms == 0 ||
        config->command_timeout_ms == 0 || config->control_period_ms == 0)
        return NULL;
    for (unsigned i = 0; i < motor_count; ++i)
        if (motors[i].bus == (uint8_t)bus &&
            // The manufacturer's control matching uses the low eight CAN-ID bits.
            ((motors[i].config.device_id & 0xFFu) == (config->device_id & 0xFFu) ||
             motors[i].config.master_id == config->master_id))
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
        .bus = (uint8_t)bus,
        .bus_off_epoch = mc02_can_diagnostics[bus - 1].bus_off_events,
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

/**
 * @brief 提交显式MIT目标；首次请求进入等待使能反馈阶段。
 * @note Gimbal 5 ms调用，记录命令期限；停止后未确认/故障未清时拒绝，不能借此自动清设备故障。
 */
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

/**
 * @brief 设置本轴停止状态与待FD请求。
 * @note 应用可调用；实际提交由Motor周期完成，不修改零位/寄存器。
 */
void DMMotorStop(DMMotorInstance *motor)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    StopLocked(motor);
    __set_PRIMASK(mask);
}

/**
 * @brief 在停止及系统/设备条件满足时清本地故障。
 * @note 不会发送FB；清除不重放目标，调用者须等停止确认后重新给命令。
 */
bool DMMotorClearFault(DMMotorInstance *motor)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    ObserveSystemFaultsLocked(motor);
    const bool allowed = motor->status.state == DM_MOTOR_STOPPED &&
                         SafetySystemReady() && !DeviceDiagnostics(motor)->bus_off &&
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

/**
 * @brief 将物理目标量化为P16/V12/Kp12/Kd12/T12。
 * @note J4310手册MIT：D0..1=P；D2及D3高半字节=V；D3低半字节及D4=Kp；
 * D5及D6高半字节=Kd；D6低半字节及D7=T，位段高位在前。P/V/T按实机对称范围，Kp0..500、Kd0..5。
 */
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

/**
 * @brief 决定FC/MIT/FD，并在入队前复核最新状态与目标代次。
 * @note Motor任务调用；FF×7+FC使能、FD失能，FB清错/FE校零均不自动发送。
 * 普通MIT若量化后碰撞管理帧形状则拒绝，避免意外校零；停止帧失败保持待重试。
 */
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

/**
 * @brief 依次更新两轴，按各自控制周期非阻塞发送。
 * @note 现有1 ms Motor任务调用；时间与反馈在锁内取样，避免ISR跨tick引发假超时。
 */
void DMMotorControl(void)
{
    for (unsigned i = 0; i < motor_count; ++i)
        ControlMotor(&motors[i]);
}

/**
 * @brief 锁存两轴Safety故障并强制待FD立即到期。
 * @note 统一急停随后调用DMMotorControl尽力入队；内核停止后不能保证失败帧继续重试。
 */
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
