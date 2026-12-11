/**
 * @file mg_motor.c
 * @brief 单个CAN2 MG的明确版本收发、输出轴目标与联锁。
 * @details
 * V236/V240显式选择，Init不发帧；Motor任务分频查询状态/角度，88后确认真实ON才A2/A4。
 * 正常每控制周期先发运动帧、再至多一条查询；81停止不清圈数，80仅显式Disable。
 * 官方字段/不同固件电流比例/双编码器缺口依据见.Doc/MG_PROTOCOL_RESEARCH.md，不猜独立两端映射。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include "mg_motor.h"

#include <limits.h>
#include <math.h>
#include <string.h>

#define RAD_TO_DEG 57.2957795131f
#define DEG_TO_RAD 0.01745329252f

static MGConfig cfg;
static MGStatus state;
static CANInstance *can;
static float target;
static uint32_t command_ms, start_ms, last_step_ms;
static uint32_t run_ms, run_status_frames, bus_off_events;
static uint32_t status_query_ms, angle_query_ms;
static uint8_t stop_code;
static bool step_started, start_pending, run_sent, ever_enabled;
static bool parameter_pending;
static uint16_t parameter_id;
static uint8_t parameter_type;
static bool parameter_sent;
static uint32_t parameter_ms;

static uint16_t Read16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t Read32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void Put16(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

static void Put32(uint8_t *p, uint32_t value)
{
    for (unsigned i = 0; i < 4u; ++i)
        p[i] = (uint8_t)(value >> (8u * i));
}

static bool Fresh(uint32_t frames, uint32_t timestamp, uint32_t now)
{
    return frames != 0u && (uint32_t)(now - timestamp) < cfg.feedback_timeout_ms;
}

static bool MotorOn(const LKMGFeedback *raw)
{
    return raw->status1.motor_state == (cfg.protocol_version == 240u ? 3u : 0u);
}

/**
 * @brief 按每类字段各自时效合成MG通用反馈。
 * @note 9C速度为电机侧deg/s，换算方向/R后输出rad/s；92 S56电机角0.01deg换算输出rad并扣零点。
 * 位置确认前不置有效位，90模组值不转换为未经证实的独立双编码器角。
 */
static MotorFeedback Feedback(const LKMGFeedback *raw, uint32_t now)
{
    MotorFeedback result = {.timestamp_ms = state.feedback.timestamp_ms};
    memcpy(result.raw, state.feedback.raw, sizeof(result.raw));
    if (Fresh(raw->status1.frames, raw->status1.timestamp_ms, now))
    {
        result.valid = MOTOR_VALID_TEMPERATURE | MOTOR_VALID_CURRENT | MOTOR_VALID_FAULT;
        result.temperature_c = raw->status1.temperature_c;
        result.current_a = raw->status1.bus_current_ca * 0.01f;
        result.current_kind = MOTOR_CURRENT_BUS;
        result.fault_code = raw->status1.fault_flags;
    }
    if (Fresh(raw->status2.frames, raw->status2.timestamp_ms, now))
    {
        result.valid |= MOTOR_VALID_TEMPERATURE;
        result.temperature_c = raw->status2.temperature_c;
        if (cfg.current_a_per_lsb > 0.0f)
        {
            result.valid |= MOTOR_VALID_CURRENT;
            result.current_a = raw->status2.torque_current_raw * cfg.current_a_per_lsb;
            result.current_kind = MOTOR_CURRENT_TORQUE;
        }
        if (cfg.reduction_ratio > 0.0f && (cfg.direction == 1 || cfg.direction == -1))
        {
            result.valid |= MOTOR_VALID_VELOCITY;
            result.velocity_rad_s = raw->status2.speed_deg_s * DEG_TO_RAD *
                                    cfg.direction / cfg.reduction_ratio;
        }
    }
    // 0x92 is the documented internal motor-side angle. Dividing it by R gives
    // the output-shaft coordinate; this is not an independent second encoder read.
    if (cfg.position_limits_confirmed && cfg.reduction_ratio > 0.0f &&
        (cfg.direction == 1 || cfg.direction == -1) &&
        Fresh(raw->multi_angle.frames, raw->multi_angle.timestamp_ms, now))
    {
        result.valid |= MOTOR_VALID_POSITION;
        result.position_rad = (float)raw->multi_angle.angle_centideg * (DEG_TO_RAD / 100.0f) *
                              cfg.direction / cfg.reduction_ratio - cfg.output_zero_rad;
    }
    return result;
}

MGStatus MGReadStatus(uint32_t now_ms)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t clock_ms = HAL_GetTick();
    if ((int32_t)(clock_ms - now_ms) > 0)
        now_ms = clock_ms;
    MGStatus result = state;
    result.online = Fresh(result.raw.status1.frames, result.raw.status1.timestamp_ms, now_ms) &&
                    Fresh(result.raw.status2.frames, result.raw.status2.timestamp_ms, now_ms);
    result.enabled = Fresh(result.raw.status1.frames, result.raw.status1.timestamp_ms, now_ms) &&
                     MotorOn(&result.raw);
    result.stop_pending = stop_code != 0u;
    result.feedback = Feedback(&result.raw, now_ms);
    __set_PRIMASK(mask);
    return result;
}

/**
 * @brief 接收MG状态、控制回包、启停确认与白名单参数回复。
 * @note CAN2 ISR；实际RX ID由配置明确选择，版本解析不自动猜测，发布到MotorManager。
 */
static void Receive(CANInstance *instance)
{
    if (instance->rx_len != 8u)
        return;
    const uint8_t *data = instance->rx_buff;
    const uint32_t now = HAL_GetTick();
    if (data[0] == 0x40u && cfg.protocol_version == 240u)
    {
        if (!parameter_pending || Read16(data + 2) != parameter_id)
            return;
        const uint8_t status = data[1] >> 4;
        const uint8_t type = data[1] & 0x0fu;
        if (status == 0u && type != parameter_type)
            return;
        state.parameter = (MGParameterReply){
            .frames = state.parameter.frames + 1u, .timestamp_ms = now,
            .id = parameter_id, .type = type, .status = status,
            .raw_value = Read32(data + 4),
        };
        parameter_pending = false;
        return;
    }
    if (data[0] == 0x81u || data[0] == 0x80u || data[0] == 0x88u)
    {
        uint8_t payload = 0u;
        for (unsigned i = 1; i < 8u; ++i)
            payload |= data[i];
        if (payload == 0u && data[0] == stop_code)
            stop_code = 0u;
        return;
    }
    const LKMGFeedbackResult decoded = LKMGFeedbackDecodeVersion(
        &state.raw, data, instance->rx_len, now, cfg.protocol_version);
    if (decoded == LK_MG_FEEDBACK_IGNORED || decoded == LK_MG_FEEDBACK_AMBIGUOUS)
        return;
    state.feedback.timestamp_ms = now;
    memcpy(state.feedback.raw, data, sizeof(state.feedback.raw));
    state.feedback = Feedback(&state.raw, now);
    MotorManagerPublish(2u, (uint16_t)instance->rx_id, &state.feedback);
}

static bool Configured(void)
{
    const float raw_current = cfg.current_limit_a / cfg.current_a_per_lsb;
    const float max_speed = cfg.max_output_speed_rad_s * cfg.reduction_ratio * RAD_TO_DEG * 100.0f;
    return cfg.output_enabled && (cfg.direction == 1 || cfg.direction == -1) &&
           isfinite(cfg.reduction_ratio) && cfg.reduction_ratio > 0.0f &&
           isfinite(cfg.current_a_per_lsb) && cfg.current_a_per_lsb > 0.0f &&
           isfinite(cfg.current_limit_a) && cfg.current_limit_a > 0.0f &&
           raw_current >= 1.0f && raw_current <= (cfg.protocol_version == 240u ? 2000.0f : 2048.0f) &&
           isfinite(cfg.max_output_speed_rad_s) && cfg.max_output_speed_rad_s > 0.0f &&
           isfinite(max_speed) && max_speed < (float)INT32_MAX &&
           cfg.control_period_ms > 0u &&
           cfg.feedback_timeout_ms / 4u >= cfg.control_period_ms &&
           cfg.command_timeout_ms >= cfg.control_period_ms;
}

/**
 * @brief 建立单MG静态实例，按显式版本登记接收，初态停止。
 * @note ShootInit或只收注册调用；返回登记成功，完整输出许可另看MGStatus.configured；无TX。
 */
bool MGInit(const MGConfig *config)
{
    cfg = *config;
    state = (MGStatus){.mode = MG_STOPPED};
    can = NULL;
    target = 0.0f;
    command_ms = start_ms = last_step_ms = run_ms = run_status_frames = 0u;
    status_query_ms = angle_query_ms = 0u;
    stop_code = 0u;
    step_started = start_pending = run_sent = ever_enabled = parameter_pending = parameter_sent = false;
    if (cfg.can_handle != &hfdcan2 ||
        (cfg.protocol_version != 236u && cfg.protocol_version != 240u) ||
        cfg.device_id == 0u || cfg.device_id > (cfg.protocol_version == 240u ? 63u : 32u) ||
        (cfg.feedback_id != 0x140u + cfg.device_id &&
         !(cfg.protocol_version == 240u && cfg.feedback_id == 0x180u + cfg.device_id)))
        return false;
    CAN_Init_Config_s init = {
        .can_handle = cfg.can_handle, .tx_id = 0x140u + cfg.device_id,
        .rx_id = cfg.feedback_id, .can_module_callback = Receive, .id = &state,
    };
    can = CANRegister(&init);
    state.configured = can != NULL && Configured();
    bus_off_events = mc02_can_diagnostics[1].bus_off_events;
    return can != NULL;
}

static bool SetTarget(MGControlMode mode, float value, uint32_t now)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (!state.configured || state.faults != 0u || stop_code != 0u || parameter_pending || !isfinite(value))
    {
        __set_PRIMASK(mask);
        return false;
    }
    if (state.mode != MG_SPEED && state.mode != MG_POSITION)
    {
        start_pending = true;
        run_sent = false;
        start_ms = now;
    }
    target = value;
    command_ms = now;
    state.mode = mode;
    __set_PRIMASK(mask);
    return true;
}

/**
 * @brief 设置应用方向的输出轴速度rad/s并请求显式启动。
 * @note ShootTask周期调用，实际A2由MGTask生成；超配置速度或联锁不满足时拒绝。
 */
bool MGSetSpeed(float output_rad_s, uint32_t now_ms)
{
    if (fabsf(output_rad_s) > cfg.max_output_speed_rad_s)
        return false;
    return SetTarget(MG_SPEED, output_rad_s, now_ms);
}

/**
 * @brief 设置相对机械零点的输出轴位置rad。
 * @note 只有位置/内部限流确认后允许A4；换算到电机侧S32与U16速度字段，检查机械行程。
 */
bool MGSetPosition(float output_rad, uint32_t now_ms)
{
    const float motor_centideg = (output_rad + cfg.output_zero_rad) *
                                cfg.direction * cfg.reduction_ratio * RAD_TO_DEG * 100.0f;
    if (!cfg.position_control_confirmed || !cfg.position_limits_confirmed || !isfinite(cfg.output_zero_rad) ||
        !isfinite(cfg.min_output_position_rad) || !isfinite(cfg.max_output_position_rad) ||
        cfg.min_output_position_rad >= cfg.max_output_position_rad ||
        output_rad < cfg.min_output_position_rad || output_rad > cfg.max_output_position_rad ||
        !isfinite(motor_centideg) || fabsf(motor_centideg) >= (float)INT32_MAX ||
        cfg.max_output_speed_rad_s * cfg.reduction_ratio * RAD_TO_DEG > UINT16_MAX ||
        cfg.max_output_speed_rad_s * cfg.reduction_ratio * RAD_TO_DEG < 1.0f)
        return false;
    return SetTarget(MG_POSITION, output_rad, now_ms);
}

/**
 * @brief 请求81零扭矩停止，保留角度参考。
 * @note 已进入开启/运行后保留待确认停止，Motor周期重试；不调用80清圈数。
 */
void MGStop(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (state.mode == MG_SPEED || state.mode == MG_POSITION)
    {
        if (ever_enabled || run_sent)
            stop_code = 0x81u;
        state.mode = MG_STOPPED;
        start_pending = false;
    }
    __set_PRIMASK(mask);
}

/**
 * @brief 显式请求80关闭。
 * @note 旧固件可能清圈数，只在调用者明确要求时使用，不作为普通Stop。
 */
void MGDisable(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (state.configured && state.mode != MG_DISABLED)
    {
        stop_code = 0x80u;
        state.mode = MG_DISABLED;
        start_pending = false;
    }
    __set_PRIMASK(mask);
}

/**
 * @brief 停止、已确认回包在线且设备无故障时清本地锁存。
 * @note 不会发送9B清设备错误或修改电机参数；仍需新的运动目标。
 */
bool MGClearFault(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const MGStatus current = MGReadStatus(HAL_GetTick());
    if (current.mode != MG_STOPPED || current.stop_pending || !current.online ||
        current.raw.status1.fault_flags != 0u || mc02_can_diagnostics[1].bus_off)
    {
        __set_PRIMASK(mask);
        return false;
    }
    state.faults = 0u;
    __set_PRIMASK(mask);
    return true;
}

static void Fault(uint32_t faults)
{
    state.faults |= faults;
    MGStop();
}

/**
 * @brief 复制固定8字节帧并用timeout0向CAN2提交。
 * @note TX=0x140+节点ID；RX默认相同，V240可配置0x180+ID，按实机AckID确认。
 */
static bool Send(const uint8_t data[8])
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    memcpy(can->tx_buff, data, 8u);
    if (!CANTransmit(can, 0.0f))
    {
        ++state.tx_errors;
        __set_PRIMASK(mask);
        return false;
    }
    ++state.tx_frames;
    __set_PRIMASK(mask);
    return true;
}

static bool Command(uint8_t code)
{
    const uint8_t data[8] = {code};
    return Send(data);
}

static uint8_t ParameterType(uint16_t id)
{
    if (id == 0xA0u || id == 0xA2u || id == 0xA4u)
        return 7u; // F32 sampling scales.
    if (id == 0xBEu || id == 0xBFu || id == 0xC6u || id == 0xD9u ||
        id == 0xE000u || (id >= 0xE040u && id <= 0xE042u))
        return 3u; // U16.
    if (id == 0x8Cu || id == 0xC7u || id == 0xC9u)
        return 4u; // S16.
    if (id == 0xC0u || id == 0xC4u || id == 0xC5u || id == 0xC8u ||
        id == 0xCAu || id == 0xDAu)
        return 1u; // U8; moduleEncoderNum is deliberately kept as an opaque enum.
    if (id == 0xCCu || id == 0xDBu || (id >= 0xE010u && id <= 0xE019u) ||
        (id >= 0xE020u && id <= 0xE029u) || (id >= 0xE030u && id <= 0xE034u))
        return 5u; // U32 including text blocks.
    return 0u;
}

/**
 * @brief 排队V240白名单只读参数查询。
 * @note 停止时调用；40回包D1低4位类型/高4位状态，D2..3参数ID小端，D4..7值，F32保留IEEE位型。
 */
bool MGReadParameter(uint16_t id)
{
    const uint8_t type = ParameterType(id);
    if (can == NULL || cfg.protocol_version != 240u || parameter_pending || type == 0u ||
        state.mode == MG_SPEED || state.mode == MG_POSITION || stop_code != 0u)
        return false;
    parameter_id = id;
    parameter_type = type;
    parameter_pending = true;
    parameter_sent = false;
    return true;
}

/**
 * @brief 按配置周期同步开启状态、发送A2/A4并轮询状态/角度。
 * @note Motor 1 ms调用、默认5 ms分频；实际tick和共享状态在短锁内读取，待停止不受普通周期或输出许可阻挡。
 * A2：D2..3=S16电流限幅原始计数，D4..7=S32电机速度0.01deg/s；
 * A4：D2..3=U16电机最大速度deg/s，D4..7=S32电机角0.01deg，均小端；0x88后需真实9A ON确认。
 */
void MGTask(uint32_t now_ms, bool output_allowed)
{
    if (can == NULL)
        return;
    // CAN reception and another task's command refresh can cross the caller's
    // tick. Sample time, feedback and command deadlines in the same short lock.
    const uint32_t check_mask = __get_PRIMASK();
    __disable_irq();
    now_ms = HAL_GetTick();
    MGStatus current = MGReadStatus(now_ms);
    const bool active = current.mode == MG_SPEED || current.mode == MG_POSITION;
    if (active)
    {
        uint32_t faults = 0u;
        if (!output_allowed)
            faults |= MG_FAULT_SAFETY;
        if (mc02_can_diagnostics[1].bus_off ||
            mc02_can_diagnostics[1].bus_off_events != bus_off_events)
            faults |= MG_FAULT_BUS;
        if ((uint32_t)(now_ms - command_ms) >= cfg.command_timeout_ms)
            faults |= MG_FAULT_COMMAND;
        if (current.raw.status1.frames != 0u && current.raw.status1.fault_flags != 0u)
            faults |= MG_FAULT_MOTOR;
        if ((!current.online || (current.mode == MG_POSITION &&
             !(current.feedback.valid & MOTOR_VALID_POSITION))) &&
            (!start_pending || (uint32_t)(now_ms - start_ms) >= cfg.feedback_timeout_ms))
            faults |= MG_FAULT_FEEDBACK;
        if (!start_pending && !current.enabled)
            faults |= MG_FAULT_MOTOR;
        if (faults != 0u)
            Fault(faults);
    }
    bus_off_events = mc02_can_diagnostics[1].bus_off_events;
    const uint8_t pending_stop = stop_code;
    __set_PRIMASK(check_mask);
    if (pending_stop != 0u)
    {
        // A fatal/watchdog path may call this only once: bypass normal rate and
        // output permission for a pending stop, using a single nonblocking enqueue.
        Command(pending_stop);
        return;
    }
    if (step_started && (uint32_t)(now_ms - last_step_ms) < cfg.control_period_ms)
        return;
    step_started = true;
    last_step_ms = now_ms;
    if (parameter_pending)
    {
        if (parameter_sent && (uint32_t)(now_ms - parameter_ms) >= 100u)
        {
            parameter_pending = false;
            ++state.parameter_timeouts;
            return;
        }
        uint8_t data[8] = {0x40u, parameter_type};
        Put16(data + 2, parameter_id);
        if (Send(data) && !parameter_sent)
        {
            parameter_sent = true;
            parameter_ms = now_ms;
        }
        return;
    }
    if (!state.configured)
        return;
    const uint32_t sample_mask = __get_PRIMASK();
    __disable_irq();
    now_ms = HAL_GetTick();
    current = MGReadStatus(now_ms);
    __set_PRIMASK(sample_mask);
    if (start_pending)
    {
        if (!current.online)
        {
            Command(!Fresh(current.raw.status1.frames, current.raw.status1.timestamp_ms, now_ms) ?
                        0x9Au : 0x9Cu);
            return;
        }
        if (state.mode == MG_POSITION && !(current.feedback.valid & MOTOR_VALID_POSITION))
        {
            Command(0x92u);
            return;
        }
        if (!run_sent)
        {
            const uint32_t mask = __get_PRIMASK();
            __disable_irq();
            if ((state.mode == MG_SPEED || state.mode == MG_POSITION) && start_pending &&
                stop_code == 0u && state.faults == 0u && Command(0x88u))
            {
                run_sent = ever_enabled = true;
                run_ms = now_ms;
                run_status_frames = state.raw.status1.frames;
                if (Command(0x9Au))
                    status_query_ms = now_ms;
            }
            __set_PRIMASK(mask);
            return;
        }
        if (current.raw.status1.frames <= run_status_frames || !current.enabled)
        {
            if ((uint32_t)(now_ms - run_ms) >= cfg.feedback_timeout_ms)
                Fault(MG_FAULT_MOTOR);
            else
                Command(0x9Au);
            return;
        }
        start_pending = false;
    }
    const bool control = state.mode == MG_SPEED || state.mode == MG_POSITION;
    if (control)
    {
        const uint32_t command_mask = __get_PRIMASK();
        __disable_irq();
        const MGControlMode mode = state.mode;
        const float reference = target;
        __set_PRIMASK(command_mask);
        uint8_t data[8] = {mode == MG_SPEED ? 0xA2u : 0xA4u};
        if (mode == MG_SPEED)
        {
            Put16(data + 2, (uint16_t)(cfg.current_limit_a / cfg.current_a_per_lsb));
            Put32(data + 4, (uint32_t)(int32_t)lroundf(reference * cfg.direction *
                                      cfg.reduction_ratio * RAD_TO_DEG * 100.0f));
        }
        else
        {
            Put16(data + 2, (uint16_t)(cfg.max_output_speed_rad_s * cfg.reduction_ratio * RAD_TO_DEG));
            Put32(data + 4, (uint32_t)(int32_t)lroundf((reference + cfg.output_zero_rad) *
                                      cfg.direction * cfg.reduction_ratio * RAD_TO_DEG * 100.0f));
        }
        const uint32_t send_mask = __get_PRIMASK();
        __disable_irq();
        if ((mode == MG_SPEED || mode == MG_POSITION) && state.mode == mode &&
            stop_code == 0u && state.faults == 0u)
            Send(data);
        __set_PRIMASK(send_mask);
    }
    // Reserve every control period for motion first. At most one extra query
    // follows, so short feedback timeouts cannot starve A2/A4 with 9A/92 polls.
    const uint32_t poll_ms = cfg.feedback_timeout_ms / 3u;
    if (!Fresh(current.raw.status1.frames, current.raw.status1.timestamp_ms, now_ms) ||
        (uint32_t)(now_ms - status_query_ms) >= poll_ms)
    {
        if (Command(0x9Au))
            status_query_ms = now_ms;
    }
    else if (cfg.position_limits_confirmed &&
        (!Fresh(current.raw.multi_angle.frames, current.raw.multi_angle.timestamp_ms, now_ms) ||
         (uint32_t)(now_ms - angle_query_ms) >= poll_ms))
    {
        if (Command(0x92u))
            angle_query_ms = now_ms;
    }
    else if (!control)
        Command(0x9Cu);
}
