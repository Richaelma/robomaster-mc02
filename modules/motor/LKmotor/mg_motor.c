/**
 * @file mg_motor.c
 * @brief MG4005E-i10 单实例 CAN 驱动：反馈解析、启停、速度/位置目标与联锁。
 * @details
 * 协议依据：LK CAN 协议 V2.36（本地 20260326142653f.pdf）与 V2.40（20261207174955f.pdf）。
 * 职责划分：MG 内部完成电流/速度/位置闭环；MCU 只下发输出轴目标、轮询反馈并执行保护。
 * 控制帧：0x88 开启后必须以新鲜 0x9A 确认 ON；0xA2 速度（0.01°/s 电机侧 + S16 限流）；
 * 0xA4 多圈位置（0.01° 电机侧 + U16 最大速度 1°/s）；普通停止 0x81，仅显式 Disable 用 0x80。
 * 只读诊断：未允许输出或运动参数不完整时只轮询 0x9A/0x9C/0x92/0x94/0x90，不发送运动
 * 或启停管理帧，因此填好 ID/协议版本即可先核对通信与反馈。
 * 坐标：应用使用输出轴 rad/rad/s；角度和速度按 direction/R 换算，位置再扣机械零点。
 * 双编码器：0x92/R 是电机侧角推导的输出轴坐标，不冒充独立辅助编码器读数。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-15
 */
#include "mg_motor.h"
#include "bsp_can.h"

#include <limits.h>
#include <math.h>
#include <string.h>

#define RAD_TO_DEG 57.2957795131f
#define DEG_TO_RAD 0.01745329252f
#define MG_PARAMETER_TIMEOUT_MS 100u

static MGConfig cfg;
static MGStatus state;
static CANInstance *can;
static uint8_t bus_number; // 物理CAN总线1..3，由配置句柄确定；诊断索引为bus_number-1。
static float target;
static uint32_t command_ms, mode_since_ms, start_ms, last_step_ms;
static uint32_t run_ms, run_status_frames, bus_off_events;
static uint32_t status_query_ms, status2_query_ms, angle_query_ms, diag_query_ms;
static uint8_t diag_index;
static uint8_t stop_code;
static bool step_started, start_pending, run_sent, ever_enabled;
static bool parameter_pending, parameter_sent;
static uint16_t parameter_id;
static uint8_t parameter_type;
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

static volatile CANBusDiagnostics *DeviceDiagnostics(void)
{
    return &mc02_can_diagnostics[bus_number - 1u];
}

/**
 * @brief 按各反馈类别的独立时间戳合成通用反馈。
 * @note 9C/控制回复速度为电机侧°/s；0x92 为电机侧 S56 角，除以 R/乘方向后得到输出轴角。
 * 0x90/0x94 原始值仅保存在 MGStatus.raw 中供只读诊断，不解释为独立双编码器角。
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
        if (isfinite(cfg.current_a_per_lsb) && cfg.current_a_per_lsb > 0.0f)
        {
            result.valid |= MOTOR_VALID_CURRENT;
            result.current_a = raw->status2.torque_current_raw * cfg.current_a_per_lsb;
            result.current_kind = MOTOR_CURRENT_TORQUE;
        }
        if (isfinite(cfg.reduction_ratio) && cfg.reduction_ratio > 0.0f &&
            (cfg.direction == 1 || cfg.direction == -1))
        {
            result.valid |= MOTOR_VALID_VELOCITY;
            result.velocity_rad_s = raw->status2.speed_deg_s * DEG_TO_RAD *
                                    cfg.direction / cfg.reduction_ratio;
        }
    }
    if (isfinite(cfg.output_zero_rad) &&
        isfinite(cfg.reduction_ratio) && cfg.reduction_ratio > 0.0f &&
        (cfg.direction == 1 || cfg.direction == -1) &&
        Fresh(raw->multi_angle.frames, raw->multi_angle.timestamp_ms, now))
    {
        result.valid |= MOTOR_VALID_POSITION;
        result.position_rad = (float)raw->multi_angle.angle_centideg * (DEG_TO_RAD / 100.0f) *
                              cfg.direction / cfg.reduction_ratio - cfg.output_zero_rad;
    }
    return result;
}

/* 调用方已屏蔽中断或不需要并发保护时使用。 */
static MGStatus Snapshot(uint32_t now_ms)
{
    const uint32_t clock_ms = HAL_GetTick();
    if ((int32_t)(clock_ms - now_ms) > 0)
        now_ms = clock_ms;
    MGStatus result = state;
    result.online = Fresh(result.raw.status1.frames, result.raw.status1.timestamp_ms, now_ms) &&
                    Fresh(result.raw.status2.frames, result.raw.status2.timestamp_ms, now_ms);
    result.enabled = Fresh(result.raw.status1.frames, result.raw.status1.timestamp_ms, now_ms) &&
                     MotorOn(&result.raw);
    result.stop_pending = stop_code != 0u;
    result.target_speed_rad_s = state.mode == MG_SPEED ? target : 0.0f;
    result.target_position_rad = state.mode == MG_POSITION ? target : 0.0f;
    result.feedback = Feedback(&result.raw, now_ms);
    return result;
}

MGStatus MGReadStatus(uint32_t now_ms)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const MGStatus result = Snapshot(now_ms);
    __set_PRIMASK(mask);
    return result;
}

/**
 * @brief 所属总线接收回调：解析状态、控制回复、启停确认与 V2.40 只读参数回复。
 * @note ISR 上下文；不阻塞，不执行协议猜测；接受反馈后按实际总线发布到 MotorManager。
 */
static void Receive(CANInstance *instance)
{
    if (instance == NULL || can == NULL || instance != can || instance->rx_len != 8u)
        return;
    const uint8_t *data = instance->rx_buff;
    const uint32_t now = HAL_GetTick();
    ++state.rx_frames;
    memcpy(state.last_rx, data, sizeof(state.last_rx));
    state.last_rx_ms = now;

    if (data[0] == 0x40u && cfg.protocol_version == 240u)
    {
        if (!parameter_pending || Read16(data + 2) != parameter_id)
            return;
        const uint8_t status = data[1] >> 4;
        const uint8_t type = data[1] & 0x0fu;
        if (status == 0u && type != parameter_type)
            return;
        state.parameter = (MGParameterReply){
            .frames = state.parameter.frames + 1u,
            .timestamp_ms = now,
            .id = parameter_id,
            .type = type,
            .status = status,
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
        {
            stop_code = 0u;
            run_sent = false;
            ever_enabled = false;
        }
        return;
    }
    const LKMGFeedbackResult decoded = LKMGFeedbackDecodeVersion(
        &state.raw, data, instance->rx_len, now, cfg.protocol_version);
    if (decoded == LK_MG_FEEDBACK_IGNORED)
        return;
    memcpy(state.feedback.raw, data, sizeof(state.feedback.raw));
    state.feedback.timestamp_ms = now;
    state.feedback = Feedback(&state.raw, now);
    MotorManagerPublish(bus_number, (uint16_t)instance->rx_id, &state.feedback);
}

static bool Configured(void)
{
    if (!cfg.output_enabled ||
        !isfinite(cfg.current_a_per_lsb) || cfg.current_a_per_lsb <= 0.0f ||
        !isfinite(cfg.current_limit_a) || cfg.current_limit_a <= 0.0f ||
        !isfinite(cfg.reduction_ratio) || cfg.reduction_ratio <= 0.0f ||
        (cfg.direction != 1 && cfg.direction != -1) ||
        !isfinite(cfg.output_zero_rad) ||
        !isfinite(cfg.max_output_speed_rad_s) || cfg.max_output_speed_rad_s <= 0.0f ||
        cfg.control_period_ms == 0u ||
        cfg.feedback_timeout_ms / 4u < cfg.control_period_ms ||
        cfg.command_timeout_ms < cfg.control_period_ms)
        return false;
    const float raw_current = cfg.current_limit_a / cfg.current_a_per_lsb;
    const float raw_speed = cfg.max_output_speed_rad_s * cfg.reduction_ratio * RAD_TO_DEG * 100.0f;
    const long raw_current_i = lroundf(raw_current);
    const float max_raw_current = cfg.protocol_version == 240u ? 2000.0f : 2048.0f;
    return isfinite(raw_current) && raw_current_i >= 1 && (float)raw_current_i <= max_raw_current &&
           isfinite(raw_speed) && fabsf(raw_speed) < (float)INT32_MAX;
}

static bool TimingValid(void)
{
    return cfg.control_period_ms > 0u &&
           cfg.feedback_timeout_ms / 4u >= cfg.control_period_ms &&
           cfg.command_timeout_ms >= cfg.control_period_ms;
}

/**
 * @brief 初始化单实例 CAN 收发，不发送任何帧。
 * @note 只校验已配置句柄映射的CAN2/CAN3、显式协议版本、节点/回复 ID 与时序；物理运动参数不完整时进入只读轮询。
 */
bool MGInit(const MGConfig *config)
{
    cfg = *config;
    state = (MGStatus){.mode = MG_STOPPED};
    can = NULL;
    bus_number = 0u;
    target = 0.0f;
    command_ms = mode_since_ms = start_ms = last_step_ms = 0u;
    run_ms = run_status_frames = 0u;
    status_query_ms = status2_query_ms = angle_query_ms = diag_query_ms = 0u;
    diag_index = 0u;
    stop_code = 0u;
    step_started = start_pending = run_sent = ever_enabled = false;
    parameter_pending = parameter_sent = false;
    parameter_id = 0u;
    parameter_type = 0u;
    parameter_ms = 0u;

    const int bus = BusNumber(cfg.can_handle);
    if ((bus != 2 && bus != 3) ||
        (cfg.protocol_version != 236u && cfg.protocol_version != 240u) ||
        cfg.device_id == 0u || cfg.device_id > (cfg.protocol_version == 240u ? 63u : 32u) ||
        !TimingValid())
        return false;
    if (cfg.feedback_id == 0u)
        cfg.feedback_id = (uint16_t)(0x140u + cfg.device_id);
    if (cfg.feedback_id != 0x140u + cfg.device_id &&
        !(cfg.protocol_version == 240u && cfg.feedback_id == 0x180u + cfg.device_id))
        return false;

    CAN_Init_Config_s init = {
        .can_handle = cfg.can_handle,
        .tx_id = (uint32_t)(0x140u + cfg.device_id),
        .rx_id = cfg.feedback_id,
        .can_module_callback = Receive,
        .id = &state,
    };
    bus_number = (uint8_t)bus;
    can = CANRegister(&init);
    if (can == NULL)
    {
        bus_number = 0u;
        return false;
    }
    state.configured = Configured();
    state.read_only = !state.configured;
    bus_off_events = DeviceDiagnostics()->bus_off_events;
    return true;
}

static bool SetTarget(MGControlMode mode, float value, uint32_t now)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (!state.configured || !cfg.output_enabled || state.faults != 0u ||
        stop_code != 0u || parameter_pending || !isfinite(value))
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
    if (state.mode != mode)
        mode_since_ms = now;
    target = value;
    command_ms = now;
    state.mode = mode;
    __set_PRIMASK(mask);
    return true;
}

bool MGEnable(uint32_t now_ms)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (!state.configured || !cfg.output_enabled || state.faults != 0u ||
        stop_code != 0u || parameter_pending ||
        state.mode == MG_SPEED || state.mode == MG_POSITION)
    {
        __set_PRIMASK(mask);
        return false;
    }
    if (state.mode == MG_DISABLED)
        state.mode = MG_STOPPED;
    start_pending = true;
    run_sent = false;
    start_ms = now_ms;
    __set_PRIMASK(mask);
    return true;
}

bool MGSetSpeed(float output_rad_s, uint32_t now_ms)
{
    if (!isfinite(output_rad_s) || fabsf(output_rad_s) > cfg.max_output_speed_rad_s)
        return false;
    return SetTarget(MG_SPEED, output_rad_s, now_ms);
}

bool MGSetPosition(float output_rad, uint32_t now_ms)
{
    if (!isfinite(output_rad) || !isfinite(cfg.output_zero_rad) ||
        !isfinite(cfg.min_output_position_rad) || !isfinite(cfg.max_output_position_rad) ||
        cfg.min_output_position_rad >= cfg.max_output_position_rad ||
        output_rad < cfg.min_output_position_rad || output_rad > cfg.max_output_position_rad ||
        !isfinite(cfg.max_output_speed_rad_s) || cfg.max_output_speed_rad_s <= 0.0f)
        return false;
    const float max_speed_dps = cfg.max_output_speed_rad_s * cfg.reduction_ratio * RAD_TO_DEG;
    const float motor_centideg = (output_rad + cfg.output_zero_rad) *
                                 cfg.direction * cfg.reduction_ratio * RAD_TO_DEG * 100.0f;
    if (!isfinite(max_speed_dps) || max_speed_dps < 1.0f || max_speed_dps > (float)UINT16_MAX ||
        !isfinite(motor_centideg) || fabsf(motor_centideg) >= (float)INT32_MAX)
        return false;
    return SetTarget(MG_POSITION, output_rad, now_ms);
}

void MGStop(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (cfg.output_enabled && state.configured && state.mode != MG_DISABLED)
    {
        if (ever_enabled || run_sent)
            stop_code = 0x81u;
        state.mode = MG_STOPPED;
        start_pending = false;
    }
    __set_PRIMASK(mask);
}

void MGDisable(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (cfg.output_enabled && state.configured && state.mode != MG_DISABLED)
    {
        stop_code = 0x80u;
        state.mode = MG_DISABLED;
        start_pending = false;
    }
    __set_PRIMASK(mask);
}

bool MGClearFault(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const MGStatus current = Snapshot(HAL_GetTick());
    if (!state.configured || !cfg.output_enabled ||
        current.mode == MG_SPEED || current.mode == MG_POSITION ||
        current.stop_pending || !current.online ||
        current.raw.status1.fault_flags != 0u ||
        DeviceDiagnostics()->bus_off)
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

/* 固定 8 字节经典标准帧发送；timeout=0 只尝试一次入队。 */
static bool Send(const uint8_t data[8])
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (can == NULL)
    {
        ++state.tx_errors;
        __set_PRIMASK(mask);
        return false;
    }
    memcpy(can->tx_buff, data, 8u);
    memcpy(state.last_tx, data, 8u);
    state.last_tx_ms = HAL_GetTick();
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
        return 7u; // F32
    if (id == 0x8Eu || id == 0x90u || id == 0x92u || id == 0x94u)
        return 6u; // S32
    if (id == 0x8Cu || id == 0xC7u || id == 0xC9u)
        return 4u; // S16
    if (id == 0x0041u || id == 0xBEu || id == 0xBFu || id == 0xB9u || id == 0xC6u ||
        id == 0xD9u || id == 0xE000u || id == 0xE040u || id == 0xE041u || id == 0xE042u)
        return 3u; // U16
    if (id == 0x0000u || id == 0x0001u || id == 0x0002u || id == 0x0003u ||
        id == 0x0006u || id == 0x0008u || id == 0x001Eu || id == 0x001Fu ||
        id == 0x002Fu || id == 0x00ABu || id == 0x00C0u || id == 0x00C4u ||
        id == 0x00C5u || id == 0x00C8u || id == 0x00CAu || id == 0x00CBu ||
        id == 0x00DAu)
        return 1u; // U8
    if (id == 0xCCu || id == 0xDBu || (id >= 0xE010u && id <= 0xE019u) ||
        (id >= 0xE020u && id <= 0xE029u) || (id >= 0xE030u && id <= 0xE034u))
        return 5u; // U32 including text blocks
    return 0u;
}

bool MGReadParameter(uint16_t id)
{
    const uint8_t type = ParameterType(id);
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (can == NULL || cfg.protocol_version != 240u || parameter_pending || type == 0u ||
        state.mode == MG_SPEED || state.mode == MG_POSITION ||
        start_pending || stop_code != 0u)
    {
        __set_PRIMASK(mask);
        return false;
    }
    parameter_id = id;
    parameter_type = type;
    parameter_pending = true;
    parameter_sent = false;
    __set_PRIMASK(mask);
    return true;
}

/* 处理 V2.40 参数请求；返回 true 表示本周期已发送参数帧或仍在等待回复。 */
static bool ProcessParameter(uint32_t now_ms)
{
    bool pending;
    bool sent;
    uint32_t started;
    uint16_t id;
    uint8_t type;
    const uint32_t lock = __get_PRIMASK();
    __disable_irq();
    pending = parameter_pending;
    sent = parameter_sent;
    started = parameter_ms;
    id = parameter_id;
    type = parameter_type;
    if (pending && sent && (uint32_t)(now_ms - started) >= MG_PARAMETER_TIMEOUT_MS)
    {
        parameter_pending = false;
        pending = false;
    }
    __set_PRIMASK(lock);
    if (!pending || sent)
        return false; // 未请求或等待回复时继续正常状态/角度轮询。
    uint8_t data[8] = {0x40u, type};
    Put16(data + 2, id);
    Send(data); // 入队失败也进入等待/超时，避免每个周期无限重试。
    const uint32_t update = __get_PRIMASK();
    __disable_irq();
    if (parameter_pending && parameter_id == id)
    {
        parameter_sent = true;
        parameter_ms = now_ms;
    }
    __set_PRIMASK(update);
    return true;
}

/**
 * @brief 周期查询状态/角度/诊断字段。
 * @note 空闲或只读时优先保证 0x9A/0x9C 新鲜，再轮询 0x92/0x94/0x90(修正/原始)；
 * 运动控制时 0x9C 由 A2/A4 回包刷新，只额外轮询 0x9A 和位置/诊断所需 0x92。
 */
static void PollQueries(uint32_t now_ms, bool control, bool position_mode, const MGStatus *current)
{
    const uint32_t poll_ms = cfg.feedback_timeout_ms / 3u;
    const uint32_t slow_ms = poll_ms * 2u;
    if (!Fresh(current->raw.status1.frames, current->raw.status1.timestamp_ms, now_ms) ||
        (uint32_t)(now_ms - status_query_ms) >= poll_ms)
    {
        if (Command(0x9Au))
            status_query_ms = now_ms;
        return;
    }
    if (control)
    {
        if ((position_mode &&
             !Fresh(current->raw.multi_angle.frames, current->raw.multi_angle.timestamp_ms, now_ms)) ||
            (uint32_t)(now_ms - angle_query_ms) >= (position_mode ? poll_ms : slow_ms))
        {
            if (Command(0x92u))
                angle_query_ms = now_ms;
        }
        return;
    }
    if (!Fresh(current->raw.status2.frames, current->raw.status2.timestamp_ms, now_ms) ||
        (uint32_t)(now_ms - status2_query_ms) >= poll_ms)
    {
        if (Command(0x9Cu))
            status2_query_ms = now_ms;
        return;
    }
    if ((uint32_t)(now_ms - diag_query_ms) >= slow_ms)
    {
        static const uint8_t sequence[4] = {0x92u, 0x94u, 0x90u, 0x90u};
        const uint8_t code = sequence[diag_index & 3u];
        uint8_t data[8] = {code};
        if (code == 0x90u)
            data[1] = (diag_index & 3u) == 2u ? 0u : 1u;
        if (Send(data))
        {
            diag_query_ms = now_ms;
            ++diag_index;
        }
    }
}

/**
 * @brief Motor 任务 1 ms 周期入口：联锁、参数查询、开启确认、运动帧与反馈轮询。
 * @note 普通停止 0x81 绕过控制分频并持续重试直到真实回包；只读模式永不发送管理/运动帧。
 */
void MGTask(uint32_t now_ms, bool output_allowed)
{
    if (can == NULL)
        return;

    const uint32_t check_mask = __get_PRIMASK();
    __disable_irq();
    now_ms = HAL_GetTick();
    MGStatus current = Snapshot(now_ms);
    const bool enabled_config = state.configured && cfg.output_enabled;
    const MGControlMode active_mode = state.mode;
    const bool control = enabled_config && (active_mode == MG_SPEED || active_mode == MG_POSITION);
    const bool starting = enabled_config && start_pending;
    uint32_t faults = 0u;
    if (control)
    {
        if (!output_allowed)
            faults |= MG_FAULT_SAFETY;
        if (DeviceDiagnostics()->bus_off ||
            DeviceDiagnostics()->bus_off_events != bus_off_events)
            faults |= MG_FAULT_BUS;
        if ((uint32_t)(now_ms - command_ms) >= cfg.command_timeout_ms)
            faults |= MG_FAULT_COMMAND;
        if (current.raw.status1.frames != 0u && current.raw.status1.fault_flags != 0u)
            faults |= MG_FAULT_MOTOR;
        if (!current.online &&
            (!start_pending || (uint32_t)(now_ms - start_ms) >= cfg.feedback_timeout_ms))
            faults |= MG_FAULT_FEEDBACK;
        if (active_mode == MG_POSITION && !(current.feedback.valid & MOTOR_VALID_POSITION) &&
            !start_pending &&
            (uint32_t)(now_ms - mode_since_ms) >= cfg.feedback_timeout_ms)
            faults |= MG_FAULT_FEEDBACK;
        if (!start_pending && !current.enabled)
            faults |= MG_FAULT_MOTOR;
    }
    else if (starting)
    {
        if (!output_allowed)
            faults |= MG_FAULT_SAFETY;
        if (DeviceDiagnostics()->bus_off ||
            DeviceDiagnostics()->bus_off_events != bus_off_events)
            faults |= MG_FAULT_BUS;
        if (current.raw.status1.frames != 0u && current.raw.status1.fault_flags != 0u)
            faults |= MG_FAULT_MOTOR;
    }
    bool abort = false;
    if (faults != 0u)
    {
        Fault(faults);
        abort = true;
    }
    bus_off_events = DeviceDiagnostics()->bus_off_events;
    const uint8_t pending_stop = stop_code;
    __set_PRIMASK(check_mask);

    if (pending_stop != 0u)
    {
        Command(pending_stop);
        return;
    }
    if (abort)
        return;
    if (step_started && (uint32_t)(now_ms - last_step_ms) < cfg.control_period_ms)
        return;
    step_started = true;
    last_step_ms = now_ms;

    if (ProcessParameter(now_ms))
        return;

    MGStatus snapshot = MGReadStatus(now_ms);
    bool starting_now = false;
    bool run_sent_now = false;
    {
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        starting_now = state.configured && cfg.output_enabled && start_pending &&
                       state.faults == 0u && stop_code == 0u;
        run_sent_now = run_sent;
        __set_PRIMASK(mask);
    }
    if (starting_now)
    {
        if (!snapshot.online)
        {
            Command(!Fresh(snapshot.raw.status1.frames, snapshot.raw.status1.timestamp_ms, now_ms) ?
                        0x9Au : 0x9Cu);
            return;
        }
        if (snapshot.mode == MG_POSITION &&
            !(snapshot.feedback.valid & MOTOR_VALID_POSITION))
        {
            Command(0x92u);
            return;
        }
        if (!run_sent_now)
        {
            const uint32_t mask = __get_PRIMASK();
            __disable_irq();
            if (state.configured && cfg.output_enabled && start_pending &&
                state.faults == 0u && stop_code == 0u && !run_sent)
            {
                if (Command(0x88u))
                {
                    run_sent = ever_enabled = true;
                    run_ms = now_ms;
                    run_status_frames = state.raw.status1.frames;
                    if (Command(0x9Au))
                        status_query_ms = now_ms;
                }
            }
            __set_PRIMASK(mask);
            return;
        }
        bool confirmed = false;
        {
            const uint32_t mask = __get_PRIMASK();
            __disable_irq();
            confirmed = state.raw.status1.frames > run_status_frames &&
                        Fresh(state.raw.status1.frames, state.raw.status1.timestamp_ms, now_ms) &&
                        MotorOn(&state.raw);
            __set_PRIMASK(mask);
        }
        if (!confirmed)
        {
            if ((uint32_t)(now_ms - run_ms) >= cfg.feedback_timeout_ms)
            {
                Fault(MG_FAULT_MOTOR);
                if (stop_code != 0u)
                    Command(stop_code);
            }
            else
                Command(0x9Au);
            return;
        }
        {
            const uint32_t mask = __get_PRIMASK();
            __disable_irq();
            if (start_pending)
                start_pending = false;
            __set_PRIMASK(mask);
        }
    }

    bool control_now;
    MGControlMode mode;
    float reference;
    {
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        control_now = state.configured && cfg.output_enabled && state.faults == 0u &&
                      stop_code == 0u && (state.mode == MG_SPEED || state.mode == MG_POSITION);
        mode = state.mode;
        reference = target;
        __set_PRIMASK(mask);
    }
    if (control_now)
    {
        if (mode == MG_POSITION && !(snapshot.feedback.valid & MOTOR_VALID_POSITION))
        {
            if (Command(0x92u))
                angle_query_ms = now_ms;
            return;
        }
        uint8_t data[8] = {mode == MG_SPEED ? 0xA2u : 0xA4u};
        if (mode == MG_SPEED)
        {
            Put16(data + 2, (uint16_t)lroundf(cfg.current_limit_a / cfg.current_a_per_lsb));
            Put32(data + 4, (uint32_t)(int32_t)lroundf(reference * cfg.direction *
                                      cfg.reduction_ratio * RAD_TO_DEG * 100.0f));
        }
        else
        {
            Put16(data + 2, (uint16_t)lroundf(cfg.max_output_speed_rad_s * cfg.reduction_ratio *
                                              RAD_TO_DEG));
            Put32(data + 4, (uint32_t)(int32_t)lroundf((reference + cfg.output_zero_rad) *
                                      cfg.direction * cfg.reduction_ratio * RAD_TO_DEG * 100.0f));
        }
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        if (state.configured && cfg.output_enabled && state.faults == 0u && stop_code == 0u &&
            (state.mode == MG_SPEED || state.mode == MG_POSITION) && state.mode == mode)
            Send(data);
        __set_PRIMASK(mask);
    }

    snapshot = MGReadStatus(now_ms);
    PollQueries(now_ms, control_now, control_now && mode == MG_POSITION, &snapshot);
}
