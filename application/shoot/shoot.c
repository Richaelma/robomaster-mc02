/**
 * @file shoot.c
 * @brief 左右摩擦轮及MG拨弹的基本启停与参考管理。
 * @details
 * Robot任务5 ms处理ShootSetCommand复制的周期命令；摩擦轮RPM转deg/s，MG保持输出轴rad/rad/s。
 * 协议/PID发送留给驱动和Motor任务；不包含完整单发/连发、热量或弹速策略。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-15
 */
#include "shoot.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "mg_motor.h"
#include "motor_manager.h"
#include "control_math.h"
#include "safety.h"
#include <math.h>

static DJIMotorInstance *friction[2];
static Shoot_Ctrl_Cmd_s requested;
static uint32_t command_ms, command_generation;
static bool command_seen;
static Shoot_Upload_Data_s feedback = {.isolated = 1};
static const int directions[2] = MC02_FRICTION_DIRECTIONS;
static const float maximum_rpm[2] = MC02_FRICTION_MAX_RPM;

/**
 * @brief 校验两路配置并登记可独立停止的P630速度实例。
 * @note ShootInit启动期调用；RPM上限、电流计数和速度PID全部来自本车配置。
 */
static void InitFriction(void)
{
    if (!MC02_FRICTION_PROFILE_CONFIRMED || !MC02_CAN2_BITRATE_CONFIRMED)
        return;
    const uint16_t ids[2] = {MC02_FRICTION_LEFT_ID, MC02_FRICTION_RIGHT_ID};
    const uint16_t current[2] = MC02_FRICTION_CURRENT_LIMITS;
    const PID_Init_Config_s pid[2] = MC02_FRICTION_SPEED_PIDS;
    if (ids[0] == ids[1])
        return;
    for (unsigned i = 0; i < 2; ++i)
        if (ids[i] < 1 || ids[i] > 8 || (directions[i] != 1 && directions[i] != -1) ||
            !isfinite(maximum_rpm[i]) || maximum_rpm[i] <= 0 ||
            current[i] == 0 || current[i] > DJI_M3508_MAX_CURRENT_COMMAND ||
            !PIDConfigurationValid(&pid[i]) || pid[i].Kp <= 0 ||
            pid[i].MaxOut <= 0 || pid[i].MaxOut > current[i])
            return;
    Motor_Init_Config_s config = {
        .can_init_config.can_handle = MC02_FRICTION_CAN_HANDLE,
        .controller_setting_init_config = {
            .outer_loop_type = SPEED_LOOP, .close_loop_type = SPEED_LOOP,
            .angle_feedback_source = MOTOR_FEED, .speed_feedback_source = MOTOR_FEED,
        },
        .motor_type = M3508,
    };
    for (unsigned i = 0; i < 2; ++i)
    {
        config.can_init_config.tx_id = ids[i];
        config.controller_param_init_config.speed_PID = pid[i];
        config.controller_setting_init_config.motor_reverse_flag =
            directions[i] < 0 ? MOTOR_DIRECTION_REVERSE : MOTOR_DIRECTION_NORMAL;
        friction[i] = DJIMotorInitP630Speed(&config, current[i],
            MC02_ACTUATOR_FEEDBACK_TIMEOUT_MS, MC02_ACTUATOR_COMMAND_TIMEOUT_MS);
        if (friction[i])
        {
            feedback.configured_mask |= 1u << i;
            mc02_motors[MOTOR_FRICTION_LEFT+i].isolated = false;
        }
    }
}

/**
 * @brief 登记双摩擦轮（CAN2）与单MG（CAN3），发布完整配置掩码。
 * @note RobotInit调用一次；MGInit登记成功不等于允许输出，还检查MGStatus.configured。
 */
void ShootInit(void)
{
    InitFriction();
#if !MC02_CAN3_FEEDBACK_ONLY
    if (MC02_CAN3_BITRATE_CONFIRMED && MC02_MG_CAN_ID != 0u &&
        (MC02_MG_PROTOCOL_VERSION == 236u || MC02_MG_PROTOCOL_VERSION == 240u))
    {
        const MGConfig config = {
            .can_handle = MC02_MG_CAN_HANDLE, .device_id = MC02_MG_CAN_ID,
            .feedback_id = MC02_MG_FEEDBACK_ID, .protocol_version = MC02_MG_PROTOCOL_VERSION,
            .output_enabled = true, .direction = MC02_MG_DIRECTION,
            .reduction_ratio = MC02_MG_REDUCTION_RATIO,
            .current_a_per_lsb = MC02_MG_CURRENT_A_PER_LSB,
            .current_limit_a = MC02_MG_CURRENT_LIMIT_A,
            .max_output_speed_rad_s = MC02_MG_MAX_OUTPUT_SPEED_RAD_S,
            .output_zero_rad = MC02_MG_OUTPUT_ZERO_RAD,
            .min_output_position_rad = MC02_MG_MIN_OUTPUT_POSITION_RAD,
            .max_output_position_rad = MC02_MG_MAX_OUTPUT_POSITION_RAD,
            .control_period_ms = MC02_MG_CONTROL_PERIOD_MS,
            .feedback_timeout_ms = MC02_ACTUATOR_FEEDBACK_TIMEOUT_MS,
            .command_timeout_ms = MC02_ACTUATOR_COMMAND_TIMEOUT_MS,
        };
        if (MGInit(&config))
        {
            /* 通信参数正确即已登记；运动参数完整时才计入主动配置掩码。 */
            if (MGReadStatus(HAL_GetTick()).configured)
            {
                feedback.configured_mask |= 4u;
                mc02_motors[MOTOR_LOADER].isolated = false;
            }
        }
    }
#endif
    feedback.isolated = feedback.configured_mask == 0;
}

/**
 * @brief 原子复制发射目标与时间，OFF立即标记驱动停止。
 * @note 上层周期刷新；协议打包不在这里执行，代次用于拒绝计算中的旧命令覆盖新停止。
 */
void ShootSetCommand(const Shoot_Ctrl_Cmd_s *command)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    requested = *command;
    command_ms = HAL_GetTick();
    command_seen = true;
    ++command_generation;
    if (command->shoot_mode == SHOOT_OFF)
    {
        for (unsigned i = 0; i < 2; ++i)
            if (friction[i])
                DJIMotorStop(friction[i]);
        MGStop();
    }
    __set_PRIMASK(mask);
}

/**
 * @brief 提交SHOOT_OFF，分别停止摩擦轮和拨弹请求。
 * @note 普通拨弹停止保持角度参考，不发送可能清圈数的0x80。
 */
void ShootStop(void)
{
    const Shoot_Ctrl_Cmd_s stop = {0};
    ShootSetCommand(&stop);
}

/**
 * @brief 更新反馈、独立摩擦轮参考与MG速度/位置请求。
 * @note Robot任务5 ms；RPM乘6交给既有deg/s速度环，MG接口保持输出轴rad/rad/s。
 * 清本地故障仅在OFF接受，设备真实ON不等同于应用正在请求运动。
 */
void ShootTask(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = HAL_GetTick();
    const Shoot_Ctrl_Cmd_s command = requested;
    const uint32_t age = now-command_ms;
    const bool seen = command_seen;
    const uint32_t generation = command_generation;
    const MGStatus loader = MGReadStatus(now);
    feedback.motors_online_mask = 0;
    feedback.enabled_mask = 0;
    for (unsigned i = 0; i < 2; ++i)
    {
        const MotorDeviceStatus motor = MotorManagerRead(MOTOR_FRICTION_LEFT+i, now,
                                                         MC02_ACTUATOR_FEEDBACK_TIMEOUT_MS);
        if (motor.online)
            feedback.motors_online_mask |= 1u << i;
        if (friction[i])
        {
            feedback.friction_rpm[i] = directions[i]*friction[i]->measure.speed_aps/6.0f;
            if (DJIMotorTakeDriveFault(friction[i]))
                feedback.faults |= 1u << i;
        }
    }
    __set_PRIMASK(mask);
    feedback.timestamp_ms = now;
    feedback.loader_enabled = loader.enabled;
    feedback.loader_position_rad = loader.feedback.position_rad;
    feedback.loader_speed_rad_s = loader.feedback.velocity_rad_s;
    feedback.loader_position_valid = loader.online && (loader.feedback.valid & MOTOR_VALID_POSITION);
    if (loader.online)
        feedback.motors_online_mask |= 4u;
    if (loader.faults)
        feedback.faults |= SHOOT_FAULT_LOADER;
    if (!feedback.configured_mask)
        return;
    const bool active = command.shoot_mode == SHOOT_ON;
    if ((command.shoot_mode != SHOOT_OFF && command.shoot_mode != SHOOT_ON) ||
        (active && (!seen || age >= MC02_ACTUATOR_COMMAND_TIMEOUT_MS ||
         command.friction_enable_mask > 3 || command.loader_mode > LOAD_POSITION ||
         (command.loader_mode == LOAD_SPEED && !isfinite(command.loader_speed_rad_s)) ||
         (command.loader_mode == LOAD_POSITION && !isfinite(command.loader_position_rad)) ||
         ((command.friction_enable_mask & 1u) && !isfinite(command.friction_rpm[0])) ||
         ((command.friction_enable_mask & 2u) && !isfinite(command.friction_rpm[1])))))
        feedback.faults |= SHOOT_FAULT_COMMAND;
    if (!SafetySystemReady())
        feedback.faults |= SHOOT_FAULT_SYSTEM;
    const bool drive = active && !(feedback.faults & (SHOOT_FAULT_COMMAND | SHOOT_FAULT_SYSTEM));
    const uint32_t output_mask = __get_PRIMASK();
    __disable_irq();
    if (generation != command_generation)
    {
        __set_PRIMASK(output_mask);
        return;
    }
    for (unsigned i = 0; i < 2; ++i)
    {
        if (!friction[i])
            continue;
        if (!active && command.clear_fault && SafetySystemReady() && DJIMotorFeedbackOnline(friction[i]))
            feedback.faults &= ~(1u << i);
        if (drive && (command.friction_enable_mask & (1u << i)) && !(feedback.faults & (1u << i)))
        {
            DJIMotorSetRef(friction[i], ControlClamp(command.friction_rpm[i], -maximum_rpm[i], maximum_rpm[i])*6.0f);
            DJIMotorEnable(friction[i]);
            feedback.enabled_mask |= 1u << i;
        }
        else
        {
            DJIMotorStop(friction[i]);
            DJIMotorSetRef(friction[i], 0);
        }
    }
    if (feedback.configured_mask & 4u)
    {
        if (!drive || (feedback.faults & SHOOT_FAULT_LOADER) || command.loader_mode == LOAD_STOP)
        {
            MGStop();
            feedback.loader_mode = LOAD_STOP;
        }
        else
        {
            const bool accepted = command.loader_mode == LOAD_SPEED ?
                MGSetSpeed(command.loader_speed_rad_s, now) : MGSetPosition(command.loader_position_rad, now);
            if (accepted)
            {
                feedback.enabled_mask |= 4u;
                feedback.loader_mode = command.loader_mode;
            }
            else
            {
                feedback.faults |= SHOOT_FAULT_LOADER;
                MGStop();
                feedback.loader_mode = LOAD_STOP;
            }
        }
        if (!active && command.clear_fault && SafetySystemReady() && MGClearFault())
            feedback.faults &= ~SHOOT_FAULT_LOADER;
    }
    if (!active && command.clear_fault && SafetySystemReady())
        feedback.faults &= ~(SHOOT_FAULT_COMMAND | SHOOT_FAULT_SYSTEM);
    __set_PRIMASK(output_mask);
}

const Shoot_Upload_Data_s *ShootReadFeedback(void) { return &feedback; }
