/**
 * @file gimbal.c
 * @brief Yaw/Pitch关节、INS姿态目标与旋转基座补偿。
 * @details
 * Robot任务5 ms读取一致快照并执行角度/速度串级PID，Motor任务1 ms发送MIT扭矩。
 * 关节配置在motor_config.h，安装/零偏在imu_config.h；没有独立底盘IMU。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-15
 */
#include "gimbal.h"
#include "robot_def.h"
#include "dmmotor.h"
#include "ins_task.h"
#include "controller.h"
#include "control_math.h"
#include "motor_manager.h"
#include "safety.h"
#include <math.h>
#include <string.h>

static DMMotorInstance *motors[2];
static PIDInstance angle_pid[2], rate_pid[2];
static Gimbal_Ctrl_Cmd_s requested;
static uint32_t command_ms, previous_ms, command_generation;
static bool command_seen, kinematics_valid;
static gimbal_mode_e previous_mode;
static Gimbal_Upload_Data_s feedback = {.isolated = 1};
static const int directions[2] = MC02_GIMBAL_DIRECTIONS;
static const float ratios[2] = MC02_GIMBAL_EXTERNAL_RATIOS;
static const float zeros[2] = MC02_GIMBAL_JOINT_ZEROS_RAD;
static const float minimum[2] = MC02_GIMBAL_MIN_ANGLES_RAD;
static const float maximum[2] = MC02_GIMBAL_MAX_ANGLES_RAD;
static const float speed_limits[2] = MC02_GIMBAL_MAX_SPEEDS_RAD_S;
static const float torque_limits[2] = MC02_GIMBAL_TORQUE_LIMITS_NM;
static const float home_axes[2][3] = MC02_GIMBAL_AXES_HOME;

static float Dot(const float a[3], const float b[3])
{
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
}

static void ResetControllers(void)
{
    for (unsigned i = 0; i < 2; ++i)
    {
        PIDReset(&angle_pid[i]);
        PIDReset(&rate_pid[i]);
    }
}

/**
 * @brief 确认两轴机械/协议配置并登记J4310及串级PID。
 * @note RobotInit调用一次；Yaw绑定CAN3、Pitch绑定CAN2，两路波特率均确认才登记。
 * PMAX/VMAX是电机反馈域，外传动换算后的关节范围须在其内，注册无TX。
 */
void GimbalInit(void)
{
    if (!MC02_GIMBAL_PROFILE_CONFIRMED || !MC02_CAN2_BITRATE_CONFIRMED ||
        !MC02_CAN3_BITRATE_CONFIRMED)
        return;
    const PID_Init_Config_s position[2] = MC02_GIMBAL_POSITION_PIDS;
    const PID_Init_Config_s velocity[2] = MC02_GIMBAL_VELOCITY_PIDS;
    const DMMotorConfig config[2] = {
        {MC02_YAW_CAN_HANDLE, MC02_YAW_CAN_ID, MC02_YAW_MASTER_ID,
         MC02_YAW_POSITION_LIMIT_RAD, MC02_YAW_VELOCITY_LIMIT_RAD_S,
         MC02_YAW_TORQUE_LIMIT_NM, torque_limits[0], MC02_ACTUATOR_FEEDBACK_TIMEOUT_MS,
         MC02_ACTUATOR_COMMAND_TIMEOUT_MS, 1u, MC02_J4310_PROTOCOL_CONFIRMED},
        {MC02_PITCH_CAN_HANDLE, MC02_PITCH_CAN_ID, MC02_PITCH_MASTER_ID,
         MC02_PITCH_POSITION_LIMIT_RAD, MC02_PITCH_VELOCITY_LIMIT_RAD_S,
         MC02_PITCH_TORQUE_LIMIT_NM, torque_limits[1], MC02_ACTUATOR_FEEDBACK_TIMEOUT_MS,
         MC02_ACTUATOR_COMMAND_TIMEOUT_MS, 1u, MC02_J4310_PROTOCOL_CONFIRMED},
    };
    for (unsigned i = 0; i < 2; ++i)
    {
        if ((directions[i] != 1 && directions[i] != -1) ||
            !isfinite(ratios[i]) || ratios[i] <= 0 || !isfinite(zeros[i]) ||
            !isfinite(minimum[i]) || !isfinite(maximum[i]) || minimum[i] >= maximum[i] ||
            !isfinite(speed_limits[i]) || speed_limits[i] <= 0 ||
            fabsf(zeros[i] + directions[i]*ratios[i]*minimum[i]) > config[i].position_limit_rad ||
            fabsf(zeros[i] + directions[i]*ratios[i]*maximum[i]) > config[i].position_limit_rad ||
            ratios[i]*speed_limits[i] > config[i].velocity_limit_rad_s ||
            !PIDConfigurationValid(&position[i]) || position[i].Kp <= 0 ||
            position[i].MaxOut <= 0 || position[i].MaxOut > speed_limits[i] ||
            !PIDConfigurationValid(&velocity[i]) || velocity[i].Kp <= 0 ||
            velocity[i].MaxOut <= 0 || velocity[i].MaxOut > torque_limits[i])
            return;
    }
    for (unsigned i = 0; i < 2; ++i)
    {
        motors[i] = DMMotorInit(&config[i]);
        if (!motors[i])
            return;
        PIDInit(&angle_pid[i], &position[i]);
        PIDInit(&rate_pid[i], &velocity[i]);
    }
    kinematics_valid = MC02_GIMBAL_KINEMATICS_CONFIRMED &&
        fabsf(Dot(home_axes[0], home_axes[0])-1.0f) < 0.001f &&
        fabsf(Dot(home_axes[1], home_axes[1])-1.0f) < 0.001f &&
        fabsf(Dot(home_axes[0], home_axes[1])) < 0.001f;
    feedback.configured = true;
    feedback.isolated = 0;
    mc02_motors[MOTOR_YAW].isolated = false;
    mc02_motors[MOTOR_PITCH].isolated = false;
}

/**
 * @brief 原子复制上层周期目标并记录接收时间与代次。
 * @note 内部MCU接口；ZERO立即标记两轴停止，不在Setter中计算PID或重放旧目标。
 */
void GimbalSetCommand(const Gimbal_Ctrl_Cmd_s *command)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    requested = *command;
    command_ms = HAL_GetTick();
    command_seen = true;
    ++command_generation;
    if (command->gimbal_mode == GIMBAL_ZERO_FORCE)
        for (unsigned i = 0; i < 2; ++i)
            if (motors[i])
                DMMotorStop(motors[i]);
    __set_PRIMASK(mask);
}

/**
 * @brief 提交ZERO_FORCE停止请求，保留电机机械零位。
 * @note 可由上层显式调用；实际FD在Motor更新中非阻塞提交。
 */
void GimbalStop(void)
{
    const Gimbal_Ctrl_Cmd_s stop = {0};
    GimbalSetCommand(&stop);
}

/**
 * @brief 同时标记两轴停止，并在应用上下文清理控制器状态。
 * @note 由GimbalTask调用；成批更新避免Motor在中间只发送一轴新目标。
 */
static void StopMotors(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    for (unsigned i = 0; i < 2; ++i)
    {
        if (motors[i])
            DMMotorStop(motors[i]);
        feedback.torque_command_nm[i] = 0;
        feedback.reference_joint_rate_rad_s[i] = 0;
    }
    __set_PRIMASK(mask);
    if (previous_mode != GIMBAL_ZERO_FORCE)
        ResetControllers();
    previous_mode = GIMBAL_ZERO_FORCE;
    feedback.mode = GIMBAL_ZERO_FORCE;
}

// 姿态误差表示在当前已校正的IMU刚体坐标中，不是未经安装旋转的传感器坐标。
/**
 * @brief 求q_current共轭乘q_desired的短弧旋转向量。
 * @note 四元数把当前刚体向量转到INS参考系；误差向量落在当前刚体坐标，后续投影到关节正轴。
 */
static void OrientationError(const float current[4], const float desired[4], float error[3])
{
    float q[4] = {
        current[0]*desired[0] + current[1]*desired[1] + current[2]*desired[2] + current[3]*desired[3],
        current[0]*desired[1] - current[1]*desired[0] - current[2]*desired[3] + current[3]*desired[2],
        current[0]*desired[2] + current[1]*desired[3] - current[2]*desired[0] - current[3]*desired[1],
        current[0]*desired[3] - current[1]*desired[2] + current[2]*desired[1] - current[3]*desired[0],
    };
    if (q[0] < 0)
        for (unsigned i = 0; i < 4; ++i)
            q[i] = -q[i];
    const float norm = sqrtf(q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
    const float scale = norm > 1e-6f ? 2.0f*atan2f(norm, q[0])/norm : 2.0f;
    for (unsigned i = 0; i < 3; ++i)
        error[i] = scale*q[i+1];
}

/**
 * @brief 读取关节/INS快照，生成关节或姿态目标的MIT扭矩。
 * @note Robot任务5 ms；时间、命令、电机和INS快照同步复制，PID在锁外计算，最终提交核对代次。
 * 姿态模式用gyro-J*qdot估计基座角速度；无独立底盘IMU，未确认安装/轴向时禁止该模式。
 */
void GimbalTask(void)
{
    Gimbal_Ctrl_Cmd_s command;
    uint32_t received_ms;
    uint32_t generation;
    bool seen;
    MotorDeviceStatus samples[2];
    INS_Snapshot ins;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = HAL_GetTick();
    command = requested;
    received_ms = command_ms;
    generation = command_generation;
    seen = command_seen;
    for (unsigned i = 0; i < 2; ++i)
        samples[i] = MotorManagerRead(MOTOR_YAW+i, now, MC02_ACTUATOR_FEEDBACK_TIMEOUT_MS);
    feedback.imu_valid = INSReadSnapshot(&ins, now) && ins.installation_confirmed && ins.bias_confirmed;
    __set_PRIMASK(mask);
    feedback.motors_online_mask = 0;
    feedback.joint_valid_mask = 0;
    for (unsigned i = 0; i < 2; ++i)
    {
        const MotorDeviceStatus motor = samples[i];
        if (motor.online)
            feedback.motors_online_mask |= 1u << i;
        if (feedback.configured && motor.online &&
            (motor.feedback.valid & (MOTOR_VALID_POSITION | MOTOR_VALID_VELOCITY)) ==
             (MOTOR_VALID_POSITION | MOTOR_VALID_VELOCITY))
        {
            feedback.joint_angle_rad[i] = directions[i]*(motor.feedback.position_rad-zeros[i])/ratios[i];
            feedback.joint_rate_rad_s[i] = directions[i]*motor.feedback.velocity_rad_s/ratios[i];
            feedback.joint_valid_mask |= 1u << i;
        }
    }
    feedback.timestamp_ms = now;
    feedback.base_rate_valid = false;
    float axes[2][3];
    memcpy(axes, home_axes, sizeof(axes));
    if (feedback.imu_valid)
    {
        float roll;
        QuaternionToEuler(ins.quaternion, &feedback.imu_yaw_rad, &feedback.imu_pitch_rad, &roll);
        memcpy(feedback.imu_rate_body_rad_s, ins.attitude.Gyro, sizeof(ins.attitude.Gyro));
        if (kinematics_valid && feedback.joint_valid_mask == 3)
        {
            const float half = -0.5f*feedback.joint_angle_rad[1];
            const float rotation[4] = {cosf(half), home_axes[1][0]*sinf(half),
                home_axes[1][1]*sinf(half), home_axes[1][2]*sinf(half)};
            QuaternionRotate(rotation, home_axes[0], axes[0]);
            for (unsigned j = 0; j < 3; ++j)
                feedback.base_rate_body_rad_s[j] = ins.attitude.Gyro[j] -
                    axes[0][j]*feedback.joint_rate_rad_s[0] - axes[1][j]*feedback.joint_rate_rad_s[1];
            feedback.base_rate_valid = true;
        }
    }
    if (!feedback.configured)
        return;
    const bool active = command.gimbal_mode != GIMBAL_ZERO_FORCE;
    if (active && (!seen || (uint32_t)(now-received_ms) >= MC02_ACTUATOR_COMMAND_TIMEOUT_MS ||
        !isfinite(command.yaw_rad) || !isfinite(command.pitch_rad) ||
        !isfinite(command.rate_feedforward_rad_s[0]) || !isfinite(command.rate_feedforward_rad_s[1]) ||
        (command.gimbal_mode != GIMBAL_FREE_MODE && command.gimbal_mode != GIMBAL_GYRO_MODE)))
        feedback.faults |= GIMBAL_FAULT_COMMAND;
    if (!SafetySystemReady())
        feedback.faults |= GIMBAL_FAULT_SYSTEM;
    for (unsigned i = 0; i < 2; ++i)
        if (DMMotorReadStatus(motors[i]).faults)
            feedback.faults |= GIMBAL_FAULT_MOTOR;
    if (command.gimbal_mode == GIMBAL_GYRO_MODE &&
        (!feedback.imu_valid || !kinematics_valid))
        feedback.faults |= GIMBAL_FAULT_IMU;
    if (!active || feedback.faults)
    {
        StopMotors();
        if (!active && command.clear_fault && SafetySystemReady() &&
            DMMotorClearFault(motors[0]) && DMMotorClearFault(motors[1]))
            feedback.faults = 0;
        previous_ms = now;
        return;
    }
    // 显式启动可先请求零扭矩与使能反馈，避免首次无反馈时无法进入闭环。
    if (feedback.joint_valid_mask != 3)
    {
        const DMMITCommand zero = {0};
        const uint32_t start_mask = __get_PRIMASK();
        __disable_irq();
        if (generation != command_generation)
        {
            __set_PRIMASK(start_mask);
            return;
        }
        const bool yaw_ok = DMMotorSetMITCommand(motors[0], &zero);
        const bool pitch_ok = DMMotorSetMITCommand(motors[1], &zero);
        if (!yaw_ok || !pitch_ok)
        {
            feedback.faults |= GIMBAL_FAULT_MOTOR;
            StopMotors();
        }
        __set_PRIMASK(start_mask);
        previous_ms = now;
        return;
    }
    if (previous_mode != command.gimbal_mode)
        ResetControllers();
    const float dt = previous_ms == 0 ? MC02_ROBOT_TASK_DELAY_MS*0.001f : (now-previous_ms)*0.001f;
    previous_ms = now;
    previous_mode = command.gimbal_mode;
    feedback.mode = command.gimbal_mode;
    float error[2] = {command.yaw_rad-feedback.joint_angle_rad[0], command.pitch_rad-feedback.joint_angle_rad[1]};
    if (command.gimbal_mode == GIMBAL_GYRO_MODE)
    {
        float roll, unused_yaw, unused_pitch, desired[4], vector[3];
        QuaternionToEuler(ins.quaternion, &unused_yaw, &unused_pitch, &roll);
        QuaternionFromEuler(command.yaw_rad, command.pitch_rad, roll, desired);
        OrientationError(ins.quaternion, desired, vector);
        error[0] = Dot(vector, axes[0]);
        error[1] = Dot(vector, axes[1]);
    }
    DMMITCommand output[2] = {{.torque_nm = 0}, {.torque_nm = 0}};
    for (unsigned i = 0; i < 2; ++i)
    {
        const float target = ControlClamp(feedback.joint_angle_rad[i]+error[i], minimum[i], maximum[i]);
        float rate = PIDCalculateWithDt(&angle_pid[i], feedback.joint_angle_rad[i], target, dt) +
                     command.rate_feedforward_rad_s[i];
        if (command.gimbal_mode == GIMBAL_GYRO_MODE)
            rate -= Dot(feedback.base_rate_body_rad_s, axes[i]);
        rate = ControlClamp(rate, -speed_limits[i], speed_limits[i]);
        if ((feedback.joint_angle_rad[i] <= minimum[i] && rate < 0) ||
            (feedback.joint_angle_rad[i] >= maximum[i] && rate > 0))
            rate = 0;
        feedback.reference_joint_rate_rad_s[i] = rate;
        const float torque = directions[i]*PIDCalculateWithDt(&rate_pid[i], feedback.joint_rate_rad_s[i], rate, dt);
        feedback.torque_command_nm[i] = torque;
        output[i].torque_nm = torque;
    }
    const uint32_t output_mask = __get_PRIMASK();
    __disable_irq();
    if (generation != command_generation)
    {
        __set_PRIMASK(output_mask);
        return;
    }
    const bool yaw_ok = DMMotorSetMITCommand(motors[0], &output[0]);
    const bool pitch_ok = DMMotorSetMITCommand(motors[1], &output[1]);
    if (!yaw_ok || !pitch_ok)
        feedback.faults |= GIMBAL_FAULT_MOTOR;
    if (feedback.faults)
        StopMotors();
    __set_PRIMASK(output_mask);
}

const Gimbal_Upload_Data_s *GimbalReadFeedback(void) { return &feedback; }
