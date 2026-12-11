/**
 * @file chassis.c
 * @author NeoZeng neozng@hnu.edu.cn
 * @brief 普通四全向轮底盘应用与整组联锁。
 *
 * @version 0.1
 * @date 2022-12-04
 *
 * @copyright Copyright (c) 2022
 * @details
 * Robot任务5 ms订阅车体mm/s、rad/s参考，运动学输出四轮转子deg/s。
 * 本文件只提交参考/启停，1 ms Motor任务执行P630速度PID与CAN分组发送。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */

#include "chassis.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "omni_kinematics.h"
#include "message_center.h"
#include <math.h>
#include <stddef.h>
#include "safety.h"

static Publisher_t *chassis_pub;
static Subscriber_t *chassis_sub;
static Chassis_Upload_Data_s chassis_feedback_data = {.wheel_fault_latched = 1U};

#if MC02_CHASSIS_FEEDBACK_ONLY
enum { P630_FEEDBACK_ID_COUNT = 8 };
// Ozone 按电调编号查看反馈。编号和轮位的对应关系仍需在台架上确认。
DJIMotorInstance *mc02_p630_feedback_by_id[P630_FEEDBACK_ID_COUNT];
volatile uint8_t mc02_p630_healthy_ids;
#endif

#if MC02_CHASSIS_PROFILE_CONFIRMED
static const OmniGeometry geometry = {
    .wheels = {MC02_WHEEL_LF_POSE, MC02_WHEEL_RF_POSE, MC02_WHEEL_LB_POSE, MC02_WHEEL_RB_POSE},
    .radius_mm = MC02_WHEEL_RADIUS_MM,
    .motor_to_wheel_ratio = MC02_WHEEL_GEAR_RATIO,
    .max_motor_rpm = MC02_CHASSIS_MAX_MOTOR_RPM,
};

static const PID_Init_Config_s wheel_speed_pid = {
    .Kp = MC02_CHASSIS_SPEED_KP,
    .Ki = MC02_CHASSIS_SPEED_KI,
    .Kd = MC02_CHASSIS_SPEED_KD,
    .MaxOut = MC02_CHASSIS_SPEED_OUTPUT_LIMIT,
    .Improve = PID_Integral_Limit,
    .IntegralLimit = MC02_CHASSIS_SPEED_INTEGRAL_LIMIT,
};

static OmniKinematics wheel_kinematics;
static DJIMotorInstance *wheel_motors[OMNI_WHEEL_COUNT];
static bool wheels_configured;

/**
 * @brief 按本车几何与控制参数登记四个P630速度实例。
 * @note ChassisInit主动分支调用一次；方向为±1，当前同一电流组要求四个ID为1..4。
 */
static bool InitWheels(void)
{
    static const int ids[OMNI_WHEEL_COUNT] = {
        MC02_WHEEL_LF_ID, MC02_WHEEL_RF_ID, MC02_WHEEL_LB_ID, MC02_WHEEL_RB_ID,
    };
    static const int directions[OMNI_WHEEL_COUNT] = {
        MC02_WHEEL_LF_DIRECTION, MC02_WHEEL_RF_DIRECTION,
        MC02_WHEEL_LB_DIRECTION, MC02_WHEEL_RB_DIRECTION,
    };

    if (!OmniKinematicsInit(&wheel_kinematics, &geometry) ||
        !isfinite(wheel_speed_pid.Kp) || wheel_speed_pid.Kp <= 0.0f ||
        !isfinite(wheel_speed_pid.Ki) || wheel_speed_pid.Ki < 0.0f ||
        !isfinite(wheel_speed_pid.Kd) || wheel_speed_pid.Kd < 0.0f ||
        !isfinite(wheel_speed_pid.IntegralLimit) || wheel_speed_pid.IntegralLimit < 0.0f ||
        !isfinite(wheel_speed_pid.MaxOut) || wheel_speed_pid.MaxOut <= 0.0f ||
        wheel_speed_pid.MaxOut > MC02_CHASSIS_MAX_CURRENT_COMMAND ||
        MC02_CHASSIS_MAX_CURRENT_COMMAND <= 0 ||
        MC02_CHASSIS_MAX_CURRENT_COMMAND > DJI_M3508_MAX_CURRENT_COMMAND)
        return false;

    uint8_t ids_seen = 0;
    for (size_t wheel = 0; wheel < OMNI_WHEEL_COUNT; ++wheel)
    {
        if (ids[wheel] < 1 || ids[wheel] > OMNI_WHEEL_COUNT ||
            (directions[wheel] != 1 && directions[wheel] != -1))
            return false;
        const uint8_t bit = 1U << (ids[wheel] - 1);
        if (ids_seen & bit)
            return false;
        ids_seen |= bit;
    }

    Motor_Init_Config_s config = {
        .can_init_config.can_handle = MC02_CHASSIS_CAN_HANDLE,
        .controller_param_init_config.speed_PID = wheel_speed_pid,
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
        },
        .motor_type = M3508,
    };
    for (size_t wheel = 0; wheel < OMNI_WHEEL_COUNT; ++wheel)
    {
        config.can_init_config.tx_id = ids[wheel];
        config.controller_setting_init_config.motor_reverse_flag =
            directions[wheel] < 0 ? MOTOR_DIRECTION_REVERSE : MOTOR_DIRECTION_NORMAL;
        wheel_motors[wheel] = DJIMotorInitP630Wheel(
            &config, MC02_CHASSIS_MAX_CURRENT_COMMAND, MC02_CHASSIS_FEEDBACK_TIMEOUT_MS,
            MC02_CHASSIS_COMMAND_TIMEOUT_MS);
        if (wheel_motors[wheel] == NULL)
            return false;
    }
    return true;
}

/**
 * @brief 生成四轮目标并在一个短临界区提交整组启停。
 * @note Robot任务5 ms；任一轮故障禁止整组，明确人工停止回中才允许解除轮故障。
 */
static void UpdateWheelDrive(const Chassis_Ctrl_Cmd_s *command, bool received)
{
    if (!wheels_configured)
        return;

    float targets[OMNI_WHEEL_COUNT];
    const bool drive_requested = received && command->drive_enabled == 1U &&
                                 command->chassis_mode == CHASSIS_NO_FOLLOW;
    const bool targets_valid = drive_requested &&
        OmniMotorTargets(&wheel_kinematics, command->vx, command->vy, command->wz, targets);
    const bool clear_requested = received && command->wheel_fault_clear == 1U &&
        command->drive_enabled == 0U && command->chassis_mode == CHASSIS_ZERO_FORCE &&
        command->vx == 0.0f && command->vy == 0.0f && command->wz == 0.0f;

    // 四轮健康判定和参考/停止必须成批提交，防止1 ms Motor任务读取半组更新。
    const uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();

    uint8_t online_mask = 0;
    uint8_t drive_fault = 0;
    for (size_t wheel = 0; wheel < OMNI_WHEEL_COUNT; ++wheel)
    {
        if (DJIMotorFeedbackOnline(wheel_motors[wheel]))
            online_mask |= 1U << wheel;
        drive_fault |= DJIMotorTakeDriveFault(wheel_motors[wheel]);
    }

    const bool drive = SafetyUpdateChassis(online_mask, drive_fault != 0,
                                            clear_requested, targets_valid);
    chassis_feedback_data.wheel_online_mask = online_mask;
    chassis_feedback_data.wheel_fault_latched = mc02_safety.wheel_fault_latched;
    for (size_t wheel = 0; wheel < OMNI_WHEEL_COUNT; ++wheel)
    {
        if (drive)
        {
            DJIMotorSetRef(wheel_motors[wheel], targets[wheel]);
            DJIMotorEnable(wheel_motors[wheel]);
        }
        else
        {
            DJIMotorStop(wheel_motors[wheel]);
            DJIMotorSetRef(wheel_motors[wheel], 0.0f);
        }
    }
    __set_PRIMASK(interrupt_mask);
}
#endif

/**
 * @brief 选择主动、CAN1只收或禁用模式，并登记应用话题。
 * @note RobotInit调用一次；只收模式登记ID1..8原始反馈，不加入电流发送组。
 */
void ChassisInit(void)
{
#if MC02_CHASSIS_PROFILE_CONFIRMED
    wheels_configured = InitWheels();
#elif MC02_CHASSIS_FEEDBACK_ONLY
    for (uint32_t id = 1; id <= P630_FEEDBACK_ID_COUNT; ++id)
    {
        const CAN_Init_Config_s config = {
            .can_handle = MC02_CHASSIS_CAN_HANDLE,
            .rx_id = 0x200U + id,
            .tx_id = id, // BSP 用奇偶编号分配接收 FIFO。此实例不发送。
        };
        mc02_p630_feedback_by_id[id - 1U] = DJIMotorInitP630Feedback(config, MC02_CHASSIS_FEEDBACK_TIMEOUT_MS);
    }
#endif

    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
}

/**
 * @brief 消费一次底盘命令并发布轮在线和故障状态。
 * @note Robot任务5 ms；运动学/PID参数来自motor_config.h，CAN发送由Motor任务处理。
 */
void ChassisTask(void)
{
    Chassis_Ctrl_Cmd_s command = {0};
    const bool received = SubGetMessage(chassis_sub, &command) != 0;
#if MC02_CHASSIS_PROFILE_CONFIRMED
    UpdateWheelDrive(&command, received);
#elif MC02_CHASSIS_FEEDBACK_ONLY
    (void)received;
    uint8_t healthy_ids = 0;
    for (size_t index = 0; index < P630_FEEDBACK_ID_COUNT; ++index)
    {
        const DJIMotorInstance *motor = mc02_p630_feedback_by_id[index];
        if (motor != NULL && DJIMotorFeedbackOnline(motor))
            healthy_ids |= 1U << index;
    }
    mc02_p630_healthy_ids = healthy_ids;
#else
    (void)received;
#endif
    PubPushMessage(chassis_pub, &chassis_feedback_data);
}

bool ChassisConfigurationValid(void)
{
#if MC02_CHASSIS_PROFILE_CONFIRMED
    return wheels_configured;
#else
    return false;
#endif
}
