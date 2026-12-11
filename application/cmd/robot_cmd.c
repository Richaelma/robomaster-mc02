/**
 * @file robot_cmd.c
 * @brief 人工操作到受联锁底盘速度命令的转换。
 * @details
 * Robot任务每5 ms读取构建选择的VTM/DBUS，检查来源代次、停止回中和底盘反馈。
 * 输出chassis_cmd，反馈来自chassis_feed；尚未绑定Shoot/Gimbal键位，也不接视觉指令。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include "robot_def.h"
#include "robot_cmd.h"
#include "remote_control.h"
#include "message_center.h"
#include "bsp_log.h"

#include "operator_state.h"
#if MC02_OPERATOR_USE_VTM
#include "vtm_operator.h"
#endif

static Publisher_t *chassis_cmd_pub;
static Subscriber_t *chassis_feed_sub;
static OperatorState_s operator_state;

typedef struct
{
    uint32_t epoch;
    uint8_t online;
    uint8_t mode;
    uint8_t neutral;
    uint8_t stop_selected;
    uint8_t run_selected;
    uint8_t drive_ready;
    uint8_t drive_enabled;
    uint8_t wheel_online_mask;
    uint8_t wheel_fault_latched;
} OperatorDebug_s;

volatile OperatorDebug_s mc02_operator_debug;

bool RobotCMDOnline(void) { return mc02_operator_debug.online != 0; }

#if !MC02_OPERATOR_USE_VTM
enum
{
    DBUS_STICK_DEADBAND = MC02_OPERATOR_NEUTRAL_DEADBAND,
    DBUS_STICK_RANGE = RC_CH_VALUE_MAX - RC_CH_VALUE_OFFSET,
};
_Static_assert(DBUS_STICK_DEADBAND >= 0 && DBUS_STICK_DEADBAND < DBUS_STICK_RANGE,
               "Invalid DBUS stick deadband");

static bool DBUSStickNeutral(int16_t value)
{
    return value >= -DBUS_STICK_DEADBAND && value <= DBUS_STICK_DEADBAND;
}

static float DBUSNormalizedAxis(int16_t value)
{
    if (DBUSStickNeutral(value))
        return 0.0f;
    const int16_t deadband = value > 0 ? DBUS_STICK_DEADBAND : -DBUS_STICK_DEADBAND;
    return (float)(value - deadband) / (DBUS_STICK_RANGE - DBUS_STICK_DEADBAND);
}
#endif

/**
 * @brief 从构建固定的VTM或DBUS读取归一化人工运动意图。
 * @note Robot任务调用；返回方向量尚不是mm/s或rad/s，停止/代次信息另填入input。
 */
static OperatorMotion_s ReadOperator(OperatorInput_s *input)
{
#if MC02_OPERATOR_USE_VTM
    VtmOperatorSample_s remote = {0};
    input->online = VtmOperatorRead(&remote);
    input->epoch = remote.epoch;
    if (!input->online || remote.paused || remote.mode == VTM_OPERATOR_MODE_S)
        return (OperatorMotion_s){0};
    input->mode = 1;
    input->stop_selected = remote.mode == VTM_OPERATOR_MODE_C;
    input->run_selected = remote.mode == VTM_OPERATOR_MODE_N;
    const uint8_t keys = remote.motion_keys;
    input->neutral = remote.sticks_neutral && keys == 0;
    return OperatorKeyboard(keys);
#else
    RC_ctrl_t remote = {0};
    input->online = RemoteControlRead(&remote, &input->epoch);
    if (!input->online || switch_is_mid(remote.rc.switch_left))
        return (OperatorMotion_s){0};
    const bool keyboard = switch_is_up(remote.rc.switch_left);
    input->mode = keyboard ? 2 : 1;
    input->stop_selected = switch_is_down(remote.rc.switch_right);
    input->run_selected = switch_is_up(remote.rc.switch_right);
    const uint8_t keys = remote.key[KEY_PRESS].keys & OPERATOR_MOTION_KEYS;
    input->neutral = keys == 0 && DBUSStickNeutral(remote.rc.rocker_l_) &&
                     DBUSStickNeutral(remote.rc.rocker_l1) && DBUSStickNeutral(remote.rc.rocker_r_) &&
                     DBUSStickNeutral(remote.rc.rocker_r1);
    if (keyboard)
        return OperatorKeyboard(keys);
    // 两个右杆轴控制平移，左杆横轴控制车体转向。
    return (OperatorMotion_s){
        .forward = DBUSNormalizedAxis(remote.rc.rocker_r1),
        .left = -DBUSNormalizedAxis(remote.rc.rocker_r_),
        .yaw = -DBUSNormalizedAxis(remote.rc.rocker_l_),
    };
#endif
}

/**
 * @brief 初始化一种人工来源并注册底盘命令/反馈话题。
 * @note 启动期一次调用；不注册云台、发射或视觉执行器命令。
 */
void RobotCMDInit(void)
{
#if MC02_OPERATOR_USE_VTM
    if (!VtmOperatorInit(MC02_VTM_UART))
    {
        LOGWARNING("[cmd] VTM input unavailable");
    }
#else
    (void)RemoteControlInit(MC02_DBUS_UART);
#endif
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
}

/**
 * @brief 结合人工状态与四轮反馈生成车体速度命令。
 * @note Robot任务5 ms；只有完整底盘配置、四轮健康和人工重新使能后发布运动参考。
 */
void RobotCMDTask(void)
{
    OperatorInput_s input = {0};
    const OperatorMotion_s axis = ReadOperator(&input);
    Chassis_Upload_Data_s feedback = {0};
    const bool have_feedback = SubGetMessage(chassis_feed_sub, &feedback);
#if MC02_CHASSIS_PROFILE_CONFIRMED
    const float linear_limit = MC02_OPERATOR_MAX_LINEAR_MM_S;
    const float yaw_limit = MC02_OPERATOR_MAX_YAW_RAD_S;
#else
    const float linear_limit = 0.0f;
    const float yaw_limit = 0.0f;
#endif
    const bool drive_ready = have_feedback && !feedback.wheel_fault_latched &&
                             feedback.wheel_online_mask == MC02_CHASSIS_ALL_WHEELS_MASK &&
                             isfinite(linear_limit) && linear_limit > 0.0f &&
                             isfinite(yaw_limit) && yaw_limit > 0.0f;
    const bool drive_enabled = OperatorUpdate(&operator_state, &input, drive_ready);
    Chassis_Ctrl_Cmd_s command = {
        .chassis_mode = CHASSIS_ZERO_FORCE,
        .wheel_fault_clear = OperatorNeutralStop(&input),
    };
    if (drive_enabled)
    {
        const OperatorMotion_s velocity = OperatorLimitMotion(axis, linear_limit, yaw_limit);
        command.vx = velocity.forward;
        command.vy = velocity.left;
        command.wz = velocity.yaw;
        command.chassis_mode = CHASSIS_NO_FOLLOW;
        command.drive_enabled = 1;
    }
    PubPushMessage(chassis_cmd_pub, &command);
    mc02_operator_debug = (OperatorDebug_s){
        .epoch = input.epoch,
        .online = input.online,
        .mode = input.mode,
        .neutral = input.neutral,
        .stop_selected = input.stop_selected,
        .run_selected = input.run_selected,
        .drive_ready = drive_ready,
        .drive_enabled = drive_enabled,
        .wheel_online_mask = feedback.wheel_online_mask,
        .wheel_fault_latched = feedback.wheel_fault_latched,
    };
}
