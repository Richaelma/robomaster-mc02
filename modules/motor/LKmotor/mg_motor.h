/**
 * @file mg_motor.h
 * @brief MG输出轴速度/位置接口、配置和设备状态。
 * @details
 * 应用使用输出轴rad/rad/s，方向/减速比由实机确认，参数为编译期值。
 * A4需额外确认内部限流；enabled为设备真实ON，stop_pending为待确认停止，不是机械刹停保证。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#ifndef MG_MOTOR_H
#define MG_MOTOR_H

#include "lk_feedback.h"
#include "motor_manager.h"

typedef struct
{
    FDCAN_HandleTypeDef *can_handle; // 冻结为CAN2。
    uint16_t device_id; // 节点ID；V236 1..32、V240 1..63。
    uint16_t feedback_id; // 按实际AckID配置，为0x140+ID或V240的0x180+ID。
    uint16_t protocol_version; // 0未配置、236或240；不自动推断。
    bool output_enabled; // 仅只收注册时为假；为真仍需全部数值有效。
    int8_t direction; // 应用输出轴正方向到协议电机方向，+1/-1，0未配置。
    float reduction_ratio; // 电机侧角/输出轴角之比，按型号及固件核实。
    float current_a_per_lsb; // Iq反馈/指令比例A/LSB，不套用其他硬件版本值。
    float current_limit_a; // A2逐帧电流限制A。
    float max_output_speed_rad_s; // 输出轴速度绝对上限rad/s。
    float output_zero_rad; // 方向/R换算后的输出轴机械零点rad。
    bool position_limits_confirmed; // 92角度适用性、零点及行程已确认。
    bool position_control_confirmed; // A4内部限流等已确认，位置模式没有逐帧电流限制。
    float min_output_position_rad; // 相对机械零点的输出轴下限rad。
    float max_output_position_rad; // 相对机械零点的输出轴上限rad。
    uint32_t control_period_ms; // Motor任务内发送分频ms。
    uint32_t feedback_timeout_ms; // 各关键反馈的新鲜度和启动等待期限ms。
    uint32_t command_timeout_ms; // 上层参考更新期限ms。
} MGConfig;

/* STOPPED普通81停止，SPEED/ POSITION为显式目标，DISABLED是显式80关闭。 */
typedef enum { MG_STOPPED, MG_SPEED, MG_POSITION, MG_DISABLED } MGControlMode;

enum
{
    MG_FAULT_FEEDBACK = 1u << 0,
    MG_FAULT_MOTOR = 1u << 1,
    MG_FAULT_BUS = 1u << 2,
    MG_FAULT_COMMAND = 1u << 3,
    MG_FAULT_SAFETY = 1u << 4,
};

typedef struct
{
    uint32_t frames;
    uint32_t timestamp_ms;
    uint16_t id;
    uint8_t type;
    uint8_t status;
    uint32_t raw_value; // 参数原始位型；F32不作整数数值转换。
} MGParameterReply;

typedef struct
{
    bool configured; // 完整输出参数有效，不等于MGInit仅登记成功。
    bool online;
    bool enabled; // 9A设备真实ON状态，81停止后仍可能为真。
    bool stop_pending; // 81/80仍待真实确认，失败会重试。
    MGControlMode mode;
    uint32_t faults; // 本地锁存，只由停止状态的MGClearFault显式清除。
    uint32_t tx_frames;
    uint32_t tx_errors;
    uint32_t parameter_timeouts;
    MotorFeedback feedback; // 输出轴rad/rad/s，角度由92/R推导，不是独立辅编码器。
    LKMGFeedback raw;
    MGParameterReply parameter;
} MGStatus;

// CAN2单实例；初始化只登记接收，不发帧；返回登记成功，输出许可另看configured。
bool MGInit(const MGConfig *config);
bool MGSetSpeed(float output_rad_s, uint32_t now_ms);
bool MGSetPosition(float output_rad, uint32_t now_ms);
void MGStop(void); // 0x81普通停止，保留设备角度参考。
void MGDisable(void); // 显式0x80关闭，旧固件可能清圈数。
bool MGClearFault(void); // 仅清本地锁存，不发0x9B或修改电机参数。
void MGTask(uint32_t now_ms, bool output_allowed);
MGStatus MGReadStatus(uint32_t now_ms);

// V2.40停止状态白名单只读请求，不写参数。
// 支持008C内部maxTorque、采样比例、编码器配置和产品版本等已核实字段；未公开枚举保留原值。
bool MGReadParameter(uint16_t parameter_id);

#endif
