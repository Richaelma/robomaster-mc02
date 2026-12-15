/**
 * @file dmmotor.h
 * @brief J4310协议配置、MIT参考和原子状态快照接口。
 * @details
 * 协议PMAX/VMAX/TMAX须实机读回，torque_limit_nm只是前馈限制；内置PD总输出仍依赖电机内部限制。
 * Gimbal当前令MIT kp/kd=0，由MCU串级PID输出扭矩，不重复计算内部减速。
 * 每个实例按配置句柄绑定物理CAN总线，诊断与反馈发布使用同一总线索引。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-15
 */
#ifndef DMMOTOR_H
#define DMMOTOR_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_can.h"
#include "dm_feedback.h"

enum { DM_MOTOR_CNT = 2 };

typedef struct
{
    FDCAN_HandleTypeDef *can_handle; // 按轴绑定物理总线：Yaw=CAN3，Pitch=CAN2；CAN1与未知句柄拒绝。
    uint16_t device_id; // 实机ESC_ID，控制帧标准ID；两轴低8位不能冲突。
    uint16_t master_id; // 实机MST_ID，反馈标准ID，两轴必须唯一。
    float position_limit_rad; // 实机PMAX对称协议范围rad，电机输出轴坐标。
    float velocity_limit_rad_s; // 实机VMAX对称协议范围rad/s。
    float torque_scale_nm; // 实机TMAX协议范围N·m，非应用允许扭矩。
    float torque_limit_nm; // MIT前馈允许扭矩N·m；内置PD额外输出依赖电机内部限流。
    uint32_t feedback_timeout_ms; // 运行反馈/首次启动等待期限ms。
    uint32_t command_timeout_ms; // 显式目标更新期限ms。
    uint32_t control_period_ms; // Motor任务内本轴最短发送周期ms。
    // 确认位涵盖本机固件、MIT模式、量程与内部电流/扭矩限制。
    bool protocol_confirmed; // 本机固件、MIT模式、量程及内部限制已人工核对。
} DMMotorConfig;

typedef struct
{
    float position_rad; // MIT电机输出轴位置rad，Gimbal纯扭矩模式令kp=0。
    float velocity_rad_s; // MIT电机输出轴速度rad/s，Gimbal令kd=0。
    float kp; // 电机内部位置增益，协议范围0..500；非MCU角度PID参数。
    float kd; // 电机内部阻尼增益，协议范围0..5；非MCU速度PID参数。
    float torque_nm; // MIT输出轴扭矩前馈N·m，驱动按允许上限约束。
} DMMITCommand;

/* STOPPED停止请求；STARTING等待FC后真实使能反馈；RUNNING允许MIT。 */
typedef enum { DM_MOTOR_STOPPED, DM_MOTOR_STARTING, DM_MOTOR_RUNNING } DMMotorState;

enum
{
    DM_FAULT_FEEDBACK_TIMEOUT = 1u << 0,
    DM_FAULT_COMMAND_TIMEOUT = 1u << 1,
    DM_FAULT_CAN_TX = 1u << 2,
    DM_FAULT_BUS_OFF = 1u << 3,
    DM_FAULT_DEVICE = 1u << 4,
    DM_FAULT_SAFETY = 1u << 5,
    DM_FAULT_COMMAND = 1u << 6,
};

typedef struct
{
    DmFeedback feedback;
    DMMotorState state;
    uint32_t faults; // 驱动本地锁存位，不等同设备status。
    uint32_t timestamp_ms;
    uint32_t frames;
    uint32_t rx_ambiguous;
    uint32_t tx_failures;
    uint8_t raw[8];
    bool online; // 收到本轴新鲜候选反馈，不能代替使能状态。
} DMMotorStatus;

typedef struct DMMotorInstance DMMotorInstance;

// 仅登记不发帧；物理配置未确认/无效返回NULL，不得视为电机已开启。
DMMotorInstance *DMMotorInit(const DMMotorConfig *config);
// 显式启动/更新；故障后须停止、满足条件清本地锁存，再提交新目标。
bool DMMotorSetMITCommand(DMMotorInstance *motor, const DMMITCommand *command);
void DMMotorStop(DMMotorInstance *motor);
// 仅在停止条件下清本地锁存，不发送电机清错帧。
bool DMMotorClearFault(DMMotorInstance *motor);
DMMotorStatus DMMotorReadStatus(const DMMotorInstance *motor);
// 现有1 ms Motor任务调用，各轴按配置周期发送，不创建每电机任务。
void DMMotorControl(void);
void DMMotorEmergencyStop(void);

#endif
