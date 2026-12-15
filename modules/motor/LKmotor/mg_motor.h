/**
 * @file mg_motor.h
 * @brief MG4005E-i10 双编码器 CAN 电机驱动接口与配置。
 * @details
 * 电机内部自带电流/速度/位置闭环，MCU 只做输出轴目标换算、任务调度、反馈读取和联锁。
 * 应用坐标为输出轴 rad、rad/s；方向/减速比/零点由本车台架确认后写在 config/motor_config.h。
 * 总线句柄由配置指定（实车 CAN3），诊断和反馈发布按句柄映射物理总线，不硬编码CAN2。
 * 只读诊断（output_enabled=false 或运动参数未填完整）只发查询帧，不发送 0x88/0x80/0x81/A2/A4。
 * 位置反馈来自 0x92 电机侧多圈角除以减速比，不代表独立的减速机辅助编码器实时读数。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-15
 */
#ifndef MG_MOTOR_H
#define MG_MOTOR_H

#include "bsp_can.h"
#include "lk_feedback.h"
#include "motor_manager.h"

typedef struct
{
    FDCAN_HandleTypeDef *can_handle; // 配置绑定的CAN2/CAN3句柄；实车MG绑定CAN3 (&hfdcan3)。
    uint16_t device_id;              // 节点 ID；V2.36 为 1..32，V2.40 为 1..63，0 未配置。
    uint16_t feedback_id;            // 0 表示默认 0x140+ID；V2.40 的 0x180+ID 需显式填写。
    uint16_t protocol_version;       // 0 未配置；必须显式填 236 或 240，禁止按回包猜测。
    bool output_enabled;             // 是否允许参数齐全后输出运动帧；false 时只读轮询。
    int8_t direction;                // 输出轴正方向到协议电机正方向：+1/-1，0 未配置。
    float reduction_ratio;           // 电机侧角/输出轴角，R，须按实物确认。
    float current_a_per_lsb;         // Iq 原始 LSB 到安培比例，来自实机参数 0x00A4 或对应文档。
    float current_limit_a;           // 0xA2 逐帧电流/扭矩限制，安培。
    float max_output_speed_rad_s;    // 输出轴速度绝对上限 rad/s。
    float output_zero_rad;           // 输出轴机械零点 rad（已在方向/R 换算后的坐标中）。
    float min_output_position_rad;   // 位置模式相对机械零点下限 rad；须小于上限才允许 A4。
    float max_output_position_rad;   // 位置模式相对机械零点上限 rad。
    uint32_t control_period_ms;      // MGTask 发送分频周期 ms。
    uint32_t feedback_timeout_ms;    // 关键反馈新鲜度及启动确认期限 ms。
    uint32_t command_timeout_ms;     // 上层速度/位置目标刷新期限 ms。
} MGConfig;

/* STOPPED：0x81 普通停止；SPEED/POSITION：显式运动目标；DISABLED：显式 0x80 关闭。 */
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
    uint32_t raw_value; // 按类型码解释；F32 保留 IEEE-754 位型。
} MGParameterReply;

typedef struct
{
    bool configured;  // 输出参数完整且允许输出；只读模式下为 false。
    bool read_only;   // 当前只发查询帧（output_enabled=false 或参数不完整）。
    bool online;      // 0x9A 与 0x9C/控制回复均在期限内收到。
    bool enabled;     // 0x9A 真实设备 ON 状态；普通 0x81 停止后仍可能为真。
    bool stop_pending; // 0x81/0x80 等待真实回包确认。
    MGControlMode mode;
    uint32_t faults;  // 本地锁存；仅在停止状态且设备在线无故障时由 MGClearFault 清除。
    uint32_t tx_frames;
    uint32_t tx_errors;
    uint32_t rx_frames;
    uint32_t last_tx_ms;
    uint32_t last_rx_ms;
    float target_speed_rad_s;    // 当前速度目标（输出轴 rad/s），便于 Ozone 观察。
    float target_position_rad;   // 当前位置目标（输出轴 rad），便于 Ozone 观察。
    MotorFeedback feedback;      // 输出轴 rad/rad_s；位置由 0x92/R 推导。
    LKMGFeedback raw;            // 各反馈类别原始字段与时间戳。
    MGParameterReply parameter;  // 最近一次 V2.40 只读参数回复。
    uint8_t last_tx[8];          // 最近一次发送帧，便于 Ozone/逻辑分析仪核对。
    uint8_t last_rx[8];          // 最近一次接收帧。
} MGStatus;

/* 初始化只登记配置总线接收，不发送任何帧。返回登记是否成功；输出许可另看 configured。 */
bool MGInit(const MGConfig *config);
/* 显式请求 0x88 开启并等待真实 0x9A ON；不改变运动目标。 */
bool MGEnable(uint32_t now_ms);
/* 速度/位置目标为输出轴坐标；成功后周期调用会刷新命令期限。 */
bool MGSetSpeed(float output_rad_s, uint32_t now_ms);
bool MGSetPosition(float output_rad, uint32_t now_ms);
void MGStop(void);    // 0x81 零扭矩停止，保留设备角度参考。
void MGDisable(void); // 显式 0x80 关闭；旧固件可能清除圈数，不作为普通停止。
bool MGClearFault(void); // 仅清本地锁存，不发送 0x9B 或修改设备参数。
void MGTask(uint32_t now_ms, bool output_allowed);
MGStatus MGReadStatus(uint32_t now_ms);

/* V2.40 停止/只读状态白名单只读参数查询；不写参数、不保存 Flash、不校准。 */
bool MGReadParameter(uint16_t parameter_id);

#endif
