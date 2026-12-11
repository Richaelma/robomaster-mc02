/**
 * @file shoot.h
 * @brief 发射机构命令、独立启停掩码与状态接口。
 * @details
 * 命令是MCU内部数据，不是线协议；实际参考须来源于已确认的上层策略并周期刷新。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#ifndef SHOOT_H
#define SHOOT_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { SHOOT_OFF = 0, SHOOT_ON } shoot_mode_e;
typedef enum { FRICTION_OFF = 0, FRICTION_ON } friction_mode_e;
typedef enum { LID_OPEN = 0, LID_CLOSE } lid_mode_e; // Retained for the reference referee UI.
/* 拨弹停止、输出轴速度rad/s、相对机械零点位置rad；不含单发/连发策略。 */
typedef enum { LOAD_STOP = 0, LOAD_SPEED, LOAD_POSITION } loader_mode_e;

typedef struct
{
    shoot_mode_e shoot_mode;
    uint8_t friction_enable_mask; // bit0左/bit1右，各自独立启停。
    float friction_rpm[2]; // M3508转子RPM，按配置的机构正方向。
    loader_mode_e loader_mode;
    float loader_speed_rad_s; // MG输出轴有符号rad/s。
    float loader_position_rad; // 相对配置机械零点的MG输出轴位置rad。
    bool clear_fault; // 仅在SHOOT_OFF接受，清本地锁存，不写电机寄存器。
} Shoot_Ctrl_Cmd_s;

enum
{
    SHOOT_FAULT_LEFT = 1u << 0,
    SHOOT_FAULT_RIGHT = 1u << 1,
    SHOOT_FAULT_LOADER = 1u << 2,
    SHOOT_FAULT_COMMAND = 1u << 3,
    SHOOT_FAULT_SYSTEM = 1u << 4,
};

typedef struct
{
    uint8_t isolated;
    uint8_t configured_mask; // bit0左/bit1右/bit2拨弹，完整主动配置掩码。
    uint8_t motors_online_mask;
    uint8_t enabled_mask; // 当前应用控制请求，bit0左/bit1右/bit2拨弹。
    uint32_t faults;
    uint32_t timestamp_ms;
    float friction_rpm[2];
    float loader_position_rad;
    float loader_speed_rad_s;
    bool loader_position_valid;
    bool loader_enabled; // 真实9A ON状态；普通81停止后仍可能为真。
    loader_mode_e loader_mode;
} Shoot_Upload_Data_s;

void ShootInit(void);
void ShootSetCommand(const Shoot_Ctrl_Cmd_s *command);
void ShootStop(void);
void ShootTask(void);
/* 返回Robot任务保存的只读状态地址；跨任务读取须自行保护一致性，不写入。 */
const Shoot_Upload_Data_s *ShootReadFeedback(void);

#endif
