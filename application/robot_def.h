/**
 * @file robot_def.h
 * @author NeoZeng neozng1@hnu.edu.cn
 * @author Even
 * @version 0.1
 * @date 2022-12-02
 *
 * @copyright Copyright (c) HNU YueLu EC 2022 all rights reserved
 *
  * @brief 整车集中配置入口及底盘应用消息类型。
 * @details
 * 车体x向前/y向左，平移mm/s、逆时针角速度rad/s。
 * Chassis命令按值经MessageCenter传递；不把该结构当作USB/CAN线格式。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include <stdint.h>

// 冻结接口与实物标定参数集中在 config/。
#include "../config/board_config.h"
#include "../config/motor_config.h"
#include "../config/robot_config.h"
#include "../config/communication_config.h"

typedef enum
{
    CHASSIS_ZERO_FORCE = 0,
    CHASSIS_NO_FOLLOW,
} chassis_mode_e;

// Message Center 在同一 MCU 上传递车体坐标下的命令。
typedef struct
{
    float vx; // 车体向前速度mm/s，当前为人工目标。
    float vy; // 车体向左速度mm/s。
    float wz; // 俯视逆时针角速度rad/s，不使用云台IMU航向。
    chassis_mode_e chassis_mode; // ZERO_FORCE停止，NO_FOLLOW按车体速度手操。
    uint8_t drive_enabled; // 人工已完成停止回中与运行确认；驱动仍须通过安全联锁。
    uint8_t wheel_fault_clear; // 在线手操明确选择停止且输入回中
} Chassis_Ctrl_Cmd_s;

typedef struct
{
    uint8_t wheel_online_mask; // 位 0..3 对应 LF/RF/LB/RB
    uint8_t wheel_fault_latched;
} Chassis_Upload_Data_s;

#endif // ROBOT_DEF_H
