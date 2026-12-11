/**
 * @file robot_def.h
 * @author NeoZeng neozng1@hnu.edu.cn
 * @author Even
 * @version 0.1
 * @date 2022-12-02
 *
 * @copyright Copyright (c) HNU YueLu EC 2022 all rights reserved
 *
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
    float vx; // 前向，mm/s
    float vy; // 左向，mm/s
    float wz; // 俯视逆时针，rad/s
    chassis_mode_e chassis_mode;
    uint8_t drive_enabled;
    uint8_t wheel_fault_clear; // 在线手操明确选择停止且输入回中
} Chassis_Ctrl_Cmd_s;

typedef struct
{
    uint8_t wheel_online_mask; // 位 0..3 对应 LF/RF/LB/RB
    uint8_t wheel_fault_latched;
} Chassis_Upload_Data_s;

#endif // ROBOT_DEF_H
