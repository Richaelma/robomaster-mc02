/**
 * @file board_config.h
 * @brief 冻结的MC02总线与外设句柄分配。
 * @details
 * 管理四轮、摩擦轮、MG、云台、裁判及人工输入的接口，不管理电机标定。
 * 接口来自已确认的整车方案，修改前核对原理图和线束，不因业务需要随意换口。
 * 句柄只选择外设；实际输出还受motor_config.h确认门和显式命令控制。修改后重新编译。
 * Yaw与Pitch分属CAN3/CAN2，不再共用同一云台CAN句柄。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-15
 */
#pragma once

// 已确认的单 MC02 资源。CAN2/CAN3主动输出需配置确认与显式命令。
#define MC02_CHASSIS_CAN_HANDLE (&hcan1) // CAN1四轮P630；冻结资源，勿改为其他总线。
#define MC02_FRICTION_CAN_HANDLE (&hcan2) // CAN2左右直驱M3508/P630；与Pitch共享总线。
#define MC02_PITCH_CAN_HANDLE (&hcan2) // CAN2 Pitch J4310-2EC，ESC_ID 0x01。
#define MC02_YAW_CAN_HANDLE (&hcan3) // CAN3 Yaw J4310-2EC，ESC_ID 0x02。
#define MC02_MG_CAN_HANDLE (&hcan3) // CAN3单个MG4005E-i10双编码器CAN版。
#define MC02_REFEREE_UART (&huart1) // USART1裁判接收；波特率/帧格式由Cube配置。
#define MC02_VTM_UART (&huart10) // USART10图传人工输入，构建时与DBUS二选一。
#define MC02_DBUS_UART (&huart5) // UART5 DBUS人工输入，使用对应接收机帧格式。
// RS485 两路均为通用备用，当前不绑定电机。
// USB CDC：NUC；SPI：板载 BMI088；SWD：DAPLink / Ozone。
