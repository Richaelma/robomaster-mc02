#pragma once

// 已确认的单 MC02 资源。CAN2/CAN3主动输出需配置确认与显式命令。
#define MC02_CHASSIS_CAN_HANDLE (&hcan1) // CAN1：四轮 M3508 + P630
#define MC02_FRICTION_CAN_HANDLE (&hcan2) // CAN2：两个无减速箱 M3508 + P630
#define MC02_MG_CAN_HANDLE (&hcan2) // CAN2：MG4005E-i10 V3 CAN 版
#define MC02_GIMBAL_CAN_HANDLE (&hcan3) // CAN3：Yaw / Pitch，J4310-2EC
#define MC02_REFEREE_UART (&huart1)
#define MC02_VTM_UART (&huart10)
#define MC02_DBUS_UART (&huart5)
// RS485 两路均为通用备用，当前不绑定电机。
// USB CDC：NUC；SPI：板载 BMI088；SWD：DAPLink / Ozone。
