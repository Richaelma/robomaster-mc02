/**
 * @file communication_config.h
 * @brief 人工输入来源、协议版本、USART10波特率和通信期限。
 * @details
 * 用户按设备/赛季选择VTM或DBUS及裁判布局；USART10初始化直接引用波特率宏。
 * 来源和期限影响手操底盘使能，USB间隔只影响遥测，未授权NUC驱动执行器。
 * 修改波特率须同步核对设备及Core/Src/usart.c；所有修改均需重新编译。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#ifndef COMMUNICATION_CONFIG_H
#define COMMUNICATION_CONFIG_H

// Explicit protocol layout. RMUC 2027 V1.0.0, released 2026-10-29.
#define MC02_REFEREE_PROTOCOL_2027_V1 20270100u // RMUC 2027 V1.0.0布局枚举，协议发布时间2026-10-29。
#ifndef MC02_REFEREE_PROTOCOL_VERSION
#define MC02_REFEREE_PROTOCOL_VERSION MC02_REFEREE_PROTOCOL_2027_V1 // 当前显式裁判布局；切换赛季必须同步业务解析与长度。
#endif
#if MC02_REFEREE_PROTOCOL_VERSION != MC02_REFEREE_PROTOCOL_2027_V1
#error "This firmware implements the RMUC 2027 V1.0.0 payload layout"
#endif

#ifndef MC02_OPERATOR_USE_VTM
#define MC02_OPERATOR_USE_VTM 1 // 1选USART10 VTM，0选UART5 DBUS；运行期不自动切换。
#endif
#ifndef MC02_OPERATOR_BAUD_RATE
#define MC02_OPERATOR_BAUD_RATE 921600u // USART10初始化波特率bit/s，Core/Src/usart.c直接引用；不改变UART5 DBUS。
#endif
#ifndef MC02_OPERATOR_TIMEOUT_MS
#define MC02_OPERATOR_TIMEOUT_MS 100u // 人工输入有效期限ms，到期回到停止/回中确认。
#endif
#define MC02_OPERATOR_NEUTRAL_DEADBAND 30 // VTM/DBUS摇杆原始计数的回中死区，不是速度或角度。
#define MC02_REFEREE_TIMEOUT_MS 1500u // 裁判链路和业务数据时效ms，超时不代表收到的旧值仍有效。
#define MC02_VISION_USB_INTERVAL_MS 10u // SeaSky姿态最小提交间隔ms，USB忙时允许跳过。
#define MC02_VISION_SAMPLE_TIMEOUT_MS 20u // 待发姿态最大年龄ms，过期样本不发送。
#define MC02_DIAGNOSTIC_USB_INTERVAL_MS 1000u // 诊断帧间隔ms，到期优先占用一个遥测时隙。

#endif
