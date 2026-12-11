<!-- @file COMMUNICATION_PROTOCOLS.md；本项目文档。
Copyright (c) 2026 Richaelma.
@last_modified_by Richaelma
@last_modified 2026-12-12
适用现有仓库许可；文内引用和第三方声明保持各自归属。 -->
# 通信接口

冻结接口由 `config/board_config.h` 指定，协议选择、波特率和超时集中在 `config/communication_config.h`。UART5 DBUS 与 USART10 VTM 使用构建时显式选择，默认 VTM。输入源的改变需重新构建。人工输入在超时、帧损坏或 UART 错误后回到停车与回中确认流程。

## 裁判系统

USART1 为 115200 baud、8N1，Receive-to-Idle DMA 接收。`referee_stream.c` 保留跨 DMA 块的半包，连续提取粘包，校验帧头 CRC8 和整帧 CRC16。坏 CRC、超长载荷、UART 错误与长时间中断后重同步。

固件显式选择 **RMUC 2027 V1.0.0，2026-10-29 发布**。`referee_data.c` 根据字节偏移解析，应用通过 `RefereeReadData()` 读取一致快照，各业务数据分别记录接收时间。`status_valid`、`power_valid` 在读取时根据 `MC02_REFEREE_TIMEOUT_MS` 判断。有效但不支持的命令仍更新链路诊断，业务字段只更新匹配版本、长度和数值的帧。[官方资料入口](https://bbs.robomaster.com/wiki/20204847/1969151)

| 命令 | 长度 | 已接入字段 |
| --- | ---: | --- |
| `0x0201` | 17 B | 机器人 ID、等级、血量、冷却值、热量上限、底盘功率上限 W、初速度上限 m/s、电源输出位 |
| `0x0202` | 14 B | 缓冲能量 J、17 mm 与 42 mm 热量 |

2027 协议将 `0x0202` 的字节 0–7 定义为保留位。该版本从 `0x0201` 读取底盘功率上限，从 `0x0202` 读取缓冲能量。实时电压、电流和实时底盘功率需另有有效测量来源。旧裁判 UI 和旧载荷结构留在参考构建中，当前运行路径使用 `referee_data.h`。

本地原始依据为 `D:/RoboMaster/裁判系统/RoboMaster 2027 机甲大师高校系列赛通信协议 V1.0.0（20261029）.pdf` 第 14–15 页，SHA-256 为 `109a5e2a82afd3f253a5ac15aef7bb5e0aa354c6b41e3a6ceca7fed889e619e1`。字段表已提取并渲染核对。

## USB CDC 姿态

NUC 通过 Type-C USB CDC 接收。保留原有 22 B SeaSky `0x0002` 帧，头为 `A5 0E 00 AE`，命令小端 `02 00`，标志小端 `01 1E`，随后是 yaw、pitch、roll 三个 float32，单位为度，最后为 CRC16。字节序为小端，CRC8 为非反射 `0x31`、初值 0，CRC16 为反射 `0xA001`、初值 `0xFFFF`。它与裁判链路的 CRC 算法各自遵守其协议。

`VisionSetAltitude()` 在INS任务提交当前测量坐标的姿态（安装未确认时为传感器诊断，确认后为云台刚体坐标），遥测任务调用 `VisionSend()`。两者通过短临界区复制完整样本。样本超过 20 ms、无效、USB 未枚举或 USB 发送忙时跳过。INS 失效会清除待发样本。安装方向及零偏确认在独立诊断有效位中报告。原帧沿用现有解算器的欧拉角字段约定，视觉组仍需进行相机外参和安装轴向标定。

USB 提交共用静态缓冲，IN 传输结束前保持字节稳定。断线时跳过发送，重新枚举后下一周期恢复尝试。`MasterMachineReadUsbDiagnostics()` 返回连接状态、成功提交帧数、繁忙跳过、断线跳过、提交错误、无效及过期姿态计数。`mc02_usb_rx_bytes`、`mc02_usb_rx_packets`、`mc02_usb_enumerations`、`mc02_usb_deinitializations` 可直接在 Ozone 观察。USB OUT 持续重装接收缓冲并统计数据量。

## USB 诊断 v1

诊断使用独立的 `MC02` 帧标识与显式版本，固定为 42 B。它可以与 SeaSky 帧混合出现在同一字节流中。收端按标识、长度和 CRC 分帧。诊断按 1 s 周期优先占用当次遥测发送机会，其余 10 ms 周期发送姿态。实际频率、USB 忙时丢帧数量需在目标板测量。

| 偏移 | 类型 | 含义 |
| --- | --- | --- |
| 0 | 4 B | ASCII `MC02` |
| 4 | u8 | 协议版本 1 |
| 5 | u8 | 消息类型 1，诊断 |
| 6 | u16 LE | 载荷长度 32 |
| 8 | u32 LE | MC02 生成快照时的毫秒时间戳 |
| 12 | u32 LE | 序号 |
| 16 | u32 LE | 数据有效位 |
| 20 | u32 LE | 本地故障位 |
| 24 | u32 LE | CAN 错误累计值 |
| 28 | u32 LE | UART 错误累计值 |
| 32 | u32 LE | IMU 错误累计值 |
| 36 | u32 LE | USB 跳过及错误累计值 |
| 40 | u16 LE | 对字节 0–39 的 SeaSky CRC16 |

有效位 0 为 INS 样本有效，1 为底盘参数确认，2 为人工输入在线，3 为裁判在线，4 为 IMU 安装方向确认。时间戳和计数按 uint32 回绕。诊断帧采样时间与旧姿态帧接收时间分别处理。

## PC 虚拟 MC02

`tools/virtual_mc02.py` 使用 Python 标准库生成合成姿态、诊断帧，读取与重放二进制记录，并检查半包、混包和 CRC。默认输出二进制到标准输出，命令行支持记录文件、单客户端 TCP 与串口。串口模式使用已有上位机工作流的可选 `pyserial`。

```powershell
python tools/virtual_mc02.py simulate --frames 1000 --output simulated.bin
python tools/virtual_mc02.py inspect simulated.bin
python tools/virtual_mc02.py replay simulated.bin --output replayed.bin
python tools/virtual_mc02.py simulate --tcp 127.0.0.1:5000 --realtime
python tools/virtual_mc02.py replay simulated.bin --serial COM12 --realtime
```

NUC 串口入口可连接虚拟串口对的另一端，TCP 入口需客户端使用 socket 收字节。模拟值只存在于 PC 工具与测试中。`tests/test_protocol_virtual_mc02.py` 将 Python 生成帧与固件 C 序列化结果、既有 SeaSky 记录逐字节比较，并执行 205 帧模拟和重放。此工具提供接口联调数据。

测试覆盖链路解析、版本与长度拒绝、分粘包、CRC 损坏、过期数据、UART 错误后的重同步、USB 繁忙及重新枚举路径。真实图传、DBUS、电源管理模块和 NUC USB 枚举时序仍需台架联调。

## MG4005E-i10 CAN：当前路径与旧被动兼容

当前整车主动路径使用 `MGInit → MGTask`，明确选择V236/V240并按真实AckID接收；只收配置使用 `MGInit(output_enabled=false)`。A2/A4、88/81、版本差异、电流比例和输出轴换算以 [MOTOR_CONTROL_CHAIN](MOTOR_CONTROL_CHAIN.md) 与 [MG_PROTOCOL_RESEARCH](MG_PROTOCOL_RESEARCH.md) 为准。MG独立两个物理编码器的CAN读回映射仍未确认。

以下表格仅记录旧 `LKMGFeedbackRegister/Decode` 的显式V236被动兼容接口和对应测试，不是V240或当前主动驱动的通用参数表。其66/4096电流比例不能代替新驱动的实机 `current_a_per_lsb`；旧确认位也不证明独立双路编码器映射。

CAN2 的 `LKMGFeedbackRegister()` 仅登记接收过滤器。当前驱动接受 `0x9A`、`0x9C`、`0x90`、`0x92`、`0x94` 的 8 B 候选应答，并分别记录原始数据与接收时间。查询与应答共用 CAN ID，只有命令字、其他字节全零的帧记为歧义帧。对应字段计数和时间戳保持在最后一次可信候选数据上。

| 命令 | 已实现解析 | SI 数据有效条件 |
| --- | --- | --- |
| `0x9A` | 温度、电压、电流、状态、故障位 | 母线电流按 0.01 A/LSB 转换，温度与故障位有效 |
| `0x9C` | 温度、转矩电流、速度、单个编码器字段 | 转矩电流按 66/4096 A/LSB，速度从 deg/s 转为 rad/s |
| `0x90` | DATA2/4/6 的小端 uint16 编码位置、原始值、零偏 | 实物核实字段与输出编码器对应关系后，配置 `MC02_MG_OUTPUT_ENCODER_CONFIRMED` 和 `MC02_MG_ENCODER_COUNTS` |
| `0x92` | DATA1–7 的有符号 56 bit 多圈电机角度，按位 55 符号扩展至 int64 | `MC02_MG_ANGLE_FEEDBACK_CONFIRMED=1` 后按 0.01 度/LSB 转为 rad |
| `0x94` | DATA4–7 的小端 uint32 单圈电机角度 | 使用同一角度反馈确认开关，0.01 度/LSB 转为 rad |

`0x92/0x94` 的 SI 字段保留协议的电机角度定义和顺时针正方向。实际输出轴的减速比、方向与机械零位需在应用配置中明确。`0x9C` 的编码器字段仅保留原始值。每次统一反馈只为当前帧携带的字段设置有效位，其他字段的数据来源可由原始命令字辨认。

本地 `20260326142653f.pdf` 为瓴控 CAN V2.36，页 16 与 18 已渲染核对，SHA-256 为 `1b6a31ab4a26a0073de4abfc6b113dd8a321220e73287200a3c7d932eb7d73b6`。该通用协议只有单个编码器字段的说明，独立的 18 bit 电机端和 14 bit 输出端读回映射仍需对应固件资料或被动实测确认。`dual_encoder_valid` 默认保持 false。该目录的 `20260609135514f.pdf` 适用于 MS40–MS120，MG 适配依据使用前述 CAN 文档。早期平台阶段官网HTTPS查询失败；本轮已通过HTTP核对V2.40及型号资料，详见MG协议研究记录。[原厂下载入口](https://www.lkmotor.cn/Download.aspx?ClassID=21)

`tests/test_lk_feedback.c` 验证新旧报文、负多圈角度、56 bit 极值、零载荷歧义帧、统一反馈发布、隔离状态和过期数据。默认构建与 `tests/fixtures/mg_feedback_profile.h` 的合成转换配置分别执行，实际硬件配置保持待确认值。
