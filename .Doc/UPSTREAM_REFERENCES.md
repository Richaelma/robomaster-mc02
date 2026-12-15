<!-- @file UPSTREAM_REFERENCES.md；本项目文档。
Copyright (c) 2026 Richaelma.
@last_modified_by Richaelma
@last_modified 2026-12-15
适用现有仓库许可；文内引用和第三方声明保持各自归属。 -->
# 上游与协议依据

记录时间为 2026-12-12。本次以 `review/hardware-adaptation` 的 `4e6ee39` 为工程基线，增量修改既有跃鹿代码。固定提交来自本地 Git 对象或远端 `git ls-remote`，原始代表文件通过本地读取及固定提交 `git show` 核对。参考仓库的临时克隆位于系统临时目录，原始 `D:/RoboMaster` 资料保持原样。

## 战队框架

| 来源与固定提交 | 实际阅读的代表文件 | 许可证 | 本工程采用决策与修改 |
| --- | --- | --- | --- |
| HNU YueLu `basic_framework_mc02`，`14ea0f490ba984015f775c39da75887b6cfe446c` | `bsp/can/bsp_can.c`、`modules/algorithm/controller.c`、`kalman_filter.c`、`QuaternionEKF.c`，根 `LICENSE` | MIT，Copyright 2024 LitzJ；源文件保留跃鹿、Wang Hongxi 等作者声明 | 继续使用既有 BSP/module/application 接口。CAN 注册改静态存储与有界错误返回，增加总线诊断。PID、EKF 和 INS 在既有代码上修正周期、数值有效性与初始化资源管理。[固定版本](https://github.com/HNUYueLuRM/basic_framework_MC02/tree/14ea0f490ba984015f775c39da75887b6cfe446c) |
| HNU YueLu `basic_framework`，`f1d1048b7afe578b4132f182fc7afbc40c27ec81` | `modules/referee/rm_referee.c`、`crc_ref.c`，`modules/master_machine/master_process.c`、`seasky_protocol.c`，算法文件及根 `LICENSE` | MIT，Copyright 2022 NeoZng | 保留 Message Center、Daemon、SeaSky 和已有算法的 API 思路与作者信息。裁判接收沿用本工程流解析器，业务字段根据 2027 原厂协议读取。SeaSky 姿态帧保留，增加独立版本诊断帧与 USB 缓冲生命周期保护。[固定版本](https://github.com/HNUYueLuRM/basic_framework/tree/f1d1048b7afe578b4132f182fc7afbc40c27ec81) |
| Meta-Team `Meta-Embedded-NG`，`a0ebb9596b9cf5a827140eb4209af1628ea67525` | `module/referee/referee_26.c`、`referee_protocol_26.h`，根 `LICENSE` | MIT，Copyright 2025 Meta-Team | 对照同为 MC02 的外设和裁判实现。其裁判循环以接收缓冲容量限制读取，载荷为 2026 版本。本工程保留跨 DMA 块的流解析与当前轻量任务组织，业务字段明确选择 2027 版本。[固定版本](https://github.com/Meta-Team/Meta-Embedded-NG/tree/a0ebb9596b9cf5a827140eb4209af1628ea67525) |
| UIC-RoboMaster `UICRM-Embedded`，`f57b5cc1c52f611bd3474a4e59491578fc2ea80e` | `boards/drivers/src/Motor/DmMotorBase.cpp`、`boards/algorithm/src/pid.cpp`、`LICENSE.md` | 源文件声明 GPL-3.0-or-later | 核对 DM 反馈字段、明确 Enable/Disable 操作、控制器状态与输出约束。其 C++ 设备类、后台线程和 PID 作为架构对照，本工程使用现有 C 驱动和统一 Motor Task。实现中未移入该仓库源码。[固定版本](https://github.com/UIC-RoboMaster/UICRM-Embedded/tree/f57b5cc1c52f611bd3474a4e59491578fc2ea80e) |
| ZJU-HelloWorld `Wiki`，`41a9a779da98fc0d8c8870494e23d1b5ea2a475d` | `docs/开发指南/设计指南/机器人软件系统架构.md`、`docs/组件说明/机器人通用组件/设备应用/IMU设备组件.md`，根 `LICENSE` | GPL-3.0 | 核对 BSP、设备、算法、模组和任务的边界，以及传感器初始化、零偏计算与安装矩阵的区分。本工程维持原目录，独立实现必要的有效位与配置接口，继续使用已有 Quaternion EKF。[固定版本](https://github.com/ZJU-HelloWorld/Wiki/tree/41a9a779da98fc0d8c8870494e23d1b5ea2a475d) |

现有 MIT 组件继续保留原源码中的作者、版权及许可信息。GPL 项目用于阅读和协议对照，本次提交的协议适配基于原厂字段定义和现有 MIT 模块实现。新增静态状态、限幅、流解析和诊断功能按当前 MCU 与实际使用需求组织。

## MC02 与芯片资料

| 来源与版本 | 实际阅读的文件或章节 | 采用内容与许可记录 |
| --- | --- | --- |
| dmBots `DM-MC02`，`d65a3688981405dc205f628f1a026bde8cf8303e`；本地原厂 Gitee 副本为 `0ad8a919495c6da38f36b9352ca1118e490ef4c2` | GitHub `examples/CtrBoard-H7_CAN/Core/Src/fdcan.c`、`examples/CtrBoard-H7_IMU_TempCtrl/Core/Src/spi.c`；本地对应 `例程` 文件 | 核对三路 FDCAN、Message RAM 分区、SPI2 BMI088 极性与引脚。库根未见整仓库统一授权文件，ST 生成文件保留 ST 的版权和组件许可。将其作为板卡事实依据，沿用本工程 CubeMX 配置。[固定版本](https://github.com/dmBots/DM-MC02/tree/d65a3688981405dc205f628f1a026bde8cf8303e) |
| MC02 V1.0 原理图 `CtrBoard-H7_V1.0-240124.pdf` 与板卡使用说明书 V1.1 | 本地 `D:/RoboMaster/dm-mc02/2D图纸/原理图`、`说明书` 与根目录资料 | 用于冻结资源映射和受控电源默认电平，文档属于厂家资料。[原理图固定版本](https://github.com/dmBots/DM-MC02/blob/d65a3688981405dc205f628f1a026bde8cf8303e/drawings/2d/schematics/CtrBoard-H7_V1.0-240124.pdf) |
| STM32H723/733，RM0468 Rev 3 | ST 文档入口及工程 `stm32h723xx.h`、HAL FDCAN 的配置/停止/启动/中止发送实现 | 核对外设与内部 Flash 几何。现工程 STM32H7 HAL 为 V1.11.1，版本由 `stm32h7xx_hal.c` 的版本宏确认。本工程保留该版本，其组件 `LICENSE.txt` 说明缺少包级许可时适用 BSD-3-Clause。[ST 文档入口](https://www.st.com/en/microcontrollers-microprocessors/stm32h723-733/documentation.html) |
| ST AN5348，FDCAN 实现章节 | Message RAM 容量、FIFO 与过滤器分区说明 | 用于核对当前三路经典 CAN 占用。HAL 和 CubeMX 分配保留一致。[官方说明](https://www.st.com/content/st_com/en/technical-documents/an5348-introduction-to-fdcan-peripherals-for-stm32-mcus-stmicroelectronics_asset/chunk-002-topic-an5348-implementation-can-fd.html) |
| ST AN4839 Rev 2 | Cortex-M7 cache 与 DMA 一致性说明 | 核对当前 D-cache 关闭条件、DMA 可达 RAM 与启用缓存时的维护要求，记录在资源图中。[官方文档](https://www.st.com/resource/en/application_note/an4839-level-1-cache-on-stm32f7-series-and-stm32h7-series-stmicroelectronics.pdf) |
| Bosch BMI088 datasheet，Rev 1.9，January 2024，`BST-BMI088-DS000-19` | SPI 读 dummy、量程、芯片 ID、数据和温度寄存器 | 保留已有 BMI088 驱动，补有界初始化、SPI 错误传播、样本有效性与时间戳。仅按规格适配，厂家驱动源码未移入。[官方数据手册](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf) |

## 电机与通信协议

| 资料与固定版本 | 已核对的内容 | 本工程处理 |
| --- | --- | --- |
| NJUPT `630`，`9178e8fac4209e49989565b160a6c7611e0ae7bd`，`applications/app_custom_can_dji.c` | 电流命令分组、反馈 ID、8192 格角度、转子机械 RPM、20/16384 A 比例、有符号温度及故障字节 | 该源文件声明 GPL-3.0-or-later、Copyright 2024–2026 NJUPT Potential。现有 MIT DJImotor 按协议字段适配，P630 内电流环由电调负责，源码未移植。实际固件模式、ID、反馈周期和超时仍待逐台读回。[固定源文件](https://github.com/njupt-robomasters/630/blob/9178e8fac4209e49989565b160a6c7611e0ae7bd/applications/app_custom_can_dji.c) |
| 达妙 J4310-2EC V1.2 使用说明书 V1.4，2026-09-14 | 第10–19页模式、MIT控制/反馈、FC/FD、MST_ID、ESC_ID、PMAX、VMAX、TMAX | 本轮在现有DM驱动中实现固定两实例、显式启动/停止及MIT扭矩，Gimbal串级PID与INS参考接入。量程、模式和内部限制仍须本车读回，默认不输出；保留歧义计数，不自动校零或写寄存器。原厂文档版权保留在原始资料中。 |
| 达妙 J4310-2EC V1.1 使用说明书 V1.3，2026-09-14 | 同样核对反馈与参数章节 | 作为另一硬件版本对照，按实物标签选择。两版共同字段可供解析核对，参数值以本车设备为准。 |
| dmBots `damiao-document`，`5e5a6932b8f013636415174c7433b9685ba24aa2`，`调试助手使用说明书（达妙驱动控制协议）V1.4.pdf` | 原始 PDF 修订记录，V1.4 发布于 2024-03-06，说明失能/使能状态反馈与调试助手参数操作 | 用作通用驱动协议历史对照。电机具体版本优先采用上两份 J4310 文档。该仓库未见统一代码授权，本工程按厂家公开协议独立解析。[固定文档仓库](https://github.com/dmBots/damiao-document/tree/5e5a6932b8f013636415174c7433b9685ba24aa2) |
| 上海瓴控 CAN 总线通讯协议 V2.36，`20260326142653f.pdf` | 第 5–7 页 `0x9A/0x9C`；第 16 页 `0x90`；第 17–18 页 `0x92/0x94` | 被动解析分字段记录时间戳，统一反馈只置当前帧的数据有效位，56 bit 多圈值进行符号扩展。SI 角度需配置适用性确认。厂家协议资料用于字段依据，厂家示例工程源码未移植。[下载入口](https://www.lkmotor.cn/Download.aspx?ClassID=21) |
| DJI RMUC 2027 通信协议 V1.0.0，2026-10-29 | 第 14–15 页 `0x0201=17 B`、`0x0202=14 B`；CRC 与帧格式 | 明确选择该载荷版本，保留当前串口 DMA 和流解析。功率上限、缓冲能量、电源状态已接入读快照。`0x0202` 的字节 0–7 按保留位处理。[官方资料页](https://bbs.robomaster.com/wiki/20204847/1969151) |
| DJI VT03/VT13 配套 CRC 示例，既有 VTM 适配依据 | 21 B 人工操作帧校验和小端 CRC16 | 继续保留当前 VTM/DBUS 解析与回中确认，构建时选择单一输入源。官方示例用于校验既有协议，不扩大控制范围。[DJI C 示例](https://rm-static.djicdn.com/tem/17348/Example_Code_for_Data_Frame_and_Validation.c) |

以下文件哈希标识实际查阅的本地文档版本，原文件位于 `D:/RoboMaster` 资料库。

| 文件 | SHA-256 |
| --- | --- |
| `电机/DM-J4310-2EC/说明书/DM-J4310-2EC V1.2 减速电机使用说明书 V1.4 2026-09-14.pdf` | `fecb6892ffde779906533131bdb02e27035656b95aa9750e6552dee8a68aebb8` |
| `电机/DM-J4310-2EC/说明书/DM-J4310-2EC V1.1 减速电机使用说明书 V1.3 2026-09-14.pdf` | `ed7c9fc96931beef98b089d512ac5d84a660544bc3cf121be88dd37da62a15f8` |
| `电机/MG4005E/20260326142653f.pdf` | `1b6a31ab4a26a0073de4abfc6b113dd8a321220e73287200a3c7d932eb7d73b6` |
| `裁判系统/RoboMaster 2027 机甲大师高校系列赛通信协议 V1.0.0（20261029）.pdf` | `109a5e2a82afd3f253a5ac15aef7bb5e0aa354c6b41e3a6ceca7fed889e619e1` |
| dmBots 通用驱动 V1.4 PDF，对应上述固定提交的 Git blob | `58011c48d3737a3a5ce8d791738d5afb9522c2a96d3adde336555e0667b1bfb1` |

此前已通过厂家HTTP官网读取 [CAN V2.40](http://www.lkmotor.cn/upload/20261207174955f.pdf)、MG专用手册和型号原图，补齐V236/V240状态与0x90字段差异，并实现88/A2/A4/81主动链路。本轮复核双编码器资料：厂家确认电机端18位主编码器与减速机端14位辅助编码器，V2.40新增0x20主副编码器对齐及关联参数，但两版协议仍未公开两者独立实时CAN映射。0x92/R只是电机角推导的输出坐标；0x90/0x94仅作原始诊断；实机固件仍须读回。实际文件、页码、SHA和许可见 [MG_PROTOCOL_RESEARCH](MG_PROTOCOL_RESEARCH.md)。目录中的 `20260609135514f.pdf` 为MS40–MS120手册，已排除作为MG依据。

本轮还阅读 Meta-Embedded-NG 固定提交 `a0ebb9596b9cf5a827140eb4209af1628ea67525` 的 `module/motor/DMmotor/dmmotor.c/.h` 与 `application/gimbal/2yaw_gimbal.c`（MIT），核对MIT打包、串级控制和旋转基座角速度补偿分工。未复制参考车PID、量程、零位或自动使能行为。主动控制采用决策与调用链见 [MOTOR_CONTROL_CHAIN](MOTOR_CONTROL_CHAIN.md)。

## 已有第三方组件

| 组件与树内版本 | 代表文件与许可 | 本次处理 |
| --- | --- | --- |
| CMSIS Core V5.0.3 | `cmsis_version.h`，Arm Apache-2.0 | 保留已集成版本，使用已有中断与内核定义。 |
| CMSIS-DSP V1.6.0 | `Drivers/CMSIS/DSP/Include/arm_math.h`，`Source/MatrixFunctions/arm_mat_{init,add,sub,mult,trans,inverse}_f32.c`，Apache-2.0 | MCU 使用既有 Cortex-M7 DSP 库，主机 EKF 回归直接编译已有矩阵源码，保留文件许可头。 |
| FreeRTOS Kernel V10.3.1 | `include/FreeRTOS.h`、`tasks.c` 的 `vTaskDelayUntil`、`portable/MemMang/heap_4.c`，MIT，Copyright 2020 Amazon.com | 保留内核与 CMSIS 包装。任务固定周期、堆余量和 fatal hook 使用该版本已有 API。 |
| SEGGER RTT V7.58c | `SEGGER_RTT.c` 头部再分发许可，Copyright 1995–2021 SEGGER | 保留原库与版权、条件、免责声明。诊断变量和日志接口继续调用已有实现。 |
| STM32 USB Device Library | `usbd_core.c`、组件 `LICENSE.txt`，SLA0044 Rev 5/February 2018 | 保留现有 CDC 栈与完整组件许可，应用层补连接检查、单一发送缓冲与接收统计。该许可限定与 ST 芯片结合使用，该组件按其原许可分发。 |

项目根 MIT 许可与各第三方文件的许可声明共同构成再分发依据。后续引入代码时，将实际来源、固定版本、许可、文件与修改内容补入此表，并保留相应源文件声明。
