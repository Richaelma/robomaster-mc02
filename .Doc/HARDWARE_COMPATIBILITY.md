<!-- @file HARDWARE_COMPATIBILITY.md；本项目文档。
Copyright (c) 2026 Richaelma.
@last_modified_by Richaelma
@last_modified 2026-12-15
适用现有仓库许可；文内引用和第三方声明保持各自归属。 -->
# 硬件兼容性与实物边界

MC02、BMI088、NUC 均在云台，底盘无独立 IMU。云台和底盘经滑环传输电源与 CAN1。接口映射保持任务书冻结方案，具体管脚、IRQ、DMA 与 Message RAM 见 [MC02_RESOURCE_MAP](MC02_RESOURCE_MAP.md)。

| 硬件 | 已完成的软件适配 | 实物确认 |
| --- | --- | --- |
| MC02 / H723 | 三路经典 CAN、UART/RS485、SPI2、CDC、ADC raw、H7 Flash，D-cache 关闭 | 板版、插座、电气连接与时序 |
| CAN1 四个 M3508 P19/P630 | 原有分组电流与速度环、原始反馈、SI快照、四轮联锁、故障锁存 | ID/方向、模式、转速/电流限幅、PID、掉线行为 |
| 普通全向轮 | 独立轮位投影、统一限幅、最小二乘正解算 | CAD 到实际车体轴、有效轮径和减速传动 |
| CAN2 两个直驱 M3508/P630 | 左右独立 RPM 控制、PID、分组电流发送、逐槽停机 | 固件、ID、方向、PID、电流/转速限制、反馈频率 |
| CAN2 Pitch J4310-2EC | ESC_ID 0x01，16/12/12反馈、MIT扭矩、FC/FD、关节/INS姿态控制 | V1.1/V1.2、Master ID、模式、PMAX/VMAX/TMAX、PID/限位/安装轴向 |
| CAN3 Yaw J4310-2EC | ESC_ID 0x02，16/12/12反馈、MIT扭矩、FC/FD、关节/INS姿态控制 | V1.1/V1.2、Master ID、模式、PMAX/VMAX/TMAX、PID/限位/安装轴向 |
| CAN3 MG4005E-i10 双编码器 CAN | 显式 V236/V240、88/A2/A4/81、状态与输出轴物理量、Shoot 接入 | 固件与电流比例、方向、减速比、零位/限位、独立双编码器实时映射 |
| BMI088 / TIM3 CH4 | 初始化有界、SPI错误传播、EKF、新鲜快照，温控默认关闭 | 安装旋转、零偏、温控与采样同步 |
| DBUS / 官方图传 | UART5 / USART10，固定来源、CRC/合法性、超时及回中确认 | 接收机/图传型号、无线时延和现场操作流程 |
| USART1 裁判 | 2027 V1.0.0流接收与功率上限、缓冲能量、电源输出状态 | 正式赛季协议及实际接收 |
| NUC / 海康相机 | 保留SeaSky、增加独立版本诊断，PC模拟和回放 | USB长期断线恢复、相机外参及采样时延 |
| 滑环 / 分电板 | 保留接口，受控24V输出低，ADC只发布raw | 最终线序、额定电流、转动丢包、分压/分流和功率参数 |

P630来源和厂商协议已经固定版本核对，GPL固件源码只用于协议研究。MG厂家已确认电机端18位、减速机端14位编码器的用途；V2.40公开0x20主副编码器对齐和关联参数，但独立两路实时CAN字段仍未公开。0x92/R 表示电机角推导的输出轴坐标，0x90/0x94只作原始诊断。只填ID/版本可只读查询；运动参数完整、且MG所在CAN3波特率确认后才允许输出，量程和机械零位在本车确认前保持未配置。来源与哈希见 [UPSTREAM_REFERENCES](UPSTREAM_REFERENCES.md) 和 [MG_PROTOCOL_RESEARCH](MG_PROTOCOL_RESEARCH.md)。

本版完成编译和离线验证，实际停车距离、CAN恢复、长时间DMA、Flash擦写、温控、看门狗复位及带载性能均待台架测试。[TEST_REPORT](TEST_REPORT.md)
