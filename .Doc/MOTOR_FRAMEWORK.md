<!-- @file MOTOR_FRAMEWORK.md；本项目文档。
Copyright (c) 2026 Richaelma.
@last_modified_by Richaelma
@last_modified 2026-12-15
适用现有仓库许可；文内引用和第三方声明保持各自归属。 -->
# 电机设备与反馈

`modules/motor/motor_manager.h` 提供固定 9 项设备表 `mc02_motors`。每项包含类型、CAN 总线、设备和反馈 ID、身份是否配置、隔离状态、协议能力、最近帧、时间戳和原始 8 字节。各协议保留自身驱动，统一 Motor 任务调用 DJImotor、MG 与 DM 控制。

| 设备槽 | 总线 | 本版路径 |
| --- | --- | --- |
| LF/RF/LB/RB | CAN1 | 已确认配置后注册受保护 P630 速度环，否则保持禁止输出。`chassis-feedback` 按 ID1–8 监听原始反馈。 |
| 左/右摩擦轮 | CAN2 | 可选只收；确认配置后，Shoot 初始化 P630 独立速度实例，复用 PID 和分组电流发送。 |
| Loader MG4005E-i10 | CAN3 | 显式 V236/V240 解析，88 开启确认、A2 速度、A4 位置、81 停止。普通停止不清零。 |
| Yaw J4310-2EC | CAN3 | ESC_ID 0x02；可选只收；确认配置后，Gimbal 注册 Master ID，显式 FC/FD、MIT 扭矩与反馈。 |
| Pitch J4310-2EC | CAN2 | ESC_ID 0x01；与摩擦轮共享CAN2；独立 Master ID、FC/FD、MIT 扭矩与反馈。 |

`configured` 表示设备身份可用。设备表总线固定为：四轮CAN1、摩擦轮与Pitch CAN2、Yaw与MG CAN3；Yaw/Pitch的ESC_ID已冻结为0x02/0x01，Master ID仍待读回。底盘完整的机械/控制配置由 `ChassisConfigurationValid()` 单独报告。初始化时比较同总线的反馈 ID，以及同协议的设备 ID。未知 ID 不参与冲突检查，构建选择只收模式时必须填写对应身份。

`capabilities` 表示协议具备的字段，`feedback.valid` 表示本帧实际可解释的物理量。调用 `MotorManagerRead(device, now_ms, timeout_ms)` 获取快照，过期返回 `online=false` 并清除返回值的有效位。MCU 调用者屏蔽中断后读取整份结构，ISR 发布和任务读快照保持一致。Ozone 查看每项 `feedback.timestamp_ms`、`frames` 和 `online`。

P630 反馈角度为转子计数，速度为转子机械 RPM，电流 20/16384 A 每原始计数，有符号温度及故障字节按 V2.0 源核对。单圈和多圈角度仅在编码器模式确认后置位置有效位。公共位置仍是转子坐标，轮端减速转换由底盘模型处理。第一帧建立多圈基准。

MG 各状态分别保存时间戳。`0x9A` 的 `current_kind=MOTOR_CURRENT_BUS`，`0x9C` 为 `MOTOR_CURRENT_TORQUE`。驱动按各字段时效合成快照，输出轴位置使用有依据的 0x92 电机角除以配置减速比。独立双路编码器实时字段未公开；0x90/0x94 原始诊断不冒充两个物理编码器角，也不提供双编码器融合算法。只读诊断与运动输出分离，详见 [MG_PROTOCOL_RESEARCH](MG_PROTOCOL_RESEARCH.md)。

DM 的 16/12/12 位反馈保留状态、MOS/绕组温度及原始量。PMAX、VMAX、TMAX 为正且有限时才换算 rad、rad/s、N·m。寄存器响应形状计入歧义，无法当成运动反馈。实际硬件版本、模式与量程以原厂上位机读回为准。

P630 外部速度环运行在 MC02，电调负责内部电流环。所有实例从停止状态开始，Gimbal/Shoot 通过显式目标启动。底盘四轮仍保持整组联锁；摩擦轮每槽独立停机。默认实物参数未配置，CAN2/CAN3 不产生运动或使能帧；只收模式CAN2登记摩擦轮与Pitch，CAN3登记Yaw与MG。完整调用链和单位见 [MOTOR_CONTROL_CHAIN](MOTOR_CONTROL_CHAIN.md)。

设备协议与来源详见 [UPSTREAM_REFERENCES](UPSTREAM_REFERENCES.md)。
