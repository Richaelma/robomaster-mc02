# 电机设备与反馈

`modules/motor/motor_manager.h` 提供固定 9 项设备表 `mc02_motors`。每项包含类型、CAN 总线、设备和反馈 ID、身份是否配置、隔离状态、协议能力、最近帧、时间戳和原始 8 字节。保留每种协议自己的驱动结构，控制仍由已有 DJImotor 执行。

| 设备槽 | 总线 | 本版路径 |
| --- | --- | --- |
| LF/RF/LB/RB | CAN1 | 已确认配置后注册受保护 P630 速度环，否则保持禁止输出。`chassis-feedback` 按 ID1–8 监听原始反馈。 |
| 左/右摩擦轮 | CAN2 | `MC02_CAN2_FEEDBACK_ONLY` 注册 P630 只收实例，不加入分组发送表。 |
| Loader MG4005E-i10 | CAN2 | 被动 `0x9A/0x9C/0x90/0x92/0x94`，不发查询、使能或运动命令。 |
| Yaw/Pitch J4310 | CAN3 | `MC02_CAN3_FEEDBACK_ONLY` 注册两个不同 Master ID，调用既有纯反馈解码器。 |

`configured` 表示设备身份可用。底盘完整的机械/控制配置由 `ChassisConfigurationValid()` 单独报告。初始化时比较同总线的反馈 ID，以及同协议的设备 ID。未知 ID 不参与冲突检查，构建选择只收模式时必须填写对应身份。

`capabilities` 表示协议具备的字段，`feedback.valid` 表示本帧实际可解释的物理量。调用 `MotorManagerRead(device, now_ms, timeout_ms)` 获取快照，过期返回 `online=false` 并清除返回值的有效位。MCU 调用者屏蔽中断后读取整份结构，ISR 发布和任务读快照保持一致。Ozone 查看每项 `feedback.timestamp_ms`、`frames` 和 `online`。

P630 反馈角度为转子计数，速度为转子机械 RPM，电流 20/16384 A 每原始计数，有符号温度及故障字节按 V2.0 源核对。单圈和多圈角度仅在编码器模式确认后置位置有效位。公共位置仍是转子坐标，轮端减速转换由底盘模型处理。第一帧建立多圈基准。

MG 各状态分别保存时间戳。`0x9A` 的 `current_kind=MOTOR_CURRENT_BUS`，`0x9C` 为 `MOTOR_CURRENT_TORQUE`。公共表只发布当前帧字段，原驱动结构保留之前各类状态。厂家通用协议未说明 V3 的独立双路编码器映射，`dual_encoder_valid=false`，角度适用性确认前只保留原始值。

DM 的 16/12/12 位反馈保留状态、MOS/绕组温度及原始量。PMAX、VMAX、TMAX 为正且有限时才换算 rad、rad/s、N·m。寄存器响应形状计入歧义，无法当成运动反馈。实际硬件版本、模式与量程以原厂上位机读回为准。

P630 外部速度环运行在 MC02，电调负责内部电流环。所有新建 DJImotor 实例从停止状态开始。当前整车只有四轮受保护实例可进入控制任务，CAN2/CAN3 的反馈入口没有执行器发送接口。

设备协议与来源详见 [UPSTREAM_REFERENCES](UPSTREAM_REFERENCES.md)。
