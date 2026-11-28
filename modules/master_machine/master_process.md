# MC02 姿态遥测

INS 每轮通过 `VisionSetAltitude()` 提交 yaw、pitch、roll（度）。同一任务调用 `VisionSend()`，以约 10 ms 的间隔尝试发送新样本。输出使用 Type-C USB CDC，帧为 22 字节 SeaSky，命令为 `0x0002`。USB 未配置或忙时丢弃当前样本。

帧布局、单位和本地 SPVision 接收验证见 [视觉遥测契约](../../.Doc/HARDWARE_COMPATIBILITY.md#视觉遥测契约)。
