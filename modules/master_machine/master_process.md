# MC02 姿态遥测

INS 每轮通过 `VisionSetAltitude()` 提交 yaw、pitch、roll（度）。同一任务调用 `VisionSend()`，以约 10 ms 的间隔尝试发送新样本。输出使用 Type-C USB CDC，帧为 22 字节 SeaSky，命令为 `0x0002`。USB 未配置或忙时丢弃当前样本。

本地 `sp_vision_25/io/seasky/seasky.cpp` 校验 `0xA5` 帧头、CRC8、CRC16 和有效角度。帧内的三个值是小端 float32，帧内无采样时间。SPVision 用本机 `steady_clock` 记录读取时间。

`MasterMachineTrySendSeaSky()` 提供通用命令、标志及最多六个 float32 的 USB CDC 发送接口。函数返回本次是否提交成功，异步发送缓冲区由模块持有。独立调用 `SeaSkyDecodeFrame()` 可校验一帧完整的上位机数据并读取命令、标志和 payload 视图。默认镜像只由 INS 触发发送，解码器未注册到 USB 接收路径。

帧布局、单位和本地 SPVision 接收验证见 [视觉遥测契约](../../.Doc/HARDWARE_COMPATIBILITY.md#视觉遥测契约)。
