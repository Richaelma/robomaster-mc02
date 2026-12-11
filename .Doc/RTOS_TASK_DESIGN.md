<!-- @file RTOS_TASK_DESIGN.md；本项目文档。
Copyright (c) 2026 Richaelma.
@last_modified_by Richaelma
@last_modified 2026-12-12
适用现有仓库许可；文内引用和第三方声明保持各自归属。 -->
# 任务与资源

| 任务 | 目标周期 | CMSIS 优先级 | 栈深度，32 位字 | 工作 |
| --- | ---: | --- | ---: | --- |
| INS | 1 ms | AboveNormal | 1024 | BMI088 轮询、EKF、有效姿态发布 |
| Motor | 1 ms | Normal | 384 | P630速度环、MG分频收发、J4310 MIT与安全检查 |
| Robot | 5 ms | Normal | 512 | 所选人工输入、底盘、Gimbal串级PID与Shoot参考提交 |
| Safety | 10 ms | Normal | 384 | CAN 恢复、Daemon、蜂鸣器、设备超时、看门狗 |
| Telemetry | 10 ms | BelowNormal | 384 | SeaSky 姿态，1 s 版本诊断帧 |
| Default | 1000 ms | Normal | 128 | 启动时初始化 USB CDC，之后休眠 |

核心任务在 `application/robot_task.c` 创建，使用 `vTaskDelayUntil`。超过计划释放时刻的任务跳过积压周期，执行耗时、最大执行时间、开始间隔抖动和超期计数记录在 `mc02_task_diagnostics`。目标周期尚待实物测量，INS 的传感器输出速率独立于任务调用速率。

每秒采集五个任务的历史最小栈余量、FreeRTOS 当前空闲堆和最小空闲堆。动态任务声明栈合计 11264 B，另有动态 TCB、USB 分配及对齐开销。Idle 128 字和 Timer 256 字使用静态栈。FreeRTOS heap_4 为 25600 B。EKF 的 1604 B 工作区从 C 库堆在 INS 初始化时分配，实时更新无分配。

CAN、UART、SPI、I2C、PWM、GPIO、Message Center、Daemon和电机实例采用静态池，实例在初始化阶段登记。Message Center 在短临界区复制消息，INS 与 USB 各有一致快照或发送所有权。CAN 回调仅解析当前帧，通信接收使用已有 IRQ/DMA，未增加每电机线程。

RTT 日志构建使用 `make RTT=1 BUILD_DIR=build/rtt`。常规固件可直接通过 Ozone 查看所有诊断变量。CPU 频率为当前 Cube 配置的 480 MHz，D-cache 保持关闭，DMA 数据放在可达的 AXI RAM。静态链接占用、最小堆和运行时栈余量采用不同口径，实际数字见 [TEST_REPORT](TEST_REPORT.md)。
