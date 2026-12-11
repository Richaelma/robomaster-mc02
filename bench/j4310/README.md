<!-- @file README.md；本项目文档。
Copyright (c) 2026 Richaelma.
@last_modified_by Richaelma
@last_modified 2026-12-12
适用现有仓库许可；文内引用和第三方声明保持各自归属。 -->
# J4310 单电机 CAN 反馈监听

台架镜像用于查看独立 CAN3 总线上的达妙 J4310 反馈。STM32 的 FDCAN3 工作在静默监听模式，TX 缓冲区和 FIFO 均为零，PD12 接收 CAN3，PD13 作为普通 GPIO 保持隐性高电平。镜像从自己的 `main` 进入，链接范围为 STM32 HAL、CMSIS 和纯反馈解码器。 [MC02 资源表](../../.Doc/MC02_RESOURCE_MAP.md) · [入口源码](j4310_bench_main.c)

## 离线验证

下列命令为独立 ELF 编译示例，`0x6A1` 和 `0x9` 是合成测试 ID。实际台架参数以电机的 CAN 波特率、Master ID 和设备 CAN ID 读回值为准。台架支持 11 位设备 CAN ID，候选状态帧使用反馈首字节的低 4 位与设备 ID 比对，寄存器应答按完整 ID 比对。台架镜像使用 24 MHz 晶振和 1 Mbit/s 经典 CAN。更换编译参数时使用新的 `BUILD_DIR`，避免复用旧参数生成的对象文件。

```powershell
mingw32-make BENCH=j4310 "EXTRA_DEFS=-DMC02_J4310_BENCH_MASTER_ID=0x6A1u -DMC02_J4310_BENCH_NODE_ID=0x9u" build/j4310-bench/MC02_J4310_RX.elf
```

主机测试覆盖位置、速度和扭矩的 16/12/12 位拆解，量程端点与中间值，状态与温度，错误 ID、错误长度和历史寄存器响应样本。论文阶段一的 298 行历史 CSV 通过同一解码器回放。在历史 ID 下，174 行寄存器应答进入歧义计数，124 行上位机记录被拒绝，候选反馈为 0。状态反馈和量程换算通过合成向量验证。 [测试源码](../../tests/dm_feedback_test.c)

## 诊断数据

查看调试器中的 `J4310_Bench`，其中有 CAN 初始化状态、最近的原始数据、解码结果、候选帧数、歧义帧数、拒绝帧数和 FIFO 溢出事件数。`can_status` 和 `can_errors` 每 100 ms 读取 FDCAN 协议状态和错误计数，反映本端监听器的观测。收到候选反馈后的 100 ms 内，`feedback_recent` 保持为 1。静默监听器只观察已有的 CAN 流量，状态反馈可能需要有源 CAN 端产生且正确应答。8 字节寄存器应答与状态反馈存在相同 ID 和字节形状的情况，匹配寄存器特征的帧计入 `ambiguous_frames`。 [反馈解码器](../../modules/motor/DMmotor/dm_feedback.c) · [达妙 J4310-2EC V1.2 产品页](https://www.mdmbot.com/index.php?c=show&id=125) · [达妙协议资料](https://github.com/dmBots/damiao-document)

默认查看原始位置、速度、扭矩计数，以及状态和温度，此时 `last_feedback.scale_valid` 为 `false`。拿到这只电机的实测量程后，可同时指定 `MC02_J4310_BENCH_PMAX`（rad）、`MC02_J4310_BENCH_VMAX`（rad/s）和 `MC02_J4310_BENCH_TMAX`（N·m）。三个值均为有限正数时才解读换算字段。论文阶段一的量程只用于历史对照。 [台架配置](j4310_bench_main.c)
