<!-- @file README.md；MG4005E-i10 独立台架镜像说明。
Copyright (c) 2026 Richaelma.
@last_modified_by Richaelma
@last_modified 2026-12-15 -->
# MG4005E-i10 最小台架验证镜像

`BENCH=mg4005` 生成只链接 HAL、MG 驱动和 `MotorManager` 的独立 CAN3 镜像，不运行整车任务，不自动进入运动。台架使用 24 MHz HSE 直出 FDCAN 时钟、1 Mbit/s、经典标准帧、DLC=8，PD12/PD13 为 FDCAN3 RX/TX（AF5），与整车 MG 所在 CAN3 一致。调试器（Ozone）直接观察 `MG_Bench`。

## 先做只读诊断（默认 MODE=0）

只填节点 ID 与显式协议版本即可；不需要方向、减速比、零位或电流比例。镜像只轮询 `0x9A/0x9C/0x92/0x94/0x90(修正/原始)`，V2.40 还会依次只读 `0xE042` 固件版本、`0xE040/E041`、`0x00A4` 电流比例、`0x00BE/BF` 减速比、`0x00C0/D9/DA/DB/CC` 编码器配置、`0x008C/8E` 限流限速。不会发送 `0x88/0x80/0x81/0xA2/0xA4/0x9B/0x42/0x44/0x18/0x19/0x20`。

```powershell
mingw32-make BENCH=mg4005 BUILD_DIR=build/mg4005-bench "EXTRA_DEFS=-DMC02_MG_BENCH_CAN_ID=1u -DMC02_MG_BENCH_PROTOCOL_VERSION=240u"
```

`MG_Bench` 观察项：`state/mode/step/error`、`status.configured/read_only/online/enabled/faults`、`status.feedback`（电流/温度/速度/位置有效位）、`status.raw`（9A/9C/92/94/90 原始字段与时间戳）、`status.parameter`（最近只读参数回复）、`status.last_tx/last_rx`、`status.tx_frames/rx_frames/tx_errors`、`bus_off`。

若协议版本为 V2.36，也请显式填 `-DMC02_MG_BENCH_PROTOCOL_VERSION=236u`；此时参数查询不适用，只读反馈仍可用。回复 ID 默认 `0x140+ID`；若实机 `differentAckId=1`（仅 V2.40），加 `-DMC02_MG_BENCH_FEEDBACK_ID=0x180u+ID` 的数值（如 `0x181u`）。

## 空载运动验证（MODE=1/2/3，默认不编译）

三种模式都要求显式填写并核对全部运动参数；运行时间到达后自动尝试 `0x81` 停止并等待真实回包，超时报错。不要带负载、先架空电机并准备独立断电急停。

- `MODE=1` 空载低速速度：显式给出 `MC02_MG_BENCH_TARGET_SPEED_RAD_S`（输出轴 rad/s）。
- `MODE=2` 空载小范围位置：显式给出 `MC02_MG_BENCH_TARGET_POSITION_RAD`、`MIN_POSITION_RAD`、`MAX_POSITION_RAD`。A4 不携带逐帧电流限制，运行前先用只读参数确认内部 `0x008C maxTorque` 与机械行程。
- `MODE=3` 停止/失能：使能并等待真实 `0x9A` ON，随后发送 `0x81` 并确认回包，再发送 `0x80` 并确认回包。

共同必填宏：`MC02_MG_BENCH_CAN_ID`、`MC02_MG_BENCH_PROTOCOL_VERSION`、`MC02_MG_BENCH_DIRECTION`、`MC02_MG_BENCH_REDUCTION_RATIO`、`MC02_MG_BENCH_CURRENT_A_PER_LSB`、`MC02_MG_BENCH_CURRENT_LIMIT_A`、`MC02_MG_BENCH_MAX_OUTPUT_SPEED_RAD_S`、`MC02_MG_BENCH_OUTPUT_ZERO_RAD`；可选 `MC02_MG_BENCH_FEEDBACK_ID`、`MC02_MG_BENCH_RUN_MS`（默认 2000 ms）。

```powershell
# 示例：低速速度模式，参数仅为语法示例，不是本车标定值
mingw32-make BENCH=mg4005 BUILD_DIR=build/mg4005-bench "EXTRA_DEFS=-DMC02_MG_BENCH_CAN_ID=1u -DMC02_MG_BENCH_PROTOCOL_VERSION=240u -DMC02_MG_BENCH_MODE=1u -DMC02_MG_BENCH_DIRECTION=1 -DMC02_MG_BENCH_REDUCTION_RATIO=10.0f -DMC02_MG_BENCH_CURRENT_A_PER_LSB=0.01611328125f -DMC02_MG_BENCH_CURRENT_LIMIT_A=0.5f -DMC02_MG_BENCH_MAX_OUTPUT_SPEED_RAD_S=0.2f -DMC02_MG_BENCH_OUTPUT_ZERO_RAD=0.0f -DMC02_MG_BENCH_TARGET_SPEED_RAD_S=0.1f"
```

切换宏或参数后使用新的 `BUILD_DIR`，避免复用旧对象。台架参数只用于单次空载验证，确认后按 [config/motor_config.h](../../config/motor_config.h) 的 TODO 注释填写整车配置。协议依据和双编码器结论见 [MG_PROTOCOL_RESEARCH.md](../../.Doc/MG_PROTOCOL_RESEARCH.md)。
