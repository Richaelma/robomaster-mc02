# 当前 MC02 工程

当前固件面向单块 MC02。从 `Core/Src/main.c` 进入，`RobotInit()` 初始化应用和任务，随后由 FreeRTOS 调度。`h723ozone.jdebug` 在电脑上加载 ELF 符号，默认通过 OpenOCD 和 DAPLink 附加，J-Link 可在 Ozone 中选 USB 连接。

`application/gimbal`、`application/shoot` 和裁判 UI 保留跃鹿参考实现，其旧硬件配置在源码中标注，默认不参与固件链接。`reference-check` 可独立编译这些源码。实际两只 J4310-2EC 位于 CAN3，两只无减速箱 M3508 / P630 与 CAN 版 MG4005E 位于 CAN2。

## 底盘只看这条链路

```text
手操 → RobotCMDTask → chassis_cmd → ChassisTask → 四个轮速目标 → 电机任务 → CAN1 / P630
CAN1 / P630 → DJIMotor 的转速和故障记录 → ChassisTask → chassis_feed → RobotCMDTask
```

`RobotCMDTask()` 默认读取 USART10 的 VTM 格式人工输入，可在构建时选择 UART5 的大疆 DBUS。它负责手操状态和使能。`ChassisTask()` 用普通全向轮解算分配目标速度，处理四轮在线状态和故障锁存。独立的电机任务计算轮速 PID。指令按车体坐标表达，轮速环使用 P630 的反馈。BMI088 姿态走 INS 和 USB CDC，供 NUC 读取。

`robot_def.h` 的默认 `MC02_CHASSIS_PROFILE_CONFIRMED=0`。这时 `RobotTask()` 会处理手操消息，电机任务也会运行，但不会注册四只底盘电机或发送四轮电流指令。真实轮位、电调配置和控制上限确认后，才进入四轮联调。 [参数配置](../application/robot_def.h) · [底盘说明](../application/chassis/chassis.md)

## 固件里有哪些状态可看

| 入口 | 能看到什么 | 默认状态 |
|---|---|---|
| Ozone `mc02_operator_debug` | 手操在线、挡位、是否回中、是否使能和四轮状态。默认构建未注册四轮，此时轮在线位图为零 | 随整车任务更新 |
| Ozone `mc02_referee_diagnostics` | USART1 最近有效帧、帧数、错误数和在线状态。接入裁判数据后才会变化 | 守护任务约每秒更新 |
| Type-C USB CDC | `INS → SeaSky → NUC` 的姿态遥测 | 默认编入固件，USB 枚举后发送 |
| Ozone `wheel_motors[]` | 已注册轮电机的目标、反馈、PID 项和故障码 | 仅在 `MC02_CHASSIS_PROFILE_CONFIRMED=1` 的构建中编入 |
| Ozone `mc02_p630_feedback_by_id[]`、`mc02_p630_healthy_ids` | CAN1 按电调 ID 观察反馈、故障码和在线位图 | 仅在 `MC02_CHASSIS_FEEDBACK_ONLY=1` 的构建中编入 |
| Ozone `friction_feedback[]`、`mg_feedback` | CAN2 P630 反馈及 MG `0x9A` / `0x9C` 状态，采样时间单独保存 | 实际 ID 配置后选 `MC02_CAN2_FEEDBACK_ONLY=1`；无控制指令 |
| `MC02_DEBUG_RTT`、常规日志 | 可选的任务栈余量和日志 | 栈快照默认关闭，Makefile 默认禁用常规日志 |

这些状态由已有应用或任务更新。实车调试时使用与板上固件匹配的 ELF。 [调试连接](VSCode%2BOzone使用方法.md#附录-1-用-daplink-连接-ozone) · [PID 观测表达式](合理地进行PID参数整定.md#mc02-底盘速度环调试)

## 文件和验证结果分别放在哪里

| 入口 | 实际用途 | 当前验证范围 |
|---|---|---|
| `mingw32-make` | 构建常规 MC02 固件，Ozone 默认读 `build/Basic_Framework_MC02.elf` | ARM 编译已通过。当前实板烧录版本未核验 |
| `python tests/run_offline_tests.py` | 在电脑编译运行回归，用合成指令和模拟外设检验运动学、PID、手操、协议及停车保护 | 主机回归通过。`--spvision-root` 可追加本地 SPVision 解包测试 |
| `tests/fixtures/omni_profile.h` | 用合成参数编译和测试默认关闭的四轮分支 | ARM 编译和主机回归通过。参数仅供离线测试 |
| `BENCH=j4310` | 独立入口，CAN3 静默接收 J4310 反馈 | ARM 编译、合成帧和历史数据回放。没有实物台架结果 |

底盘的 `tests/` 用例在电脑上运行。CAN1 反馈调试使用独立构建目录，J4310 使用独立的 `BENCH=j4310` 镜像。 [底盘联调](DEVELOPMENT_ROADMAP.md) · [主机测试入口](../tests/run_offline_tests.py) · [J4310 静默监听](../bench/j4310/README.md)

查硬件端口看 [MC02 资源表](MC02_RESOURCE_MAP.md)，查底盘调试顺序看 [联调步骤](DEVELOPMENT_ROADMAP.md)。`README.md` 下方保留的跃鹿原始说明用于查框架历史。
