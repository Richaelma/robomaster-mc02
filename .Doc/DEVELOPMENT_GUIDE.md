<!-- @file DEVELOPMENT_GUIDE.md；本项目文档。
Copyright (c) 2026 Richaelma.
@last_modified_by Richaelma
@last_modified 2026-12-12
适用现有仓库许可；文内引用和第三方声明保持各自归属。 -->
# 配置、编译与后续开发

开始配置与联调前先打开 `config/motor_config.h`，按 [CALIBRATION_CHECKLIST](CALIBRATION_CHECKLIST.md) 填写四轮 ID、方向、PID、电流/速度上限和机械复核结果。之后填写 `config/imu_config.h` 的安装、零偏和温控参数。默认配置可以编译并进行诊断。

## 编译与主机验证

在仓库根目录执行，Windows 将 `make` 换为 `mingw32-make`。将 ARM GNU 工具链的 bin 加入 PATH，或传 `GCC_PATH=工具链bin路径`。本机此次使用 Arm GNU 14.2.Rel1，临时解压目录记录在测试报告中。

```sh
make -j8
make diagnostic
make chassis-feedback
make synthetic
make actuators-synthetic
make reference-check
python tests/run_offline_tests.py
```

常规 ELF 为 `build/Basic_Framework_MC02.elf`，Ozone 工程 `h723ozone.jdebug` 指向该路径。其他目标使用各自子目录。`synthetic` 与 `actuators-synthetic` 参数来自 `tests/fixtures/`，只用于离线构建和测试，禁止烧录。后者验证九电机控制代码同时链接。更改编译宏或参数集时使用新的 `BUILD_DIR`，避免复用旧对象。CI 自动构建与回归在 `.github/workflows/firmware.yml`。

```sh
make BUILD_DIR=build/passive EXTRA_DEFS="-include tests/fixtures/passive_motors_profile.h"
make BENCH=j4310 EXTRA_DEFS="-include tests/fixtures/j4310_bench_profile.h"
make RTT=1 BUILD_DIR=build/rtt
```

上两条只收设备构建使用合成身份验证链接入口。实际反馈监听按厂家工具读回 `motor_config.h` 的身份并开启对应监听位，独立 J4310 台架参数见 `bench/j4310/README.md`。当前任务只做软件验证，实物烧录和运行由现场授权流程进行。

## Ozone 观察变量

| 变量 | 用途 |
| --- | --- |
| `mc02_safety`、`mc02_operator_debug` | 故障锁存、人工在线、回中及运行使能 |
| `mc02_motors` | 九个设备的身份、原始帧、SI 字段有效位、时间戳、隔离与在线状态 |
| `mc02_p630_feedback_by_id`、`mc02_p630_healthy_ids` | `chassis-feedback` 模式逐 ID 反馈，建立轮位映射 |
| `mc02_can_diagnostics` | CAN 错误计数、bus-off、恢复与注册失败 |
| `mc02_usart_registration_errors`、`USARTReadErrorCount()` | 串口资源与运行错误 |
| `mc02_referee_diagnostics`、`RefereeReadData()` | 裁判帧诊断及2027字段快照 |
| `INSReadSnapshot()`、`QEKF_INS`、`BMI088` | 采样时间、SPI 错误、姿态有效性、标定与滤波状态 |
| `mc02_task_diagnostics` | 各任务执行耗时、抖动、超期、最小栈余量 |
| `mc02_heap_free_bytes`、`mc02_heap_min_free_bytes` | FreeRTOS 当前与历史最小空闲堆 |
| `mc02_watchdog_started`、`mc02_firmware_version`、`mc02_git_revision` | 看门狗、版本与构建源提交 |

表中函数用于应用代码读快照。在调试器停住时优先观察其内部保存的状态对象，避免用调试器表达式执行带临界区的函数。RTT 构建每秒输出故障与堆概况。

## 后续 Application 入口

`application/robot.c` 组织初始化与5 ms应用调度。`cmd/robot_cmd.c` 将人工输入转为底盘命令，`chassis/chassis.c` 处理车体速度与轮速转换。上层通过 `GimbalSetCommand` 周期提交关节/INS姿态目标，通过 `ShootSetCommand` 周期提交左右摩擦轮 RPM 与 MG 速度/位置目标。新接口没有绑定遥控键位，也不接收 NUC 执行器指令。配置、单位与停机恢复说明见 [MOTOR_CONTROL_CHAIN](MOTOR_CONTROL_CHAIN.md)。

NUC 和视觉组可直接运行 `python tools/virtual_mc02.py --help`，模拟姿态、输出录制文件、TCP 或可选串口，并回放混合遥测帧。帧定义见 [COMMUNICATION_PROTOCOLS](COMMUNICATION_PROTOCOLS.md)。

软件离线验证和实物验收分别记录在 [TEST_REPORT](TEST_REPORT.md)，参数标定、SPI采样时序、CAN失联停车、温控及电气负载需现场验证。
