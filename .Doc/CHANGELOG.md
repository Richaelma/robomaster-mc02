<!-- @file CHANGELOG.md；本项目文档。
Copyright (c) 2026 Richaelma.
@last_modified_by Richaelma
@last_modified 2026-12-15
适用现有仓库许可；文内引用和第三方声明保持各自归属。 -->
# 2026-12-15 CAN 总线拓扑调整

- 冻结最终 CAN 分配：CAN1 四轮；CAN2 摩擦轮与 Pitch J4310-2EC（ESC_ID 0x01）；CAN3 Yaw J4310-2EC（ESC_ID 0x02）与 MG4005E-i10。Master ID 保持未配置，不擅自读改电机内部参数。
- `config/board_config.h` 拆分 Yaw/Pitch 独立句柄并清理 `MC02_GIMBAL_CAN_HANDLE`；`config/motor_config.h` 冻结 ESC_ID 默认值并重排 CAN2/CAN3 只收校验（CAN2=摩擦轮+Pitch，CAN3=Yaw+MG）。
- DM/MG 驱动、MotorManager 设备表、MotorFeedbackInit 与 Gimbal/Shoot 应用全部按实际绑定句柄映射物理总线、MotorManager槽位和 bus-off 诊断索引；保持经典CAN时序、参数与安全联锁不变。
- 主机回归覆盖 Yaw/CAN3、Pitch/CAN2、MG/CAN3 注册与反馈槽位、跨总线相同 RX ID 隔离、同总线重复拒绝、分总线 bus-off 锁存及只收模式无主动发送；离线 29 项与 ARM 各配置构建结果见交付记录。

# 2026-12-12 GHOST-MANTA V1.0

本轮 `codex/motor-control-chain` 在平台基线上补齐CAN2摩擦轮独立速度控制、MG V236/V240主动控制与CAN3 J4310 MIT控制，接入Shoot/Gimbal、INS姿态和基座角速度补偿，保持默认禁止输出。完整调用链、协议依据、测试和待实物项见 [MOTOR_CONTROL_CHAIN](MOTOR_CONTROL_CHAIN.md)。以下为此前平台阶段记录。

从review/hardware-adaptation的4e6ee39增量开发。集中实物配置，默认输出禁止，接入固定设备反馈表、独立Safety与Diagnostics、固定周期五任务和IWDG。CAN2/CAN3保持只收，Gimbal/Shoot改为已接入的隔离骨架。

BSP修复注册容量、CAN FIFO排空与恢复、UART错误重启、SPI异步依赖、I2C越界、PWM失败启动、DWT回绕及H723 Flash。INS修复无限初始化、SPI错误传播、未经本车标定的硬编码参数和EKF数值问题。

保留SeaSky，新增版本诊断、2027裁判业务字段和PC虚拟MC02。主机25组及SPVision兼容共26组通过，ARM构建与资源详见 [TEST_REPORT](TEST_REPORT.md)。实物验证按 [CALIBRATION_CHECKLIST](CALIBRATION_CHECKLIST.md) 执行。

此前记录保留如下。

# MC02 MVP 变更记录

## 四普通全向轮及资源修正

- `application/chassis/omni_kinematics.h` 替换上一轮的麦轮解算，`robot_def.h` 改为配置每个轮心和滚动方向。几何检查及投影系数计算集中在初始化，控制周期只做投影、轴速换算和统一限速。
- `bsp/can/bsp_can.c` 的现有 `CANTransmit()` 增加零等待用法，DJImotor 底盘安全入队复用 BSP。保留反馈超时、命令期满、轮组整帧归零和回中确认。
- 资源表按实车更新 CAN2、CAN3、两路 RS485 和云台安装位置。USB CDC SeaSky 姿态合同继续用原有测试验证。J4310 与 MG 系列维持离线核对。
- `tests/chassis_omni_test.c` 覆盖合成矩形 X 型、不对称布置、平移、旋转、同比限速和退化轮位。实车参数和 P630 现用协议留待验证。
- ARM GCC 14.2.1 链接通过。默认诊断版在 `build/omni-diagnostic`，Flash 94,764 B，AXI RAM 86,648 B。合成配置仅生成 ELF，Flash 98,356 B，AXI RAM 86,608 B。两者均无未定义符号，原有未用变量和链接段 RWX 告警仍在。
- 七组主机回归通过，另用模拟 HAL 运行实际轮组代码及 BSP 入队函数，验证满队列仅检查一次、入队失败锁存、组帧过程中停止后整帧归零。未烧录或操作实物。

## 单板诊断和手操基线

基线为 `main` 上的 `7e3005b`。初查只有本地 `.waylog/` 未跟踪，保留其内容。本轮参考工程与 NUC 源码仅用于读取和对照。

| 文件 | 改动和原因 |
|---|---|
| `application/robot_def.h` | 集中单板配置、任务延时、设备超时和底盘参数。实测参数经显式配置才能进入轮驱动构建。 |
| `application/robot.c`、`application/robot_task.h`、`Core/Inc/FreeRTOSConfig.h` | 单板仅初始化底盘、手操、裁判收包、既有姿态和 USB。旧 UI 和其他执行器不随单板启动。裁判快照供 SWD 观察，调试构建可监视任务栈最低余量。 |
| `Basic_Framework_MC02.ioc`、`Core/Src/gpio.c`、`Core/Src/usart.c` | 两路 24 V 可控口上电启动电平降为关闭。USART1 按本地 2027 电源管理模块串口资料使用 115200。Cube 配置与 HAL 代码同步。 |
| `application/cmd/robot_cmd.c`、`application/cmd/operator_state.h` | 区分源有效性、明确的回中使能和失联恢复。DBUS/VTM 二选一，修正 WASD，单板命令仅发给底盘。 |
| `bsp/usart/bsp_usart.c`、`bsp/usart/bsp_usart.h`、`modules/remote/remote_control.c`、`remote_control.h` | 传递实际 DMA 接收长度，校验 DBUS 帧和有效期，快照操作状态。 |
| `modules/remote/vtm_operator.c`、`vtm_operator.h` | 加入可选的官方 VT03/VT13 格式手操解码，支持跨块接收、CRC、帧失效、暂停和代次。 |
| `application/chassis/chassis.c`、`chassis.h`、`mecanum.h`、`modules/motor/DJImotor/dji_motor.c`、`dji_motor.h` | 四轮 X 型麦轮混合、速度单位与限幅、响应超时、轮组禁止输出与重新确认。默认诊断镜像不注册轮电机。 |
| `modules/referee/rm_referee.c`、`rm_referee.h`、`referee_stream.c`、`referee_stream.h` | 在更新诊断前检查实际长度、CRC8 和 CRC16，支持拆包、粘包和重新同步。单板接收诊断和旧版本业务结构分离。 |
| `modules/message_center/message_center.c` | 修正出队索引未定义求值顺序。 |
| `modules/master_machine/master_process.c`、`Makefile` | 使用集中 USB 提交间隔，保留 SeaSky 线格式。登记新文件和独立构建参数。 |
| `tests/` | 通过原生 GCC/G++ 验证运动学、手操状态、串口帧和当前 SPVision 的 SeaSky 接收器。 |

## 验证口径

- ARM GCC 14.2.1 与原 Makefile，基线、默认诊断镜像和合成参数检查均成功链接。合成版用于覆盖非默认轮驱动、VTM 和栈监视分支。
- 主机离线入口为 `python tests/run_offline_tests.py --spvision-root "path/to/sp_vision_25"`。省略该选项仍可运行 MC02 原生测试。
- 七组持久离线测试通过。额外的临时 HAL 仿真验证了完整轮组收到有效反馈才可解锁、命令期限、单轮失联整组归零，以及组帧后、入队前收到停止的竞态。
- 默认 ELF 的符号检查确认包含 DBUS、裁判接收、姿态发送与诊断快照，轮驱动注册、VTM 入口、旧裁判发送和其他执行器应用均未链接到默认镜像。两种最终 ELF 的未定义符号列表为空。
- 编译保留已有若干未用变量告警及链接器的 `LOAD segment with RWX permissions` 告警。继续沿用原链接脚本。
- NUC 本轮 SSH 超时，离线用同一 SeaSky 字节样例校验 MCU 序列化与本地 SPVision 的实际解包实现。实物电调兼容性、滑环、设备串口接线与实时栈余量需现场确认。
- 本轮未烧录，未启动实际电机或执行器。

| 构建 | Flash | AXI RAM 布局占用 |
|---|---:|---:|
| `build/mvp-baseline` | 108,100 B（10.31%） | 88,008 B（67.14%） |
| `build/mvp` 默认诊断镜像 | 94,756 B（9.04%） | 86,648 B（66.11%） |
| `build/mvp-synthetic-offline` 合成参数检查，仅 ELF | 97,980 B（9.34%） | 86,568 B（66.05%） |
