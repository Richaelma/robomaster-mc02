<!-- @file SYSTEM_ARCHITECTURE.md；本项目文档。
Copyright (c) 2026 Richaelma.
@last_modified_by Richaelma
@last_modified 2026-12-15
适用现有仓库许可；文内引用和第三方声明保持各自归属。 -->
# GHOST-MANTA 整车底层平台 V1.0

开发基线为 `review/hardware-adaptation` 的 `4e6ee39`，该提交领先 `main` 的 `7e3005b`。继续使用跃鹿的 BSP、设备实例、Message Center、Daemon、PID 和 Quaternion EKF。仓库新增内容围绕当前单 MC02 整车集成，公共接口保留已有宏名和主要调用方式。

## 启动与运行

`main` 初始化 CubeMX 外设并启动 ADC 原始采样，`RobotInit` 完成 BSP、人工输入、裁判、底盘、可选只收设备、Gimbal/Shoot 和任务注册。注册异常记录系统故障后返回，保留调试状态。RTOS 启动后 INS、Motor、Robot、Safety、Telemetry 五个任务运行，默认任务完成 USB 枚举初始化。

| 层级 | 本工程位置 | 入口与边界 |
| --- | --- | --- |
| Application | `application/{chassis,gimbal,shoot,cmd}`、`robot.c` | RobotCMD 读取人工底盘输入。Chassis 接收车体速度。Gimbal/Shoot 接收显式目标，计算关节控制量及摩擦轮/拨弹参考。 |
| Services | `modules/{safety,diagnostics,daemon,message_center}` | 四轮联锁、系统严重故障、定时诊断、设备超时及应用消息。 |
| Algorithms | `modules/algorithm`、`application/chassis/omni_kinematics.*` | PID、串级、滤波、斜坡、编码器、四元数、EKF、全向轮正逆解算。 |
| Devices | `modules/{motor,imu,remote,referee,master_machine}` | 各协议自行解析，统一反馈带时间戳和字段有效位。 |
| BSP | `bsp` | CAN、UART/RS485、SPI、I2C、GPIO、PWM、ADC、Flash、DWT、RTT。 |
| HAL/RTOS | `Core`、`Drivers`、`Middlewares`、`USB_DEVICE` | 保留 H723 HAL、CMSIS、FreeRTOS 及 CDC 栈。 |

Application 的既有底盘命令使用 mm/s、rad/s，电机速度环使用转子 deg/s。公共 MotorManager 使用 rad、rad/s、A、N·m 和摄氏度。转换发生在协议与设备边界，各接口的具体坐标和单位见头文件。

## 默认行为

实物 ID、方向、速度电流上限、控制增益和安装标定的确认位均保留未配置状态。默认构建只运行输入、INS 诊断、裁判接收与 USB 遥测，全部电机输出关闭。CAN2（摩擦轮/Pitch）与CAN3（Yaw/MG）按配置选择只收或主动控制；主动输出还要求完整标定与周期刷新显式命令。两路受控 24 V 输出保持低电平。BMI088 温控需要独立确认后才启动。

MC02、BMI088 和 NUC 安装在云台。INS 默认提供传感器坐标诊断，`installation_confirmed` 和 `bias_confirmed` 区分标定状态。底盘人工控制使用底盘坐标，不把云台 IMU 当底盘航向源。

## 接口索引

- 电机表、原始反馈、物理量及隔离状态见 [MOTOR_FRAMEWORK](MOTOR_FRAMEWORK.md)。
- 安全联锁、恢复与看门狗见 [SAFETY_DESIGN](SAFETY_DESIGN.md)。
- 调度、堆和栈统计见 [RTOS_TASK_DESIGN](RTOS_TASK_DESIGN.md)。
- PID、数学工具及 INS 坐标约定见 [CONTROL_ALGORITHMS](CONTROL_ALGORITHMS.md)。
- 裁判、USB 帧与虚拟 MC02 见 [COMMUNICATION_PROTOCOLS](COMMUNICATION_PROTOCOLS.md)。
- 引脚、DMA、Message RAM 与缓存策略见 [MC02_RESOURCE_MAP](MC02_RESOURCE_MAP.md)。
- 实物配置与调试入口见 [DEVELOPMENT_GUIDE](DEVELOPMENT_GUIDE.md) 和 [CALIBRATION_CHECKLIST](CALIBRATION_CHECKLIST.md)。

`reference-check` 仍编译旧 HT/LK9025（已归档到 `reference/lk9025/`）/舵机/超级电容/裁判 UI 源。DM 驱动已适配两台 J4310 并加入整车运行源。旧独立 BMI088 实现归入参考组，实际 INS 只使用 `modules/imu`。旧 GM6020/M2006 应用示例可从 Git 基线查看。

原平台验证见 [TEST_REPORT](TEST_REPORT.md)，本轮电机主动控制的调用链、验证与待实物状态见 [MOTOR_CONTROL_CHAIN](MOTOR_CONTROL_CHAIN.md)。
