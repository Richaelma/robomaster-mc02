<!-- @file README.md；整车工程总入口。
Copyright (c) 2026 Richaelma（本项目新增文档内容）。
@last_modified_by Richaelma
@last_modified 2026-12-15
根MIT与第三方权利不变，见第20节。 -->
# RoboMaster MC02 Robot Framework

GHOST-MANTA 单 MC02 整车电控工程，基于湖南大学 RoboMaster 跃鹿 MC02 框架增量开发。本文是当前工程的总入口，功能基线为 `bb80ccc`。维护者：**Richaelma**。

首次阅读建议按“硬件 → 启动与任务 → 电机控制 → 配置与测试”的顺序。修改某项功能时，可直接查阅 [RoboMaster MC02 文件修改导航表](.Doc/FILE_MODIFICATION_GUIDE.md)。

默认配置禁止电机输出。当前已完成代码接入和离线验证，电机 ID、方向、零位、PID、协议量程及 IMU 安装仍需按本车确认，尚未进行实车联调。`synthetic` 类镜像只用于软件验证。

| 阅读主题 | 对应章节 |
|---|---|
| 认识整车与目录 | [1 项目介绍](#1-项目介绍)、[2 硬件](#2-整车硬件架构)、[3 分层](#3-软件整体分层架构)、[4 目录](#4-工程目录说明) |
| 理解运行和收发 | [5 启动](#5-系统启动流程)、[6 调度](#6-freertos-任务调度)、[7 CAN](#7-can-通信架构)、[8 电机](#8-六个控制对象的电机架构) |
| 修改业务与算法 | [9 底盘](#9-底盘控制模块)、[10 云台](#10-云台控制模块)、[11 发射](#11-发射机构模块)、[12 数据传递](#12-motormanager-和-messagecenter)、[13 INS与算法](#13-ins-与算法模块) |
| 配置、验证与维护 | [14 安全诊断](#14-safety-和-diagnostics)、[15 外部通信](#15-裁判系统与-nuc-通信)、[16 配置](#16-配置文件说明)、[17 构建测试](#17-编译与测试)、[18 开发](#18-后续开发指南)、[19 限制](#19-当前已知限制)、[20 版权](#20-版权和项目维护说明) |

## 1. 项目介绍

平台为 **MC02 / STM32H723VGT6，Cortex-M7**，当前 Cube 时钟配置为480 MHz。工程使用现有 STM32H7 HAL、CMSIS、FreeRTOS及CMSIS-RTOS封装，主构建入口为 GNU Make 和 `arm-none-eabi-gcc`。本地已用 Arm GNU 14.2.Rel1 验证，编辑和调试可使用仓库现有 VS Code、Ozone 配置。

软件包含四轮全向底盘、双摩擦轮、MG拨弹、双轴J4310云台、BMI088与四元数EKF、人工输入、裁判接收、USB CDC遥测及必要的安全诊断。继续使用跃鹿 BSP、PID、消息中心和设备实例，不增加通用对象管理系统或每电机线程。

“代码已实现”“离线测试通过”“实物参数已确认”“实车联调通过”是四种不同状态。本工程目前满足前两项的软件验证范围，后两项以现场标定和验收记录为准。详细证据见 [电机控制链路报告](.Doc/MOTOR_CONTROL_CHAIN.md)，上一阶段平台验收保留在 [TEST_REPORT](.Doc/TEST_REPORT.md)。

## 2. 整车硬件架构

| 总线或接口 | 硬件 | 功能 |
|---|---|---|
| CAN1 | 4 × M3508 + P630 | 四轮全向底盘，轮端使用已确认的原装P19传动 |
| CAN2 | 2 × M3508 + P630 | 左右摩擦轮，当前设计为无减速箱转子直驱 |
| CAN2 | J4310-2EC（ESC_ID 0x01） | Pitch云台 |
| CAN3 | J4310-2EC（ESC_ID 0x02） | Yaw云台 |
| CAN3 | MG4005E-i10 双编码器CAN版 | 拨弹机构 |
| SPI2 | BMI088 | 云台刚体的角速度、加速度和温度 |
| TIM3 CH4 | BMI088加热器 | 标定确认后才允许温控 |
| USB CDC | NUC | 姿态、诊断和基础字节收发 |
| UART5 / USART10 | DBUS / VTM | 构建时选择一种人工输入 |
| USART1 | 裁判系统 | UART/DMA流式接收 |

MC02、BMI088和NUC均在云台侧，云台与底盘通过12路导电滑环连接。具体通道、电气容量、终端电阻和线序按实物接线表核对，不从软件总线名称推断。**底盘没有独立IMU**。

```mermaid
flowchart LR
  subgraph 云台侧
    MC[MC02 / STM32H723]
    IMU[BMI088] -->|SPI2| MC
    NUC[NUC] <-->|USB CDC| MC
  end
  MC <-->|CAN1，经既定滑环连接| BASE[四轮 M3508 + P630]
  MC <-->|CAN2| FR[左右摩擦轮 P630]
  MC <-->|CAN2| PITCH[Pitch J4310-2EC]
  MC <-->|CAN3| YAW[Yaw J4310-2EC]
  MC <-->|CAN3| MG[MG4005E-i10]
```

冻结句柄见 [board_config.h](config/board_config.h)，引脚、DMA、IRQ、Message RAM及缓存约定见 [MC02_RESOURCE_MAP](.Doc/MC02_RESOURCE_MAP.md)。D-cache保持关闭，两路受控24 V输出默认低电平。

## 3. 软件整体分层架构

六层按职责划分，实际目录仍沿用跃鹿工程。Services、Algorithms和Devices共同位于 `modules/`，全向轮运动学因绑定当前底盘结构放在 `application/chassis/`。

| 层级 | 真实目录 | 主要职责 |
|---|---|---|
| Application | `application/` | 人工目标、底盘、云台和发射机构业务 |
| Services | `modules/safety/`、`diagnostics/`、`daemon/`、`message_center/` | 故障联锁、统计、设备超时和应用消息 |
| Algorithms | `modules/algorithm/`、`application/chassis/omni_kinematics.*` | PID、滤波、四元数、EKF和全向轮运动学 |
| Devices | `modules/motor/`、`imu/`、`remote/`、`referee/`、`master_machine/` | 各设备协议、反馈和控制参考接口 |
| BSP | `bsp/` | CAN、UART/RS485、SPI、I2C、PWM、GPIO、ADC、Flash、DWT和日志 |
| HAL / RTOS | `Core/`、`Drivers/`、`Middlewares/`、`USB_DEVICE/` | Cube外设初始化、硬件驱动、内核与USB栈 |

```mermaid
flowchart TD
  APP[Application：目标与控制逻辑] --> DEV[Devices：电机与外部设备]
  APP --> ALG[Algorithms：PID / 运动学 / 四元数]
  APP <--> SVC[Services：消息 / 安全 / 诊断]
  DEV --> ALG
  DEV --> BSP[BSP：实例注册与收发]
  BSP --> HAL[HAL / CMSIS / FreeRTOS]
```

驱动负责字节和设备状态，应用负责控制逻辑。MotorManager只保存通用反馈，不替代各协议驱动，也不统一所有设备的内部实现。

## 4. 工程目录说明

```text
basic_framework_mc02/
├── application/       robot.c、robot_task.c与cmd/chassis/gimbal/shoot应用
├── config/            实物参数、协议选择和调度目标
├── modules/           设备驱动、算法与基础服务
├── bsp/               MC02外设访问与实例注册
├── Core/              Cube生成的main、外设、IRQ和FreeRTOS接入
├── Drivers/           STM32 HAL、CMSIS及DSP组件
├── Middlewares/       FreeRTOS、USB和RTT等第三方组件
├── USB_DEVICE/        CDC应用与USB板级接入
├── tests/             主机回归、有限硬件替身和fixtures合成参数
├── bench/j4310/       独立J4310只收诊断镜像
├── bench/mg4005/      独立MG4005E-i10台架验证镜像（默认只读）
├── reference/lk9025/  旧LK9025参考归档（仅参考编译）
├── tools/             PC侧虚拟MC02、帧检查和回放工具
├── .Doc/              当前项目文档及保留的上游历史资料
├── .github/workflows/ 固件与主机回归的CI配置
├── Makefile           当前构建源列表、配置目标和链接入口
└── LICENSE            继承的根MIT许可，第三方组件另保留各自许可
```

| 需要理解或修改的内容 | 核心文件与入口 |
|---|---|
| 初始化和任务 | [robot.c](application/robot.c)、[robot_task.c](application/robot_task.c) |
| 用户配置 | [motor_config.h](config/motor_config.h)、[imu_config.h](config/imu_config.h)、其余 `config/` 头文件 |
| 设备与基础服务 | `modules/motor/`、`modules/imu/`、`modules/safety/` 等，先读对应头文件的单位和调用约束 |
| MCU外围配置 | `Core/Src/`及 `Basic_Framework_MC02.ioc`；BSP收发语义见 `bsp/` |
| 软件验证 | [run_offline_tests.py](tests/run_offline_tests.py)、[firmware.yml](.github/workflows/firmware.yml) |
| 实物联调 | [标定清单](.Doc/CALIBRATION_CHECKLIST.md)、[开发指南](.Doc/DEVELOPMENT_GUIDE.md)、[联调顺序](.Doc/DEVELOPMENT_ROADMAP.md) |

`Makefile` 的 `C_SOURCES` 是整车实际运行源。`REFERENCE_SOURCES` 中的旧LK9025、HT、舵机、旧裁判UI和旧独立BMI088等仅作参考编译，不代表已经接入整车。

## 5. 系统启动流程

实际入口见 [Core/Src/main.c](Core/Src/main.c)，顺序如下。

```text
复位 / 启动文件 / C运行库
  → main()
  → HAL_Init() → SystemClock_Config()
  → MX_*_Init()：GPIO、DMA、ADC、SPI、TIM、UART、三路FDCAN、I2C等
  → BSPADCStart()：启动ADC原始量DMA
  → RobotInit()：暂时屏蔽中断，完成模块和设备注册
      → BSPInit()：DWT和日志
      → RobotCMDInit()：所选人工输入、底盘命令发布与反馈订阅
      → RefereeInit()：USART1接收注册
      → ChassisInit()：按配置选择受保护驱动、只收或禁用
      → MotorFeedbackInit()：固定设备身份检查、可选CAN2/CAN3只收注册（CAN2摩擦轮/Pitch，CAN3 Yaw/MG）
      → GimbalInit() → ShootInit()：确认配置后注册主动设备，保持停止
      → 检查注册/系统故障；失败时恢复中断并返回
      → OSTaskInit()：创建INS、Motor、Robot、Safety、Telemetry
      → 恢复中断
  → MX_FREERTOS_Init()：创建Default任务等内核对象
  → osKernelStart()：任务开始运行
      → StartINS() 首先调用 INS_Init()，随后进入 INS_Task() 周期
      → StartDefaultTask() 初始化USB设备，随后休眠
```

设备注册在调度器启动前完成，避免接收中断访问未登记的实例。`INS_Init()`实际在INS任务第一次运行时执行，需要SPI采样、延时和重力初始化；它不在 `RobotInit()` 中调用。任务已创建不代表IMU已可用，Gimbal姿态模式必须检查INS新鲜度、安装确认和零偏确认。

## 6. FreeRTOS 任务调度

| 任务 | 配置目标周期 | CMSIS优先级 | 声明栈深度，32位字 | 主要职责 |
|---|---:|---|---:|---|
| INS | 1 ms | AboveNormal | 1024 | BMI088采样、安装校正、EKF和INS发布 |
| Motor | 1 ms | Normal | 384 | P630速度环、MG分频收发、J4310 MIT发送及驱动联锁 |
| Robot | 5 ms | Normal | 512 | `RobotCMDTask → ChassisTask → GimbalTask → ShootTask` |
| Safety | 10 ms | Normal | 384 | `CANServiceTask → DaemonTask → BuzzerTask → MotorFeedbackTask`，看门狗及定期统计 |
| Telemetry | 10 ms | BelowNormal | 384 | 通常发送SeaSky姿态，每1 s优先发送一次诊断帧 |
| Default | 初始化后1000 ms休眠 | Normal | 128 | 初始化USB CDC设备，然后 `osDelay(1000)` |

五个业务任务由 [OSTaskInit](application/robot_task.c) 创建，使用 `vTaskDelayUntil` 保持相对固定的释放时刻，超期时跳过积压周期。INS优先级较高，是为了持续更新角速度与姿态；Robot负责较慢的目标和应用计算，Motor独立保持驱动更新，不把CAN发送频率绑定到上层命令产生频率。

1 ms是Motor任务目标，不表示每台电机均每1 ms发帧：MG默认5 ms分频，J4310当前配置为1 ms，Gimbal串级PID在Robot的5 ms周期计算。传感器内部输出速率、CPU执行耗时、CAN/USB实际速率和任务抖动必须实测。统计入口和栈口径见 [RTOS_TASK_DESIGN](.Doc/RTOS_TASK_DESIGN.md)。

## 7. CAN 通信架构

三路外设均使用经典CAN标准数据帧。句柄对应由 `board_config.h` 固定，节点ID、回复ID、协议量程和匹配总线波特率的确认由 `motor_config.h` 管理。

```mermaid
flowchart TD
  INIT[ChassisInit / ShootInit / GimbalInit] --> REG[各协议Init → CANRegister]
  REG --> CAN[MC02经典CAN]
  CAN --> IRQ[HAL_FDCAN_RxFifo0/1Callback]
  IRQ --> RX[ReceiveFIFO：按句柄和反馈ID分发]
  RX --> DEC[P630 / MG / DM接收与解码]
  DEC --> MM[MotorManagerPublish：原始帧、SI量与有效位]
  MM --> APP[Robot任务：应用目标与控制计算]
  APP --> REF[驱动参考：deg/s、输出轴rad/s/rad或Nm]
  REF --> MOTOR[MotorControlTask：PID或设备控制帧]
  MOTOR --> TX[CANTransmit → HAL_FDCAN_AddMessageToTxFifoQ]
  TX --> CAN
```

| 总线 | 初始化位置 | 接收/解析 | 控制及发送 |
|---|---|---|---|
| CAN1 | `ChassisInit → DJIMotorInitP630Wheel` | `DecodeDJIMotor`，反馈ID为 `0x200+ID` | 全向轮目标 → MCU速度PID → `0x200`四轮电流组帧 |
| CAN2 P630 | `ShootInit → InitFriction → DJIMotorInitP630Speed` | 同P630解析，各自发布左右槽位 | 两路独立转速PID，ID1..4用 `0x200`，ID5..8用 `0x1FF`；与Pitch共享CAN2 |
| CAN2 Pitch | `GimbalInit → DMMotorInit` | `DecodeDMFeedback → DmFeedbackDecode`，RX=MST_ID（待读回） | `DMMotorControl`，TX=ESC_ID 0x01，FC/FD及MIT帧 |
| CAN3 Yaw | `GimbalInit → DMMotorInit` | `DecodeDMFeedback → DmFeedbackDecode`，RX=MST_ID（待读回） | `DMMotorControl`，TX=ESC_ID 0x02，FC/FD及MIT帧 |
| CAN3 MG | `ShootInit → MGInit`（通信参数有效即登记，运动参数完整才允许输出） | `Receive → LKMGFeedbackDecodeVersion` | `MGTask`只读轮询或主动88/A2/A4/81，版本显式236或240，双编码器独立字段未公开 |

`CANRegister()`登记BSP实例、回调和硬件过滤器，MotorManager则是静态九槽反馈表，二者职责不同。只收构建由 `MotorFeedbackInit()` 或底盘只收入口登记，不参与主动控制；`MC02_CAN2_FEEDBACK_ONLY` 覆盖摩擦轮与Pitch，`MC02_CAN3_FEEDBACK_ONLY` 覆盖Yaw与MG。同一总线重复RX ID由BSP拒绝，不同总线相同RX ID互不干扰。P630、MG和J4310的帧布局各异，不能直接替换解码器。字节说明、版本差异及参考来源见 [MOTOR_CONTROL_CHAIN](.Doc/MOTOR_CONTROL_CHAIN.md) 与 [MG_PROTOCOL_RESEARCH](.Doc/MG_PROTOCOL_RESEARCH.md)。

## 8. 六个控制对象的电机架构

这里按六个控制对象介绍，其中底盘对象包含四台电机，整车合计九台。

| 控制对象 | 初始化 → 应用参考 → Motor输出 | 控制分工 |
|---|---|---|
| 底盘四轮 | `ChassisInit → UpdateWheelDrive → DJIMotorSetRef → DJIMotorControl` | 运动学输出转子deg/s，MCU速度PID输出电流计数，P630内部闭电流环 |
| 左摩擦轮 | `ShootInit → ShootTask → DJIMotorSetRef/Enable/Stop → DJIMotorControl` | 左路RPM目标乘6转deg/s，独立速度PID和槽位停机 |
| 右摩擦轮 | 同左路，使用独立实例、方向、增益和限幅 | 共享组帧也不会因单路停机清掉另一路槽位 |
| MG拨弹 | `MGInit → ShootTask → MGSetSpeed/SetPosition → MGTask` | MCU换算输出轴目标并执行保护，MG内部执行速度/位置闭环；只填ID/版本先只读查询 |
| Yaw J4310 | `DMMotorInit(CAN3) → GimbalTask → DMMotorSetMITCommand → DMMotorControl` | MCU角度环和速度环输出电机输出轴扭矩，MIT的kp/kd为0 |
| Pitch J4310 | `DMMotorInit(CAN2)`，同Yaw，独立Master ID、PID、方向、零点和限位 | 与Yaw成批提交参考，关键轴故障时两轴停止 |

以上路径均有代码和离线覆盖。真正的控制效果仍等待电机协议/内部限制读回、机械标定和实车验证。MG 的 0x92/R 是电机侧角推导的输出轴坐标，不能等同于辅助编码器独立测量；0x90/0x94 仅作只读原始诊断。逐电机初始化、接收、反馈、打包和BSP函数矩阵见 [完整调用链](.Doc/MOTOR_CONTROL_CHAIN.md)。

## 9. 底盘控制模块

[RobotCMDTask](application/cmd/robot_cmd.c) 读取构建选择的VTM或DBUS。有效输入经过来源代次、停止选择、回中和运行确认，生成底盘坐标命令 `vx/vy/wz`，通过 `chassis_cmd` 发布。默认未确认底盘参数时，允许速度上限为零。

[ChassisTask](application/chassis/chassis.c) 订阅命令，使用 [OmniKinematics](application/chassis/omni_kinematics.c) 将车体速度投影到四个实际轮位。车体x向前、y向左，绕z逆时针为正；输入为mm/s、rad/s，输出为转子deg/s，超速时四轮同比缩放。反向解算接口 `OmniBodyVelocity()` 可从方向一致的转子速度估计车体速度，当前没有据此实现完整里程计。

`DJIMotorControl()` 在Motor任务使用现有PID计算电流计数，填入P630分组帧。任一底盘轮失联、P630故障、bus-off事件、参考超时或提交失败会禁止同组四轮输出。反馈恢复后仍需人工在线、停止回中解除锁存，再重新选择运行。底盘不把云台IMU当作自身航向源。

## 10. 云台控制模块

[GimbalInit](application/gimbal/gimbal.c) 校验两轴实物配置、PID、PMAX/VMAX可观测范围及扭矩限制，登记两台J4310和控制器，初始化不发使能。`GimbalSetCommand()` 只复制上层周期目标，`GimbalTask()` 每5 ms读取一致的电机/INS快照，计算两轴参考，再由Motor任务发送。

| 模式 | 目标意义 | 前置条件 |
|---|---|---|
| `GIMBAL_ZERO_FORCE` | 两轴停止，可请求清本地故障 | 清除仍要满足各驱动条件，不自动清设备故障 |
| `GIMBAL_FREE_MODE` | `yaw_rad/pitch_rad` 为机械关节角rad | 两轴机械和电机配置有效，不强制依赖IMU |
| `GIMBAL_GYRO_MODE` | 目标是INS参考系标准ZYX姿态角rad | INS新鲜、安装/零偏已确认、串联轴向与零位已确认 |

机械坐标为 `joint = direction × (motor_position - zero) / external_ratio`。`motor_position`已是J4310协议输出轴角，`external_ratio`只计电机输出轴到关节的额外传动，不重复除内部减速。

BMI088在云台上。安装四元数先将传感器向量旋转到已确认的云台刚体坐标；INS四元数描述该测量刚体到重力参考系的旋转。姿态模式计算 `q_current⁻¹ × q_target` 的短弧旋转误差，再投影到当前Yaw/Pitch轴。当前运动学假定Yaw在前、Pitch在后，Yaw轴在刚体坐标中随Pitch转动。

角度PID给出关节速度，速度PID根据编码器关节速度给出J4310输出轴扭矩。旋转基座补偿使用：

```text
omega_base_est = gyro_body - yaw_axis * yaw_joint_rate - pitch_axis * pitch_joint_rate
joint_rate_ref = angle_PID + rate_feedforward - dot(omega_base_est, joint_axis)
```

这是由云台IMU和两关节反馈推导的基座角速度估计，未引入独立底盘姿态。`DMMotorControl()` 先发FC，确认其后真实status=1再发MIT；当前MIT只使用扭矩前馈，kp/kd=0，停止发FD。机械角度、关节速度和扭矩限制仍有效。无磁力计的绝对偏航基准与漂移需要现场确认。

## 11. 发射机构模块

[ShootInit](application/shoot/shoot.c) 创建左右P630速度实例及单个MG实例。`ShootSetCommand()` 提交上层目标，`ShootTask()` 每5 ms处理目标期限、启停和状态；具体协议全部留在驱动。

| 命令字段 | 单位及作用 |
|---|---|
| `shoot_mode` | `SHOOT_OFF/SHOOT_ON`，整组应用请求 |
| `friction_enable_mask` | bit0左、bit1右，可独立启停 |
| `friction_rpm[2]` | 应用正方向的M3508转子RPM，应用乘6传给速度环 |
| `loader_mode` | `LOAD_STOP/LOAD_SPEED/LOAD_POSITION` |
| `loader_speed_rad_s` | MG输出轴rad/s，驱动按方向和减速比换算电机侧 |
| `loader_position_rad` | MG输出轴相对配置机械零点的rad |
| `clear_fault` | 仅 `SHOOT_OFF` 接受，清本地锁存后仍需新的目标 |

上层在已配置的控制路径中构造 `Shoot_Ctrl_Cmd_s`，周期调用 `ShootSetCommand(&command)`；云台同理由 `GimbalSetCommand(&command)` 提交。默认 `RobotCMDTask` 尚未给这两个接口绑定遥控键位，NUC也没有调用它们。

`ShootReadFeedback()` 提供配置/在线/应用请求掩码、实际RPM、拨弹速度与位置有效位、设备开启状态和故障。MG只填CAN ID与协议版本即登记只读诊断并轮询0x9A/0x9C/0x92/0x94/0x90；运动参数完整后才允许输出。`enabled` 是9A设备ON状态，81零扭矩停止后可能仍为ON；应用当前控制请求看 `enabled_mask`。A4位置命令要求机械范围有效且先收到新鲜0x92，并使用电机内部maxTorque；普通停止用81，不用可能清圈数的80。

当前状态管理是基本启停、期限和故障，不含弹速标定表、单发/连发时序、自动热量调度或比赛策略。目标工作RPM与拨弹行程由实物确定。

## 12. MotorManager 和 MessageCenter

[motor_manager.h](modules/motor/motor_manager.h) 定义静态九槽设备表 `mc02_motors`，设备身份由配置编译生成：四轮=CAN1、摩擦轮/Pitch=CAN2、Yaw/MG=CAN3。驱动通过 `CANRegister()` 登记收发实例，接收回调通过 `MotorManagerPublish(bus, feedback_id, &feedback)` 更新对应槽位；总线号由驱动实际绑定的CAN句柄确定，没有额外的动态MotorManager注册函数。

`configured`表示身份字段有效，不代表已获输出授权；`isolated`表示当前主动应用未完整接入；`online`只表示最近收到帧。`capabilities`是协议能力，`feedback.valid`才表示当前快照中哪些物理量可解释。`MotorManagerRead(device, now, timeout)`返回副本，过期时清返回副本的有效位。读取或发布整份结构时，MCU调用方按接口约定屏蔽中断，时间与数据要在同一短临界区采样。

[MessageCenter](modules/message_center/message_center.h) 使用静态话题与订阅者池，初始化时注册，运行时复制数据：

```text
RobotCMDInit：PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s))
ChassisInit ：SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s))
RobotCMDTask：PubPushMessage(pub, &command)
ChassisTask ：SubGetMessage(sub, &command)
反馈方向    ：Chassis发布"chassis_feed"，RobotCMD订阅
```

发布/订阅同一话题的结构大小必须一致。`QUEUE_SIZE=1`，新消息覆盖尚未读取的旧消息，适合实时参考，不是保证每条消息都处理的事件队列。`SubGetMessage()`消费一次；消息内容按值复制，结构体内的指针不会深拷贝。Gimbal/Shoot当前使用直接Setter复制命令，没有虚构的消息话题。

## 13. INS 与算法模块

| 模块/入口 | 输入 → 输出 | 单位和坐标约定 |
|---|---|---|
| `BMI088_Read` | SPI寄存器 → 加速度、角速度、温度和时间戳 | m/s²、rad/s、°C；零偏由配置确认 |
| `INS_Init / INS_Task` | BMI088样本与实际dt → EKF、快照和遥测姿态 | 安装未确认时为传感器诊断，确认后为云台刚体坐标 |
| `IMU_QuaternionEKF_Update` | 三轴角速度、加速度、dt → 单位四元数和偏置估计 | dt为秒，q为 `{w,x,y,z}` |
| `QuaternionRotate / QuaternionInverseRotate` | q与向量 → 正向/逆向旋转向量 | q表示源坐标到目标坐标的旋转；向量单位不变 |
| `QuaternionFromEuler / QuaternionToEuler` | 标准ZYX角 ↔ 四元数 | rad，Yaw绕Z、Pitch绕Y、Roll绕X |
| `PIDCalculate / PIDCalculateWithDt` | 同单位的目标和测量 → 控制量 | 前者取DWT dt，后者显式传秒；增益单位由当前控制环决定 |
| `ControlLowPass / ControlRamp` | 信号、RC或变化率、dt → 平滑参考 | RC/dt为秒，变化率为信号单位/秒 |
| `EncoderUnwrapUpdate` | 单圈计数 → 连续角 | 输出rad，采样间位移须小于半圈 |
| `OmniMotorTargets / OmniBodyVelocity` | 车体速度 ↔ 四轮转子速度 | mm/s、rad/s ↔ deg/s |

`INSReadSnapshot()` 原子复制后检查10 ms新鲜度；控制方还要检查安装和零偏确认位。初始化只尝试一次，SPI或数值失败不刷新有效姿态，加热会停止。温控参数及TIM3 compare限幅有独立确认位。

保留的 `attitude_t`、旧 `QuaternionToEularAngle` 和SeaSky字段使用**度制、Pitch=X、Roll=Y、Yaw=Z**，新Gimbal用 `control_math.h` 的标准ZYX弧度接口，不能混用。传感器输出速率、偏航漂移、安装外参和采样时延仍需实测。详细说明见 [CONTROL_ALGORITHMS](.Doc/CONTROL_ALGORITHMS.md)。

## 14. Safety 和 Diagnostics

[Safety](modules/safety/safety.h) 分开处理系统严重故障与底盘四轮联锁。严重故障包括注册、任务创建、内存、栈、断言和关键任务心跳超时，正常清除方式是复位；底盘轮故障由在线人工停止回中解除。CAN2摩擦轮逐槽保护，MG/DM在各自驱动按所属总线锁存故障，由停止状态的显式请求清本地锁存。

`CANServiceTask()`在Safety任务查询错误计数并恢复bus-off，恢复前取消旧待发请求；恢复总线不会自动恢复运动。`MotorEmergencyStop()`覆盖P630零电流、MG81和DM FD，watchdog/fatal均调用此入口。

Safety任务在启动2 s后启用IWDG，Motor/Robot心跳超过100 ms时锁存并尝试急停，异常时停止喂狗。约8.2 s仅为标称LSI下的看门狗估算，不是实测复位时间。总线不可用或内核故障时，非阻塞停止帧只能尽力入队，各电机自身的通信超时和机械停止行为必须实测。

[Diagnostics](modules/diagnostics/diagnostics.h) 保存任务周期数、执行时间、最大抖动、超期、心跳和栈最低余量。Ozone常用变量包括 `mc02_safety`、`mc02_motors`、`mc02_can_diagnostics`、`mc02_task_diagnostics`、`mc02_operator_debug`、堆余量和固件来源字符串。完整联锁与恢复约束见 [SAFETY_DESIGN](.Doc/SAFETY_DESIGN.md)。

## 15. 裁判系统与 NUC 通信

裁判链路为 `USART1 DMA/IDLE → RefereeRxCallback → RefereeStreamFeed → RefereeDataDecode`。流解析负责分包、粘包、CRC和重同步，业务层显式使用RMUC 2027 V1.0.0布局。应用通过 `RefereeReadData()` 读取数据与有效位，功率上限、缓冲能量和电源状态已解析，尚未形成动态功率分配器。

NUC走USB CDC：INS通过 `VisionSetAltitude()` 更新姿态，Telemetry调用 `VisionSend()` 发送22 B SeaSky `0x0002`；通常最短10 ms，1 s诊断时隙发送42 B独立MC02版本帧。USB未枚举、发送忙或样本过期时跳过，共享发送缓冲在IN完成前保持有效。OUT端重装接收缓冲并统计字节/包数。

**NUC视觉目标到 `GimbalSetCommand()` 的完整链路尚未接通**。当前USB OUT不会把收到的字节直接变成执行器参考，基础通信和应用Setter接口不能视为自动瞄准已完成。字段、CRC、版本和PC虚拟MC02工具见 [COMMUNICATION_PROTOCOLS](.Doc/COMMUNICATION_PROTOCOLS.md)。

## 16. 配置文件说明

| 文件 | 管理范围 | 修改依据及输出影响 |
|---|---|---|
| [board_config.h](config/board_config.h) | 冻结CAN/UART外设句柄 | 按硬件方案维护，不凭软件需要重新分配接口 |
| [motor_config.h](config/motor_config.h) | ID、方向、传动、机械范围、PID、量程、限流和主动/只收开关 | 电机工具读回及机械台架确认；直接决定是否允许运动 |
| [imu_config.h](config/imu_config.h) | 安装四元数、零偏、加速度比例、温控及样本期限 | 本车标定；影响姿态模式与加热输出 |
| [communication_config.h](config/communication_config.h) | 人工来源、USART10波特率、裁判布局、超时及USB间隔 | USART10初始化直接引用波特率宏，其他UART在Cube维护；均须与设备一致 |
| [robot_config.h](config/robot_config.h) | 五任务目标周期、RTT与受控电源配置声明 | 根据执行耗时和现场需求评估；周期调整影响控制与期限 |

所有配置均为编译期配置，修改后重新编译。可按需求选择人工来源、诊断和日志开关；任务周期及期限不是机械标定值，但仍需依据真实时序调整。ID、方向、零点、减速比、PMAX/VMAX/TMAX、电流比例、PID和机械限位不能凭经验填充。

零值/确认位0表示UNCONFIGURED，确认位不能代替有效参数。J4310配置名 `*_TORQUE_LIMIT_NM` 指协议TMAX量程，实际应用允许扭矩另由 `MC02_GIMBAL_TORQUE_LIMITS_NM` 管理。P630电流原始计数和安培、转子RPM和deg/s、MG电机侧和输出轴坐标必须区分。带载轮径需复核已有CAD名义值。`MC02_IMU_ACCEL_LPF_RC_S`是当前未接入运行链路的预留宏，受控电源配置宏也不自动打开GPIO。逐项依据见 [CALIBRATION_CHECKLIST](.Doc/CALIBRATION_CHECKLIST.md)。

## 17. 编译与测试

需要GNU Make、Arm GNU工具链和Python；主机测试还需要原生GCC，可选SPVision兼容测试需要G++。Windows可把下表的 `make` 换为 `mingw32-make`。工具链bin加入PATH，或使用 `make GCC_PATH=工具链bin路径`。

| 命令 | 用途 |
|---|---|
| `make -j8` | 常规ARM ELF/HEX/BIN，当前未配置状态保持禁止输出 |
| `make diagnostic` | 明确关闭底盘驱动/只收开关的诊断构建；其余设备仍服从各自配置 |
| `make chassis-feedback` | CAN1按ID1..8只收，建立轮位映射，不发轮电流 |
| `make synthetic` | 使用底盘合成参数验证主动底盘编译分支 |
| `make actuators-synthetic` | 使用两份fixture同时链接九电机主动代码 |
| `make reference-check` | 编译未接入整车的保留参考源（含 `reference/lk9025/`），不生成整车参考镜像 |
| `python tests/run_offline_tests.py` | 29种主机配置及协议工具检查，无需连接实物 |

常规输出为 `build/Basic_Framework_MC02.elf`；其他目标使用各自子目录，调试工程 [h723ozone.jdebug](h723ozone.jdebug) 指向常规ELF。修改编译宏后换用新的 `BUILD_DIR`，避免混用旧对象。

```sh
make BUILD_DIR=build/passive EXTRA_DEFS="-include tests/fixtures/passive_motors_profile.h"
make BENCH=j4310 EXTRA_DEFS="-include tests/fixtures/j4310_bench_profile.h"
make BENCH=mg4005 BUILD_DIR=build/mg4005-bench EXTRA_DEFS="-DMC02_MG_BENCH_CAN_ID=1u -DMC02_MG_BENCH_PROTOCOL_VERSION=240u"
make RTT=1 BUILD_DIR=build/rtt
make BUILD_DIR=build/dbus EXTRA_DEFS="-DMC02_OPERATOR_USE_VTM=0"
```

**所有使用 `tests/fixtures/` 的镜像都含合成身份或参数，不能直接用于实车。** 独立只收台架说明见 [bench/j4310/README](bench/j4310/README.md)；MG 最小台架（默认只读，运动模式需显式参数）见 [bench/mg4005/README](bench/mg4005/README.md)。本轮 CAN 拓扑调整后仍通过 29 项主机配置/协议检查及相应 ARM 构建，协议研究和实物步骤见 [MG协议研究](.Doc/MG_PROTOCOL_RESEARCH.md)。

## 18. 后续开发指南

| 需要修改的功能 | 优先查看的文件 | 注意事项 |
|---|---|---|
| 人工操作映射 | [robot_cmd.c](application/cmd/robot_cmd.c)、[operator_state.h](application/cmd/operator_state.h) | 保留停止回中、来源代次和掉线重新确认 |
| 底盘控制 | [chassis.c](application/chassis/chassis.c)、[omni_kinematics.c](application/chassis/omni_kinematics.c) | mm/s、rad/s到转子deg/s；四轮整体联锁 |
| 云台控制 | [gimbal.c](application/gimbal/gimbal.c) | 关节与INS目标不能混用，安装/轴向确认后再用姿态模式 |
| 发射机构 | [shoot.c](application/shoot/shoot.c) | 左右RPM独立；MG普通停止不清圈数 |
| 电机参数 | [motor_config.h](config/motor_config.h) | 实机读回和标定，禁止套参考车数值；MG只填ID/版本先只读，参数齐全后输出 |
| IMU参数/采样 | [imu_config.h](config/imu_config.h)、[ins_task.c](modules/imu/ins_task.c) | 旋转方向、零偏、单位和新鲜度 |
| 任务周期/优先级/栈 | [robot_config.h](config/robot_config.h)、[robot_task.c](application/robot_task.c) | 周期宏与任务创建分开维护，调整后测耗时和余量 |
| 电机协议 | [dji_motor.c](modules/motor/DJImotor/dji_motor.c)、[mg_motor.c](modules/motor/LKmotor/mg_motor.c)、[dmmotor.c](modules/motor/DMmotor/dmmotor.c) | 按厂家版本核对，不跨协议复用布局 |
| CAN底层 | [bsp_can.c](bsp/can/bsp_can.c) | IRQ接收不能阻塞，控制发送使用timeout0 |
| 数学与控制器 | [controller.c](modules/algorithm/controller.c)、[control_math.c](modules/algorithm/control_math.c) | 统一输入输出单位，dt为秒 |
| 安全管理 | [safety.c](modules/safety/safety.c)、[motor_task.c](modules/motor/motor_task.c) | 区分系统故障、底盘四轮及设备自身锁存 |
| 裁判/NUC | [rm_referee.c](modules/referee/rm_referee.c)、[master_process.c](modules/master_machine/master_process.c)、`USB_DEVICE/App/` | 保留CRC、版本和USB缓冲所有权，不直接接入视觉执行器命令 |

更完整的核心函数、配置入口与影响范围见 [文件修改导航表](.Doc/FILE_MODIFICATION_GUIDE.md)。现场顺序是断电核线、只收核对、单设备限流标定，再逐项验证失联/急停，最后验证组合控制。实物烧录和运行需要现场授权，本轮整理不执行。

## 19. 当前已知限制

- MG电机端18位、减速机端14位的物理用途已核对；V2.40公开0x20主副编码器对齐及关联参数，但没有独立两端实时原始角CAN字段。当前0x92/R为电机角推导坐标，0x90/0x94仅只读原始诊断，不实现猜测性双编码器融合。
- J4310实际型号/固件、MIT模式、PMAX/VMAX/TMAX及内部电流/扭矩限制待逐台读回。
- BMI088安装、零偏、比例、温控与采样时序待本车标定，底盘不存在独立IMU数据源。
- 电机ID、方向、零点、PID、机械限位和负载参数待确认，真实电机控制效果、停车距离及滑环转动丢包待实车验证。
- NUC视觉目标到Gimbal控制尚未接通，遥控到Shoot/Gimbal的键位映射、完整发射策略也未实现。
- 动态功率分配、完整底盘里程计和轨迹规划尚未实现；已有裁判数据不等同这些业务已完成。
- 任务周期、CPU负载、运行时堆/栈最低余量、设备内部超时和总线恢复行为尚需现场测量。

## 20. 版权和项目维护说明

项目维护者为 **Richaelma**。项目新增原创代码与文档注明 `Copyright (c) 2026 Richaelma`，适用仓库现有许可范围；继承或修改的上游文件保留其作者、原始版权和许可，仅增加本项目维护说明。原始历史日期不改成新的创作日期。

根 [LICENSE](LICENSE) 保留 `Copyright (c) 2024 LitzJ` 的MIT文本，未改写、未替换。它不覆盖第三方组件独立许可，也不表示整个仓库均为单一作者原创。

| 来源/组件 | 许可及维护原则 |
|---|---|
| 跃鹿MC02与基础框架 | 保留现有MIT及NeoZeng等作者声明；原始入口为 [MC02仓库](https://gitee.com/hnuyuelurm/basic_framework_mc02) 与 [基础框架](https://github.com/HNUYueLuRM/basic_framework) |
| Wang Hongxi等原作者的PID、Kalman与四元数EKF | 保留源码原作者、日期和声明，新增说明不冒充原创 |
| STM32 HAL与CMSIS | 保留 `Drivers/` 中ST/Arm版权和组件许可，分别见 [HAL许可](Drivers/STM32H7xx_HAL_Driver/LICENSE.txt)、[CMSIS许可](Drivers/CMSIS/LICENSE.txt) |
| FreeRTOS | 保留内核MIT及原作者声明，见 [组件许可](Middlewares/Third_Party/FreeRTOS/Source/LICENSE) |
| STM32 USB与SEGGER RTT | 保留组件自有条款，见 [USB许可](Middlewares/ST/STM32_USB_Device_Library/LICENSE.txt) 和 [RTT源码声明](Middlewares/Third_Party/SEGGER/RTT/SEGGER_RTT.c) |
| P630固件、UIC、其他GPL参考 | 本工程仅用于协议研究，未移植GPL实现；不能据参考资料把本工程文件改标为其作者或反向删除许可 |

实际阅读的固定提交、源文件、协议文档与许可记录见 [UPSTREAM_REFERENCES](.Doc/UPSTREAM_REFERENCES.md)。原README的历史说明与致谢保留在 [UPSTREAM_README](.Doc/UPSTREAM_README.md)，其中旧硬件示例不作为当前配置依据。

维护时先核对文件来源：本项目原创文件使用准确的 `@file/@brief`、版权、`@last_modified_by Richaelma`及实际修改日期；上游文件保留原有声明，增加 `@modified_by Richaelma` 和实际日期。说明职责、坐标、单位和改动影响，避免逐行翻译代码。协议、参数或控制行为改变时补对应验证与 `.Doc/CHANGELOG.md` 记录，文档/注释变更保持可单独审查。
