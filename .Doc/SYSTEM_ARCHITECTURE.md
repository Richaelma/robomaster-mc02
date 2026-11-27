# MC02 单板运动与视觉基线

工程入口是 `Core/Src/main.c` 的 `main()`。HAL 配置时钟和外设后，`RobotInit()` 注册应用和消息，再由 `osKernelStart()` 启动 FreeRTOS。采用 `ONE_BOARD`，底盘命令和状态在 MC02 内通过消息中心传递。NUC 独立运行 `sp_vision_25` 的 `vision_preview`。

MC02 和 NUC 安装于云台。单板底盘指令仍使用底盘车体坐标，普通四全向轮按安装几何分配轮速。板载 BMI088 解算并回传 MC02 安装位置的姿态。

```mermaid
flowchart LR
    Input["手操输入 DBUS / 待验收的选手端适配"] --> Cmd["MC02 操作状态和运动命令"]
    Cmd -->|chassis_cmd| Chassis["四轮底盘应用"]
    Chassis --> Driver["底盘电机驱动 CAN1"]
    Driver -->|轮状态| Chassis
    Chassis -->|chassis_feed| Cmd
    Ref["裁判模块独立串口"] --> Status["状态与诊断"]
    Imu["BMI088 与 INS"] -->|USB CDC SeaSky 姿态| Vision["NUC vision_preview"]
    Camera["海康 USB 相机"] --> Vision
    Vision --> View["检测显示与离线诊断"]
```

## 任务和所有权

| 层或任务 | 输入、处理、输出 | 周期或触发 | 位置 |
|---|---|---|---|
| HAL 与 BSP | CubeMX 配置，外设时钟、IRQ、CAN 和 UART 分发 | 启动或中断事件 | `Core/Src/main.c:81`、`bsp/can/bsp_can.c`、`bsp/usart/bsp_usart.c` |
| INS | 读取 BMI088，四元数融合，发布诊断角度 | 任务每轮延时 1 ms，USB 提交间隔 10 ms | `application/robot_task.h:57`、`modules/imu/ins_task.c`、`modules/master_machine/master_process.c` |
| 操作输入 | UART 数据转换为最新有效手操状态，独立判断掉线 | DBUS 或 VTM 帧与软件超时 | `modules/remote/remote_control.c`、`modules/remote/vtm_operator.c` |
| 整车任务 | 操作命令、状态转换、底盘应用；`RobotCMDTask` 发布参考，`ChassisTask` 拥有轮级参考 | 每轮延时 5 ms | `application/robot.c`、`application/robot_task.h:111` |
| 电机任务 | 读取轮级参考和反馈，经 CAN 驱动提交轮命令 | 每轮延时 1 ms | `modules/motor/motor_task.c`、`modules/motor/DJImotor/dji_motor.c` |
| 设备守护 | 在线计数和设备下线诊断 | 每轮延时 10 ms | `application/robot_task.h:92`、`modules/daemon/daemon.c` |
| 裁判端口 | DMA 按实际长度喂入流式分帧，校验后更新诊断 | UART 事件，守护任务每秒更新 SWD 快照 | `modules/referee/referee_stream.c`、`modules/referee/rm_referee.c` |
| USB 设备 | 默认任务初始化 CDC，发送 INS 姿态 | USB 枚举、发送完成和周期提交 | `Core/Src/freertos.c:155`、`USB_DEVICE/App/usbd_cdc_if.c` |
| NUC | MVS 取图、OpenVINO CPU 推理、显示和只读 SeaSky | 相机帧、非阻塞串口轮询 | SPVision 工程内的 `src/vision_preview.cpp`、`io/seasky/seasky.cpp` |

调度中的延时是配置时长，实际周期还包含执行和抢占。每项硬件控制保持一个发送所有者。USB 拔出只影响遥测，人工运动的有效性只依赖本地手操和底盘自身状态。

## 操作状态

单板版从停止态启动。通过 `MC02_OPERATOR_USE_VTM` 选择一个来源。DBUS 使用 UART5，VTM 使用 USART10。底盘参数须经过台架确认，操作来源须有真实有效帧，四只轮电机须有新鲜反馈。操作设备必须先在停止挡回中，再切到运行挡维持回中，随后才接受运动命令。失联、暂停、命令更新超时或轮反馈异常进入停止态，恢复时需要重新执行上述顺序。

默认 `MC02_CHASSIS_PROFILE_CONFIRMED=0`。这一构建接受手操帧、裁判帧和遥测，同时保持底盘状态为禁止输出。它适合先检查接线、输入数据和设备身份。应用中不启动云台、发射或旧裁判 UI。PC13/PC14 对应的板载 24 V 可控电源在 GPIO 初始化时置低，5 V 逻辑接口保持供电配置。

## 模块分类

| 分类 | 结论与依据 |
|---|---|
| 可以复用 | HAL/FreeRTOS、消息中心、BMI088、CRC 和 RTT。入口分别是 `main`、`OSTaskInit`、`PubPushMessage`、`INS_Task`、`get_protocol_send_data` 和 `BSPLogInit`。 |
| 需要配置 | `robot_def.h` 管理单板、轮位、机械尺度、设备期限和控制上限。P630 实物协议与机械数据按台架读回确认。 |
| 需要适配 | `ChassisInit` 的四轮配置，`RobotCMDTask` 的手操状态；官方选手端入口需对照实际机器人端输出。 |
| 当前硬件不需要 | 双板 `CANCommInit` 分支及独立底盘 IMU，保留源码。 |
| 当前缺失 | 官方选手端实物输入验收、对应赛季完整裁判/UI 语义验收、P630 台架和底盘机械参数实测。 |
| 保持禁用 | 上电动力输出、当前阶段的云台和发射执行器初始化及周期控制、视觉到电机写入。J4310 和其他未启用执行器仅做离线资料核对。 |

## 实际工程目录

| 目录 | 审计入口 |
|---|---|
| `Core/` | `main()` 和 `SystemClock_Config()` 管启动，`stm32h7xx_it.c` 把 DMA、串口和 CAN IRQ 分发给 HAL。 `main.c` 的启动路径没有配置 IWDG。 |
| `Drivers/` | STM32H7 HAL 和 CMSIS 供 Cube 初始化与中断调用，本轮沿用原厂驱动。 |
| `Middlewares/` | CMSIS‑RTOS v1 包装调用 FreeRTOS 和 heap_4。USB 类、SEGGER RTT 和 CMSIS DSP 仍由原 Makefile 管理。 |
| `application/` | `RobotInit()` 和 `RobotTask()` 管注册和任务内调用。 `robot_def.h` 收拢硬件配置。 |
| `bsp/` | `CANRegister()` 按总线和标准 ID 注册回调，`HAL_UARTEx_RxEventCallback()` 传递 DMA 的实际接收长度。 |
| `modules/` | `DJIMotorControl()`、`PIDCalculate()`、`IMU_QuaternionEKF_Update()`、`DaemonTask()` 和 `PubPushMessage()` 提供设备、算法及消息机制。 |
| `USB_DEVICE/` | `CDC_Transmit_HS()` 提供发送；`CDC_Receive_HS()` 重挂接收缓冲。单板视觉的应用链路为姿态遥测。 |
| `.vscode/`、`Makefile` | 继续使用本地 ARM GCC 及既有调试配置，本轮产物在独立的 `build/` 子目录。 |
