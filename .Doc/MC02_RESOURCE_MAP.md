# MC02 板级资源与联调分配

主控为 STM32H723VGT6（LQFP100，Cortex-M7）。芯片规格上限为 550 MHz，本工程 CubeMX 配置为 480 MHz 内核、240 MHz HCLK，编译目标为 `STM32H723xx`。本文区分 **PCB 已引出、固件已初始化、应用已使用** 三种状态。`PA9` 等是 MCU 管脚名称，`P13` 等是原理图连接器编号。板卡丝印和实际版本以手上的板为准。[ST 芯片规格](https://www.st.com/en/microcontrollers-microprocessors/stm32h723vg.html) · [达妙板卡资料与 V1.1 手册](https://github.com/dmBots/DM-MC02/tree/master/manual) · [达妙原理图](https://github.com/dmBots/DM-MC02/blob/master/drawings/2d/schematics/CtrBoard-H7_V1.0-240124.pdf) · [工程时钟](../Basic_Framework_MC02.ioc#L810) · [编译目标](../Makefile#L202)

## 本次联调分配

| 功能 | 分配 | 默认状态 |
| --- | --- | --- |
| 四轮 M3508 底盘 | FDCAN1，板上 CAN1 | 默认禁止输出。独立 `MC02_CHASSIS_FEEDBACK_ONLY=1` 构建可读电调反馈。 |
| Yaw、Pitch | FDCAN3，板上 CAN3 | 两只 J4310-2EC，整车控制禁用，保留独立监听。 |
| 两只无减速箱 M3508 / P630 | FDCAN2，板上 CAN2 | 硬件已确认，控制禁用，ID 待读回。 |
| MG4005E-i10 V3 CAN 版 | FDCAN2，板上 CAN2 | 与两只 P630 共用总线，只读反馈可选，控制禁用。 |
| 两路 RS485 | P4 / USART2、P5 / USART3 | 通用备用，无电机绑定。 |
| 裁判状态 | USART1 | 单板接收裁判诊断。[系统架构](SYSTEM_ARCHITECTURE.md) |
| 本地遥控器备用 | UART5 RX，板上 DBUS/SBUS 接口 | 保留大疆 DBUS，构建时选 `MC02_OPERATOR_USE_VTM=0`。 |
| 人工操作输入 | USART10，原理图 P15 | 默认 VT03/VT13 格式，正式图传或透明串口传输均经相同解析器。 |
| NUC 只读遥测 | 原生 Type-C USB CDC | 当前默认链路，固件以 10 ms 最小间隔发送姿态。 |
| 摄像头图像 | 摄像头与 NUC 间的图像通道 | 上位机处理图像，MC02 资源表只分配低带宽状态数据。 |

## CAN 总线

Cube 配置的三路 FDCAN 都使用经典 CAN 和 8 字节数据区。CAN 内核时钟 120 MHz，标称预分频 3，每位 `1 + 29 + 10` 个时间量子，得到 **1 Mbit/s**。BSP 按总线句柄和帧 ID 分发接收回调。初始化三个控制器会占用各自的硬件资源，是否有应用流量由模块注册决定。[FDCAN 配置](../Core/Src/fdcan.c#L32) · [CAN 内核时钟](../Basic_Framework_MC02.ioc#L835) · [BSP 接收分发](../bsp/can/bsp_can.c#L268)

| 外设 | MCU RX / TX | PCB 引出 | 应用状态 |
| --- | --- | --- | --- |
| FDCAN1 | PD0 / PD1 | CAN1，原理图 P2 | 四轮底盘的现有总线。 |
| FDCAN2 | PB5 / PB6 | CAN2，原理图 P3 | 两只 P630 加 MG4005E，整车控制禁用，可选只收诊断。 |
| FDCAN3 | PD12 / PD13 | CAN3，原理图 P12，扩展座也有该总线 | 两只 J4310-2EC，整车禁用，两处引出共享同一总线。 |

首次注册 CAN 设备时，BSP 以正常模式启动三路控制器。CAN1 只收构建没有应用发送帧，控制器仍会正常应答 CAN 帧。J4310 台架在独立镜像使用 CAN3 总线监视模式。 [达妙原理图](https://github.com/dmBots/DM-MC02/blob/master/drawings/2d/schematics/CtrBoard-H7_V1.0-240124.pdf) · [底盘初始化](../application/chassis/chassis.c) · [接口配置](../application/robot_def.h)

## UART、RS485 与 USB

串口参数为当前 Cube 生成值。UART5 在 9 位字长配置中占用一位偶校验，实际数据格式为 8E1，接收使用板上的反相路径。这里的 `TTL` 仅描述板级信号类型，接口旁边的 5 V 供电脚与串口信号电平是两项独立规格。[UART 配置](../Core/Src/usart.c#L53) · [达妙原理图](https://github.com/dmBots/DM-MC02/blob/master/drawings/2d/schematics/CtrBoard-H7_V1.0-240124.pdf)

| 外设 | MCU 管脚 | PCB 引出 | 当前生成参数 | 应用使用或余量 |
| --- | --- | --- | --- | --- |
| USART1 | TX PA9，RX PA10 | 专用串口 P10 | 115200，8N1 | 裁判状态接收。 |
| USART2 | TX PD5，RX PD6，DE PD4 | RS485 P4，`485_A2/B2` | 921600，8N1 | 无应用绑定。DMA2 S0 RX、S1 TX。 |
| USART3 | TX PD8，RX PD9，DE PB14 | RS485 P5，`485_A1/B1` | 921600，8N1 | 无应用绑定。DMA1 S6 RX、S1 TX。 |
| UART5 | RX PD2（Cube 也分配 PC12 TX，HAL 仅启用 RX） | 反相 DBUS/SBUS 接口 P6 | 100000，8E1，RX | 当前解码大疆 DBUS。 |
| UART7 | TX PE8，RX PE7 | 专用 TTL 口 P13 | 921600，8N1 | 无应用绑定，候选备用串口。有 UART IRQ，当前无 DMA。 |
| UART8 | TX PE1，RX PE0 | 24 针用户扩展座，TX 17、RX 15 | 115200，8N1 | 无应用绑定，候选扩展串口。 |
| UART9 | TX PD15，RX PD14 | 24 针用户扩展座，TX 9、RX 11 | 115200，8N1 | 扩展口，无应用绑定。 |
| USART10 | TX PE3，RX PE2 | 专用 TTL 口 P15 | 默认 921600，8N1 | VT03/VT13 格式输入；波特率集中于 `MC02_OPERATOR_BAUD_RATE`。 |
| USB OTG HS | DM PA11，DP PA12 | 原生 Type-C J1 | 内置 PHY，全速 USB，CDC | 默认 NUC 姿态遥测。`HS` 是控制器命名，实际配置为 `PCD_SPEED_FULL`。 |

USART2/3 经过板上的 RS485 收发器。UART8/9 有 DMA 配置，当前 Cube 和 HAL 生成代码没有启用对应 UART IRQ。USB CDC 由默认任务初始化，姿态遥测固定走该接口。[`.ioc` 引脚与 NVIC](../Basic_Framework_MC02.ioc#L516) · [串口 DMA 接收](../bsp/usart/bsp_usart.c#L28) · [USB 初始化](../Core/Src/freertos.c#L155) · [遥测发送](../modules/master_machine/master_process.c)

VTM 解析器使用模式、暂停、WASD、Q/E 和摇杆是否归中。21 字节帧及 14 ms 发送周期按本地 VT03/VT13 手册核对。CRC 算法和线序按大疆官网随附 C 例程验证，低字节在前。例程使用反射算法，和 PDF 对 CRC 参数的文字描述有出入。透明无线模块必须支持所选波特率及足够低的链路时延，实际能力待模块型号和台架验证。临时电脑程序发送官方格式，正式选手端仍通过官方图传设备接入。[大疆附带的 CRC 例程](https://rm-static.djicdn.com/tem/17348/Example_Code_for_Data_Frame_and_Validation.c) · [VTM 解析实现](../modules/remote/vtm_operator.c) · [离线测试](../tests/test_vtm_operator.c)

P4 和 P5 的编号为原理图连接器编号。原理图第 5 页显示，P4 经 U5 接 USART2，P5 经 U6 接 USART3。两路 DE 在 HAL 里均配置为高有效，表中波特率属于 MC02 当前生成值，连接设备的实际参数由对应资料确认。USART BSP 已注册设备可在 Ozone 查看 `error_count` 和重新接收前保存的 `last_error`。 [本地原理图](<../../dm-mc02/2D图纸/原理图/CtrBoard-H7_V1.0-240124.pdf>) · [HAL 串口配置](../Core/Src/usart.c#L270)

通用半双工发送使用 `USARTTryRS485Send`，沿用硬件 DE、TX DMA 和既有 Receive-to-Idle RX DMA。不绑定应用。当前主机测试覆盖发送状态、接收回调和错误恢复，DE 和真实回包时序留待台架测量。 [BSP 接口](../bsp/usart/bsp_usart.h) · [离线测试](../tests/test_rs485_usart.c)

## SPI、I2C、ADC、定时器与 GPIO

| 资源 | MCU 与板端 | 当前状态 |
| --- | --- | --- |
| SPI1 | SCK PB3，MOSI PD7。LCD 控制线为 PE15 CS、PD10 DC。 | 初始化为 30 Mbit/s 主机发送模式。应用未启用 LCD 路径，属于预留资源。 |
| SPI2 | SCK PB13，MOSI PC1，MISO PC2_C。BMI088 加速度计与陀螺仪片选在 PC0、PC3_C。 | 板载 BMI088 使用 3.75 Mbit/s SPI2，当前姿态任务主动读取并作四元数 EKF。PE10/PE12 标为两路中断输入，当前姿态采样是轮询路径。 |
| I2C2 | SCL PB10，SDA PB11。板卡资料中可见于 LCD 与用户扩展。 | 7 位地址模式已初始化，占用 RX/TX DMA。未发现本次联调的应用调用链。 |
| ADC1 | PC4 通道 4、PA5 通道 19。 | 配置 16 位、两通道和循环 DMA，应用未启动 ADC 采样流程。 |
| TIM1 | CH1 PE9、CH3 PE13，外部 PWM 排针。 | 已生成 PWM 配置，当前没有应用注册这些通道。 |
| TIM2 | CH1 PA0、CH3 PA2，外部 PWM 排针。 | 已生成 PWM 配置，当前没有应用注册这些通道。 |
| TIM3 | CH4 PB1，板载。 | BMI088 加热控制，姿态初始化时启动。 |
| TIM12 | CH2 PB15，板载。 | 蜂鸣器，现有诊断资源。 |
| TIM23 | 片上定时器，不需要外部管脚。 | HAL 1 ms 时基。FreeRTOS 的调度时基使用 SysTick。 |
| DWT | Cortex-M7 周期计数器，不需要外部管脚。 | 按 480 MHz 配置，供任务执行耗时和时间戳使用。 |
| OCTOSPI2 | IO0 PD11、IO1 PB0、IO2 PA3、IO3 PA1、CLK PB2、NCS PE11。 | 初始化板载 W25Q64JV 外部 Flash（64 Mbit，8 MiB）。当前链接脚本没有把程序段或运行时堆指向它。 |
| SWD | PA13 SWDIO、PA14 SWCLK，板上 SWD 接口。 | 保留。PB3 已配置成 SPI1 SCK，不能同时作为 SWO 使用。 |

外围证据见 [SPI](../Core/Src/spi.c#L41)、[I2C](../Core/Src/i2c.c#L42)、[ADC](../Core/Src/adc.c#L47)、[定时器引脚](../Core/Src/tim.c#L288)、[IMU 初始化](../modules/imu/ins_task.c#L81)、[蜂鸣器](../modules/alarm/buzzer.c#L14)、[HAL 时基](../Core/Src/stm32h7xx_hal_timebase_tim.c#L45)、[DWT](../bsp/bsp_init.h#L16)、[外部 Flash](../Core/Src/octospi.c#L53) 与 [SWD 的 Cube 配置](../Basic_Framework_MC02.ioc#L582)。

PC13、PC14 是高电平有效的两路可控电源使能，本次联调默认拉低。PC15 属于独立的 5 V 使能。PC5、PB12 配置为摄像头控制线，PA8 为 MCO1，PA15 为按键输入。LCD、相机和电源使能均按现有板级归属保留。[GPIO 初始化](../Core/Src/gpio.c#L43) · [信号名](../Core/Inc/main.h#L54) · [达妙原理图第 3 页](https://github.com/dmBots/DM-MC02/blob/master/drawings/2d/schematics/CtrBoard-H7_V1.0-240124.pdf)

## DMA 与中断预算

DMA1、DMA2 各八个 Stream，目前在 Cube 中均已分配。这个占用表反映生成配置，未启用的上层设备也可能占着一个 Stream。使用新的 DMA 外设前，先选定需要保留的旧配置，再核对 DMAMUX 请求和中断入口。[Cube DMA 请求](../Basic_Framework_MC02.ioc#L25) · [DMA 中断初始化](../Core/Src/dma.c#L40)

| Stream | DMA1 | DMA2 |
| --- | --- | --- |
| 0 | ADC1 | USART2 RX |
| 1 | USART3 TX | USART2 TX |
| 2 | I2C2 RX | USART1 TX |
| 3 | I2C2 TX | USART1 RX |
| 4 | UART9 RX | USART10 RX |
| 5 | UART9 TX | USART10 TX |
| 6 | USART3 RX | UART8 TX |
| 7 | UART5 RX | UART8 RX |

NVIC 是 `NVIC_PRIORITYGROUP_4`。已启用的 FDCAN、DMA、串口、I2C2 EV、USB IRQ 主要使用抢占优先级 5，TIM23、SysTick、PendSV 使用 15。FreeRTOS 的 `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` 为 5。若中断里要调用 FreeRTOS，应使用对应 `...FromISR` 接口，并遵守该优先级阈值。USB CDC 当前关闭 USB 控制器 DMA。[NVIC 配置](../Basic_Framework_MC02.ioc#L516) · [FreeRTOS 中断优先级](../Core/Inc/FreeRTOSConfig.h#L114) · [USB 控制器](../USB_DEVICE/Target/usbd_conf.c#L327)

## Flash、RAM 与任务栈

芯片的 564 KiB RAM 包括可配置分配给 ITCM 或 AXI 的共享部分和备份 RAM。当前 GNU 链接脚本明确声明 368 KiB RAM，标准程序段实际只放入 128 KiB 的 AXI RAM。后续若需要更多大缓冲区，应先为目标 RAM bank 显式添加段布局，并核对 DMA 可达性，再单独验证。[ST 存储架构](https://www.st.com/en/microcontrollers-microprocessors/stm32h723vg.html) · [链接脚本](../STM32H723VGTx_FLASH.ld#L52)

| 链接区域 | 起址 | 声明容量 | 基线用途 |
| --- | --- | --- | --- |
| Flash | `0x08000000` | 1 MiB | 固件、常量、`.data` 的装载映像。 |
| AXI RAM（`RAM`） | `0x24000000` | 128 KiB | `.data`、`.bss`、FreeRTOS heap_4 数组和链接器的堆栈保留区。 |
| DTCMRAM | `0x20000000` | 128 KiB | 当前无输出段。 |
| ITCMRAM | `0x00000000` | 64 KiB | 当前无输出段。 |
| RAM_D2 | `0x30000000` | 32 KiB | 当前无输出段。 |
| RAM_D3 | `0x38000000` | 16 KiB | 当前无输出段。 |

基线提交 `7e3005b` 使用 ARM GNU GCC 14.2.1 编译。链接器报告 Flash 已用 **108,100 B（10.31%）**，剩 **940,476 B**。AXI RAM 布局已用 **88,008 B（67.14%）**，剩 **43,064 B**。根据 map 文件，布局占用包含 `.data` 1,240 B、`.bss` 45,808 B、链接脚本为 C 库堆和主栈各保留 20 KiB。`.bss` 已包含 25 KiB 的 FreeRTOS `ucHeap`，因此无需重复扣除。这里的剩余字节数是静态链接结果，动态堆空闲量和任务栈最低水位需要在目标固件运行时观察。[GCC 链接目标](../Makefile#L285) · [链接布局](../STM32H723VGTx_FLASH.ld#L135) · [FreeRTOS 堆配置](../Core/Inc/FreeRTOSConfig.h#L62) · [C 库堆边界](../Core/Src/sysmem.c#L53)

基线采用 FreeRTOS heap_4 和 1 kHz 调度 tick。CMSIS-RTOS 包装层把 `osThreadDef` 中的栈参数传给 `xTaskCreate()`。在本目标上 1 个 `StackType_t` 为 4 B。下表是基线声明值，动态任务从 FreeRTOS heap_4 中分配栈和任务控制块，Idle 和 Timer 各有静态栈。[任务定义](../application/robot_task.h#L36) · [默认任务与静态任务](../Core/Src/freertos.c#L81) · [CMSIS 包装层](../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS/cmsis_os.c#L190) · [heap_4 构建源](../Makefile#L94)

| 任务 | 基线栈深度（32 位字） | 字节 |
| --- | ---: | ---: |
| 姿态解算 | 1024 | 4096 |
| 电机调度 | 256 | 1024 |
| 离线检测与报警 | 128 | 512 |
| 机器人命令与应用调度 | 1024 | 4096 |
| 裁判 UI | 512 | 2048 |
| 默认任务与 USB 初始化 | 128 | 512 |
| Idle | 128（静态） | 512 |
| Timer | 256（静态） | 1024 |

前六项基线动态任务栈合计 12,288 B，另外还有每个动态任务的控制块和对齐开销。应用配置改变任务创建条件时，按实际启动的任务重新核算。[启动与创建顺序](../Core/Src/main.c#L127) · [FreeRTOS 定时器配置](../Core/Inc/FreeRTOSConfig.h#L91)

单板 MVP 关闭旧 UI，动态任务声明栈合计 10,240 B。`MC02_DEBUG_RTT=1` 时，守护任务每秒采样 INS、电机、整车及守护任务的历史最低未用栈字数，通过 `mc02_*_stack_margin_words` 在 SWD 下观察。实际余量需在工作负载中测量。

普通全向轮默认诊断镜像链接占用 Flash 94,764 B（9.04%），AXI RAM 86,648 B（66.11%），当前 AXI RAM 布局余 44,424 B。合成参数覆盖轮驱动和 VTM 的编译检查占用见 [变更记录](CHANGELOG.md)。
