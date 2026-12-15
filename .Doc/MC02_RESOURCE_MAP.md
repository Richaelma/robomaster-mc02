<!-- @file MC02_RESOURCE_MAP.md；本项目文档。
Copyright (c) 2026 Richaelma.
@last_modified_by Richaelma
@last_modified 2026-12-15
适用现有仓库许可；文内引用和第三方声明保持各自归属。 -->
# MC02 硬件资源与 BSP

硬件基线为单块 MC02、STM32H723VGT6，源配置为 `Basic_Framework_MC02.ioc`。下表描述代码配置，物理接线、外设时序与电气性能等待实物核对。

## 接口分配

| 接口 | MCU 引脚 | 用途与当前配置 |
| --- | --- | --- |
| CAN1 | RX PD0、TX PD1 | 四只底盘 M3508 P19 / P630，1 Mbit/s 经典 CAN |
| CAN2 | RX PB5、TX PB6 | 两只无减速箱 M3508 / P630 与 Pitch J4310-2EC（ESC_ID 0x01） |
| CAN3 | RX PD12、TX PD13 | Yaw J4310-2EC（ESC_ID 0x02）与 MG4005E-i10 |
| USART1 | PA9、PA10 | 裁判系统，115200、8N1 |
| USART2 | PD5、PD6、DE PD4 | P4 RS485 备用，921600、8N1、硬件高有效 DE |
| USART3 | PD8、PD9、DE PB14 | P5 RS485 备用，921600、8N1、硬件高有效 DE |
| UART5 | RX PD2 | DBUS，100000、8E1、仅接收 |
| USART10 | PE3、PE2 | 人工 VTM 输入，当前 921600、8N1，集中配置波特率 |
| UART7 | PE8、PE7 | 备用，921600、8N1，当前没有 DMA |
| UART8 | PE1、PE0 | 扩展备用，115200、8N1，有 DMA 与 UART IDLE IRQ |
| UART9 | PD15、PD14 | 扩展备用，115200、8N1，有 DMA 与 UART IDLE IRQ |
| USB OTG HS | PA11、PA12 | Type-C CDC，内部 PHY、全速，连接 NUC |
| SPI2 | PB13、PC1、PC2_C | BMI088，SCK 3.75 MHz，CS 为 PC0 / PC3_C |
| SPI1 | PB3、PD7 | LCD / 扩展，当前发送模式，SCK 30 MHz |
| I2C2 | PB10、PB11 | 备用，7 位地址，RX / TX DMA |
| ADC1 | PC4 CH4、PA5 CH19 | 16 位双通道原始采样 |
| TIM3 CH4 | PB1 | BMI088 加热 |
| TIM12 CH2 | PB15 | 蜂鸣器 |
| TIM1 | CH1 PE9、CH3 PE13 | 外部 PWM 备用 |
| TIM2 | CH1 PA0、CH3 PA2 | 外部 PWM 备用 |
| SWD | PA13、PA14 | DAPLink / Ozone |

BMI088、MC02 和 NUC 位于云台层，安装旋转和机械零位通过标定确认。底盘反馈来自轮速。CAN1 通过滑环到达底盘，滑环线序、终端电阻、转动中通信与失联停车行为须在实车验收。

## FDCAN Message RAM

三路保留经典 CAN、1 Mbit/s。FDCAN 内核时钟为 120 MHz，名义分频 3，时间段 29 / 10，SJW 1，自动重发关闭。每路分配 14 个标准过滤器、两个各 4 元素的 RX FIFO、4 元素 TX FIFO，最大 8 字节。

每个消息占 2 个头字与 2 个数据字，每路占用 `14 + 4×4 + 4×4 + 4×4 = 62` 个 32 位字。

| 实例 | 起始字偏移 | 结束字偏移，开区间 | 实际占用字节 |
| --- | --- | --- | --- |
| FDCAN1 | 0 | 62 | 248 |
| FDCAN2 | 0x406，即 1030 | 1092 | 248 |
| FDCAN3 | 0x812，即 2066 | 2128 | 248 |

最高结束位置为共享 RAM 的第 8512 字节，低于 10240 字节上限。各路分区互不重叠。HAL 的 `MessageRAMOffset` 单位为 32 位字，计算已按本仓库 HAL 的地址推导实现核对。 [ST FDCAN 应用说明](https://www.st.com/content/st_com/en/technical-documents/an5348-introduction-to-fdcan-peripherals-for-stm32-mcus-stmicroelectronics_asset/chunk-002-topic-an5348-implementation-can-fd.html)

冻结句柄在 `config/board_config.h`：Yaw 与 Pitch 分开定义独立 CAN 句柄，MG 绑定 CAN3。CAN BSP 使用固定 16 个设备实例，同一物理总线重复 RX ID、容量超限与 HAL 注册失败返回 `NULL`；不同总线可使用相同 RX ID。各路实际过滤器容量取自 HAL 配置，错误计数可观察 `mc02_can_diagnostics[0..2]`。接收中断排空 FIFO，以 64 字节临时缓存承接 HAL 数据，再验证经典 CAN 长度。

10 ms 的 `CANServiceTask()` 采样错误计数，在 bus-off 事件后发起控制器恢复。`bus_off_events` 保留历史事件，底盘故障由安全服务锁存。控制器恢复后仍需人工停止、回中与重新使能。

## DMA 与中断

| DMA 流 | 分配 |
| --- | --- |
| DMA1 S0 | ADC1，半字、循环 |
| DMA1 S1 / S6 | USART3 TX / RX |
| DMA1 S2 / S3 | I2C2 RX / TX |
| DMA1 S4 / S5 | UART9 RX / TX |
| DMA1 S7 | UART5 RX |
| DMA2 S0 / S1 | USART2 RX / TX |
| DMA2 S2 / S3 | USART1 TX / RX |
| DMA2 S4 / S5 | USART10 RX / TX |
| DMA2 S6 / S7 | UART8 TX / RX |

DMA 流均由一个外设独占。UART Receive-to-Idle 使用普通 DMA，完成回调解析本轮字节并重新挂接，半传输中断关闭。UART8 / UART9 已补 UART IRQ。UART7 当前可使用 HAL 阻塞 / 中断接口，接入 DMA 接收前需通过 CubeMX 分配可用资源。

通信、USB、DMA 中断优先级为 5，HAL 时基 TIM23 与 RTOS 系统调度为 15。FreeRTOS 的 `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` 为 5。

当前 D-cache 和 I-cache 均关闭，`.ioc` 保持该设置。DMA 缓冲区、C 堆与 FreeRTOS 堆位于 AXI SRAM，DMA1 / DMA2 可访问。启用 D-cache 时须同时配置非缓存 DMA 区或进行 32 字节缓存行维护，并重新验证通信和 ADC。 [ST AN4839](https://www.st.com/resource/en/application_note/an4839-level-1-cache-on-stm32f7-series-and-stm32h7-series-stmicroelectronics.pdf)

ADC 在外设初始化后、`RobotInit()` 前启动校准与循环 DMA，避免关闭中断时等待 HAL 时基。128 个半字缓冲分为两个半区，每通道平均 32 次。`BSPADCRead()` 返回原始计数、时间戳、有效位和错误计数，100 ms 无更新使快照失效。电压、电流和功率换算所需参数按实际 PCB 标定。

## 存储与时基

| 区域 | 起始地址 | 链接区域容量 |
| --- | --- | --- |
| 内部 Flash | 0x08000000 | 1 MiB |
| ITCM | 0x00000000 | 64 KiB |
| DTCM | 0x20000000 | 128 KiB |
| AXI SRAM | 0x24000000 | 128 KiB |
| SRAM1 / SRAM2 | 0x30000000 | 32 KiB |
| SRAM4 | 0x38000000 | 16 KiB |
| W25Q64JV | OCTOSPI2 | 8 MiB，备用存储 |

最终链接占用和 FreeRTOS 堆预算见 `TEST_REPORT.md`。FreeRTOS 堆位于 `.bss`，统计 RAM 时计入一次。动态任务栈和 TCB 从该堆分配，运行时查看 Diagnostics 的最小空闲堆与任务栈水位。

HAL 时基为 TIM23，RTOS tick 为 1 kHz，DWT 按 480 MHz 初始化。DWT 64 位累计计数通过短临界区更新，至少每 8.95 s 读取一次以捕获 CYCCNT 回绕，周期任务持续读取。

内部 Flash BSP 已适配 H723 单 Bank、8 个 128 KiB 扇区与 32 字节 Flash word 编程。末尾写入缓冲补 `0xFF`，擦写接口保护当前固件镜像。持久化参数前需在链接脚本预留完整扇区，当前固件没有自动擦写流程。

## 默认值与调试

PC13 / PC14 的两路 24 V 受控输出默认低电平。PC15 的 5 V 使能保留板卡启动配置。Fatal HAL 错误将 24 V 输出拉低，设置 `mc02_hal_fatal_error`，调试器连接时进入断点，随后等待复位。

UART 实例保留 `error_count`、`last_error`、`rx_start_errors`、`tx_errors`，`USARTReadErrorCount()` 提供总计快照。SPI / I2C 实例保留最近 HAL 状态和错误计数。SPI 完成与错误路径释放片选，繁忙时保留 `HAL_BUSY`。GPIO、PWM、SPI、I2C、CAN、UART 注册使用静态存储，失败返回 `NULL`。RTT 使用 `NO_BLOCK_SKIP`。

Message Center 使用 12 个话题、12 个订阅者和每订阅者最大 255 字节的静态载荷区。发布和读取以短临界区复制完整数据，满队列保留新消息。Daemon 采用静态实例池，初始等待计数与反馈重载计数分别生效。

已验证项目以 `TEST_REPORT.md` 为准。bus-off 恢复、电源引脚、DMA 连续运行、Flash 擦写、ADC 比例和外设时序等待台架验证。
