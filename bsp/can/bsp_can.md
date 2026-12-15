# bsp_can

<p align='right'>原作者：neozng1@hnu.edu.cn（湖南大学跃鹿战队）</p>
<p align='right'>维护：Richaelma · 最后更新：2026-12-15</p>

<!--
基于跃鹿 CAN 服务的 MC02 静态登记与 FIFO 分发实现说明。
保留原作者及上游 MIT 版权归属；当前实现已从旧版 bxCAN/两路 CAN 更新为三路 FDCAN。
@modified_by Richaelma
@last_modified_by Richaelma
@last_modified 2026-12-15
-->

# 请注意使用CAN设备的时候务必保证总线只接入了2个终端电阻！开发板一般都有一个，6020电机、c620/c610电调、LK电机也都有终端电阻，注意把多于2个的全部断开（通过拨码）

## 概述

MC02（STM32H723VGT6）使用三路 FDCAN，当前全部配置为经典 CAN（Classic CAN）1 Mbit/s、标准 11 位数据帧、最大 8 字节。外设初始化由 CubeMX 生成的 `Core/Src/fdcan.c` 完成，CAN BSP 只负责运行期登记、接收过滤、FIFO 分发、诊断和 bus-off 恢复服务，不修改物理总线分配。

| 逻辑总线 | HAL 句柄 | RX / TX 引脚 | 当前用途 |
|---|---|---|---|
| CAN1 | `hfdcan1` | PD0 / PD1（AF9） | 四轮底盘电机 |
| CAN2 | `hfdcan2` | PB5 / PB6（AF9） | 摩擦轮与 Pitch J4310-2EC（ESC_ID 0x01） |
| CAN3 | `hfdcan3` | PD12 / PD13（AF5） | Yaw J4310-2EC（ESC_ID 0x02）与 MG4005E-i10 |

每路配置 14 个标准过滤器、两个各 4 元素的 RX FIFO、4 元素 TX FIFO，元素最大 8 B；各路标准过滤器编号独立从 0 开始。三路 Message RAM 分区互不重叠，详细地址见 [MC02 资源表](../../.Doc/MC02_RESOURCE_MAP.md)。

> 应用默认禁止输出；CAN BSP 的注册成功或总线恢复不代表执行机构已获准运动，运动联锁由上层安全与电机模块维护。

## 代码结构

- [bsp_can.h](bsp_can.h)：实例、配置、常量与诊断变量接口。
- [bsp_can.c](bsp_can.c)：静态实例池、过滤器登记、FIFO 接收分发、发送和总线恢复服务。
- 外部接口：`CANServiceInit()`、`CANRegister()`、`CANTransmit()`、`CANSetDLC()`、`CANServiceTask()`。

## 类型与容量

```c
#define CAN_MX_REGISTER_CNT 16     // 三路合计静态实例上限
#define MX_CAN_FILTER_CNT (3 * 14) // 硬件过滤器总量参考值，实际按外设分别计数
#define DEVICE_CAN_CNT 3           // FDCAN1/2/3
```

- `CAN_MX_REGISTER_CNT` 是 BSP 软件静态实例池的总容量（三路合计），不是单路容量；满载时后续 `CANRegister()` 返回 `NULL`。
- 每路实际可用过滤器数取自该外设的 `Init.StdFiltersNbr`（当前为 14），由 `CANRegister()` 逐路检查；`MX_CAN_FILTER_CNT` 仅用于表示三路总量，不参与分配。
- 实例池与过滤器索引均在启动期静态管理，运行期没有动态内存分配。

### `CANInstance`

每个注册模块长期持有并使用的实例，主要字段如下：

| 字段 | 含义 |
|---|---|
| `can_handle` | 所属 FDCAN 句柄（`&hfdcan1` / `&hfdcan2` / `&hfdcan3`） |
| `txconf` | FDCAN 发送帧头，注册时初始化为经典标准数据帧、8 B、不启用 BRS、不发 TX Event |
| `tx_id` | 发送标准 ID（0..0x7FF） |
| `tx_mailbox` | 历史字段，仅为兼容保留；当前 FDCAN 发送不通过邮箱号选择 |
| `tx_buff[8]` | 发送数据缓存，默认 DLC 为 8 B，可用 `CANSetDLC()` 调整 |
| `rx_buff[8]` | 接收数据缓存，有效长度 0..8 B |
| `rx_id` | 接收标准 ID（0..0x7FF） |
| `rx_len` | 最近一次接收的有效数据长度 |
| `can_module_callback` | 接收协议解析回调，在 CAN 接收 ISR 中执行 |
| `id` | 可选模块所有者指针，用于区分同一模块的多个实例 |

### `CAN_Init_Config_s`

传给 `CANRegister()` 的登记配置：`can_handle`、`tx_id`、`rx_id`、`can_module_callback`、`id`。

## 外部接口

### `CANServiceInit()`

- 三路 FDCAN 均由 CubeMX 在进入 `RobotInit()` 前完成 `MX_FDCANx_Init()`，BSP 不再调用 HAL 外设初始化。
- 首次需要 CAN 服务时（通常由首次 `CANRegister()`）触发；对每一路依次配置 FIFO/全局过滤、启动外设并使能通知中断。
- 某一路配置或启动失败会记录该路 `init_errors`，该路保持 `started = 0`；若启动成功后通知使能失败，会停止该外设以回滚半启动状态。后续再次调用 `CANServiceInit()` 只重试尚未启动的总线，全部三路成功后才记录完整初始化完成。
- 当前 RX FIFO 使用**阻塞模式**（`FDCAN_RX_FIFO_BLOCKING`），不是覆盖模式。原因和限制见下文“FIFO 工作模式”。

### `CANRegister(CAN_Init_Config_s *config)`

- `config == NULL`、无法识别的 `can_handle` 直接返回 `NULL`（无对应总线诊断行，不计数）。
- 校验三路合计实例容量、`rx_id`/`tx_id` 是否超出 11 位范围、该路过滤器容量，以及同一总线是否重复登记相同 `rx_id`；失败返回 `NULL` 并累计该路 `registration_errors`。
- 调用 `CANServiceInit()`；若目标总线未成功启动则返回 `NULL`（由 `init_errors` 记录）。
- 为该实例配置一个标准 ID 精确匹配的双过滤器，过滤器索引按外设独立分配；通过 `tx_id` 奇偶选择接收 FIFO（奇数进入 FIFO0，偶数进入 FIFO1），仅用于分流，不代表总线仲裁优先级。
- 只支持经典标准数据帧；扩展 ID 无法通过 11 位范围检查，远程帧由全局过滤器和接收格式检查拒绝。
- 实例地址在工程生命周期内保持稳定，登记通常在启动阶段完成，不要求运行期并发调用。

### `CANTransmit(CANInstance *instance, float timeout)`

- `instance == NULL` 或句柄无效返回 `0`。
- 发送前 `tx_buff` 写入待发数据；`timeout` 单位为 **ms**：`0` 只检查一次 TX FIFO 并尝试入队，不等待；正值在 TX FIFO 满时按时间等待。
- 总线处于 bus-off 或恢复流程未完成时直接返回 `0` 并累计 `tx_errors`。
- 返回 `1` 仅表示报文已提交到 HAL 发送 FIFO/队列，不表示总线应答成功或目标电机已收到。
- 调用周期中应避免使用超过任务周期的等待值；实时控制路径使用 `0` 避免阻塞。

### `CANSetDLC(CANInstance *instance, uint8_t length)`

- 修改实例后续发送帧的数据长度，支持 0..8 字节，通过查找表映射为 HAL DLC 编码。
- `instance == NULL` 或句柄无效时安全忽略；`length > 8` 时保持原长度并累计该路 `tx_errors`。

### `CANServiceTask()`

由 Safety 任务以 10 ms 目标周期调用：

1. 对已启动总线采样 HAL 错误计数器，更新 `tx_error_count` / `rx_error_count`。
2. 读取协议状态并统一更新 bus-off 状态与事件计数（见下文）。
3. 存在待恢复请求时，先取消旧发送请求，再停止并重启该路 FDCAN 控制器；恢复只针对控制器，不解除上层应用或电机模块的本地故障锁存，也不自动恢复运动输出。

## 接收路径与中断

```text
FDCAN 硬件过滤器
    ├── FIFO0（tx_id 奇数） ── HAL_FDCAN_RxFifo0Callback ─┐
    └── FIFO1（tx_id 偶数） ── HAL_FDCAN_RxFifo1Callback ─┤
                                                        ▼
                                                ReceiveFIFO()
                                   按 (can_handle, rx_id) 匹配静态实例
                                                        │
                                                        ▼
                                          can_module_callback(instance)
```

- `HAL_FDCAN_RxFifo0Callback()` / `HAL_FDCAN_RxFifo1Callback()` 校验句柄后记录 `MESSAGE_LOST` 通知，并调用 `ReceiveFIFO()` 清空对应 FIFO。
- 每次读取使用本地 64 B 临时缓冲，因为当前 HAL 在校验前可能按帧内 DLC 复制完整数据；BSP 随后只接受标准 ID、数据帧且 DLC ≤ 8 B 的帧，非法帧计入 `invalid_frames`。
- 接收匹配依据是 `(外设句柄, 接收 ID)`：同一总线重复 `rx_id` 在登记阶段被拒绝；不同总线可以使用相同 `rx_id` 且互不干扰。同一总线可共存不同 `rx_id`、不同字段布局的经典 CAN 协议，但 BSP 不检查上层协议字段冲突，也不支持 CAN FD 或 29 位扩展 ID。
- `can_module_callback` 在接收 ISR 中执行，应保持简短且不可阻塞；不应在回调中运行应用闭环或长临界区。
- `HAL_FDCAN_ErrorStatusCallback()` 处理 bus-off 通知；`HAL_FDCAN_ErrorCallback()` 记录 `last_hal_error` 并累计 `rx_errors`。

### 中断线路说明

当前工程没有显式调用 `HAL_FDCAN_ConfigInterruptLines()`，六个 FDCAN NVIC 入口（每路 IT0/IT1）均已按 CubeMX 配置使能。按当前 HAL 实现，若 `ILS` 保持复位默认值 0，`HAL_FDCAN_ActivateNotification()` 使能的全部通知会路由到中断线 0（IT0），IT1 入口虽然开启但不对应这些通知；不能假定 FIFO0 和 FIFO1 天然分别对应 IT0/IT1。后续如调整中断线映射，需要同步核对 `ILS`、`ILE` 和两个 NVIC 入口。

## FIFO 工作模式与 HAL 版本注意

- 仓库当前使用 STM32H7 HAL **V1.11.1**。该版本的 `HAL_FDCAN_GetRxMessage()` 在 FIFO 满且配置为覆盖模式时，将 `RXF0C.F0OM`/`RXF1C.F1OM` 右移后再与 `0x80000000` 比较，判断恒为假，导致读取索引修正分支无法进入；在满队列并发覆盖场景下可能混读不同帧的头与载荷。
- 官方 HAL 已在提交 `60a5d3cffcd3a9a29957e9e434b2aec4b4b82744`（2025-09-26）修复覆盖模式的索引计算，但本工程未整体升级 HAL。
- 为在保持现有 HAL 版本的前提下规避该路径，BSP 将 FIFO0/FIFO1 配置为**阻塞模式**：FIFO 满时硬件丢弃新到帧并置 `MESSAGE_LOST` 标志，BSP 通过中断通知累计 `rx_lost`。`rx_lost` 只统计丢失事件通知次数，不能当作精确丢帧数量；总线满载时也不能用 `rx_lost == 0` 证明没有丢失。
- 若后续确需使用覆盖模式（保留最新帧），必须升级到包含该修复的 HAL 或核对并应用官方补丁，之后同步更新本说明和相关主机测试。

## Bus-Off 状态与事件

- `bus_off` 是最近一次从 HAL 读取的硬件当前状态，由 `HAL_FDCAN_ErrorStatusCallback()` 和 10 ms `CANServiceTask()` 共同更新。
- `bus_off_events` 只在首次观测到 bus-off 上升沿时递增一次，并置恢复请求；无论中断先到还是 Safety 轮询先观测到，都通过同一个内部入口处理，并在短临界区内完成，避免两种执行顺序导致漏记或重复计数。
- 恢复完成后再次进入 bus-off 会重新计数；`bus_off_events` 是历史事件累计，不会因恢复清除，供电机驱动和安全模块锁存故障使用。
- 当前恢复逻辑不自动解除应用层/电机本地故障锁存，也不自动恢复运动。

## 诊断变量

`mc02_can_diagnostics[0..2]` 每行对应 CAN1/2/3，均在 Ozone 中直接观察。字段含义和统计口径如下：

| 字段 | 统计口径 |
|---|---|
| `registration_errors` | `CANRegister()` 失败累计：实例池/过滤器容量不足、ID 超范围、同总线重复 RX ID、HAL 过滤器配置失败；总线未启动返回 `NULL` 不计入，无效句柄不归属具体总线 |
| `init_errors` | `CANServiceInit()` 单路失败累计：FIFO/全局过滤配置、HAL 启动或通知使能失败；后续重试失败继续累加 |
| `tx_errors` | 发送拒绝/失败累计：bus-off 或恢复中拦截、TX FIFO 无空位且超时、HAL 入队失败，以及 `CANSetDLC()` 长度大于 8 |
| `rx_errors` | `HAL_FDCAN_GetRxMessage()` 读取失败次数加上 `HAL_FDCAN_ErrorCallback()` 回调次数；后者包含 HAL 报告的总线与协议错误，不限于接收 |
| `rx_frames` | 通过格式检查（标准数据帧、DLC 0..8）的接收帧累计；在匹配登记实例前递增，包含未匹配 RX ID 的帧 |
| `rx_lost` | FIFO `MESSAGE_LOST` 中断通知次数；多帧丢失可能合并为一次通知，不等同精确丢帧数 |
| `invalid_frames` | HAL 成功读出但 ID 类型非标准、为远程帧或 DLC 大于 8 的帧累计 |
| `bus_off_events` | 观测到 bus-off 进入（上升沿）的累计次数；ISR 或轮询先观测均只计一次，恢复后再次进入重新计数 |
| `recovery_attempts` | 处于待恢复状态时 `CANServiceTask()` 进入恢复分支的周期次数（包含 Stop/Start 重试等待），不是 Stop/Start 调用次数，也不代表成功恢复次数 |
| `last_hal_error` | 最近一次 `HAL_FDCAN_ErrorCallback()` 看到的 `hfdcan->ErrorCode` 快照 |
| `tx_error_count` | 最近一次 `CANServiceTask()` 从 HAL 读取的硬件发送错误计数 TEC 快照 |
| `rx_error_count` | 最近一次 `CANServiceTask()` 从 HAL 读取的硬件接收错误计数 REC 快照 |
| `started` | 该路完成配置、启动和通知使能后为 1；失败保持 0，等待后续 `CANServiceInit()` 重试 |
| `bus_off` | 最近一次 ISR/Safety 轮询观测到的硬件 bus-off 状态 |

补充说明：

- `rx_frames` 在匹配实例前递增，因此它表示“格式有效的接收帧数”，不是某个模块成功解析的报文数；未登记 ID 不会调用任何回调。
- `bus_off_events` 是历史事件，`bus_off` 是当前状态，两者用途不同。
- 硬件 TEC/REC 由 10 ms 服务采样，只表示最近一次采样快照，不是总线错误累计次数。

## 注意事项

- 终端电阻、线束和收发器电气特性不在本 BSP 范围内；独立通信台架验收时仍需按总线上 2 个终端电阻检查。
- 默认构建不主动驱动执行机构；NUC 诊断接收和只收配置只用于观察，不直接驱动电机。
- [Application](../../application) 或 [Motor](../../modules/motor) 模块的错误锁存和恢复流程不由本文件替代；CAN 控制器恢复后仍需按各应用的安全流程人工确认。
- 旧版 bxCAN/两路 CAN 的文档内容保留在 Git 历史（如 `6c2f74b:bsp/can/bsp_can.md`），当前以本页与三路 FDCAN 源码为准。
