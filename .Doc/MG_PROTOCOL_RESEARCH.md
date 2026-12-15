<!-- @file MG_PROTOCOL_RESEARCH.md；MG4005E-i10 协议、双编码器研究与驱动交付记录。
Copyright (c) 2026 Richaelma.
@last_modified_by Richaelma
@last_modified 2026-12-15
适用现有仓库许可；文内引用和厂家资料保持各自归属。 -->
# MG4005E-i10 CAN 协议与双编码器研究/驱动交付

核对日期：2026-12-15。本次只进行资料研究、代码重构、主机协议验证和 ARM 交叉编译；没有烧录、上电、使能电机或操作实物。原始资料保持只读。

## 1. 结论摘要

- 实物型号按工程任务书为 **MG4005E-i10 v3 双编码器 CAN 版**。硬件由**电机端 18 位单圈绝对值主编码器**和**减速机/输出端 14 位单圈绝对值辅助编码器**组成；电机内部自带驱动器和电流/速度/位置闭环。
- 厂家明确说明辅助编码器提供减速机输出端单圈绝对位置，断电后无需找零。V2.40 固件还提供 `0x20`“减速机编码器与电机编码器对齐”命令和主副编码器关联参数，说明厂家内部已保存并对齐两路编码器关系。
- **CAN 协议没有公开“电机端原始角 + 输出端辅助编码器角”两路独立实时查询命令或字段**。`0x90` 是一个“模组编码器值”（原始/修正处理形式），`0x9C` 是单个经减速比修正/归一化的编码器位置字段，`0x92` 是电机侧多圈角，`0x94` 是范围与减速比相关的单圈角。不能把它们命名为两个独立编码器，也不能据此声称实现了齿隙补偿或双编码器融合。
- MCU 不重复实现电流环/速度环/位置环或猜测性双编码器融合；优先使用电机内部原生闭环。驱动使用经过减速比和方向换算的 `0x92/R` 作为输出轴位置反馈，`0x90/0x94` 只作只读原始诊断保存。
- 协议版本必须显式配置为 **236 或 240**，默认 `0` 未配置，禁止根据回包外观猜测。驱动同时支持两个版本的明确分支。代码默认不输出；只填节点 ID 和协议版本即可进入只读轮询，填完整运动参数后才允许 `0x88/0xA2/0xA4` 输出。
- 已删除旧 V2.36 被动反馈接口（硬编码电流比例、电机侧坐标、猜测性角度确认位）、`dual_encoder_valid` 空壳字段及其测试；旧 LK9025 参考代码和资料归档到 `reference/lk9025/`，正式驱动目录只保留 MG。

## 2. 资料清单、版本与本地文件核对

| 资料 | 版本/页数 | SHA-256 | 用途与注意 |
|---|---|---|---|
| 本地 `D:/RoboMaster/电机/MG4005E/20260326142653f.pdf` | LK 电机 CAN 总线通讯协议 **V2.36**，23 页 | `1b6a31ab4a26a0073de4abfc6b113dd8a321220e73287200a3c7d932eb7d73b6` | 本地一手协议；已渲染核对第 5~8、10~11、16~18 页 |
| 官方 `20261207174955f.pdf`（缓存于临时目录） | 上海瓴控/苏州控越 电机控制 CAN 通信协议 **V2.40**，26 页，PDF 最后核对 2026-09-02、页眉 2026-09-03 | `6794a4195f78e38e85bc70b50c3555ecfb724732f3e5e1085c406deb2b7e35c2` | 新版协议；已核对第 1~26 页文本及第 4~7、24~25 页渲染图 |
| 本地 `D:/RoboMaster/电机/MG4005E/20260609135514f.pdf` | **MS40~MS120 系列用户手册**，16 页 | `e37cf35cc00783d44a0af3eff5d27298087bfd509d42b07c21398e7ec55fe606` | **与 MG 不匹配，已排除，不作为 MG 依据**；页 15 的“±2048 对应 ±16.5A”等 MS 数据不可套用 |
| 官方 MG40~50 用户手册 `20260609135629f.pdf`（缓存在临时目录） | 标题“MG用户手册”，适用 MG40~50 系列，16 页 | `bfab01266e687db89a295f37b1fc909ab63488b28e2cc19ff4000a37eb06e92a` | MG 专用手册；已渲染核对第 12、14、15 页和第 13 页升级说明 |
| MG40~50 英文用户手册镜像 | Version 3.1，15 页 | `951bebfc8e21d2a8e3bbc845adf2ec7d798c898eff1d7bf909ffa5ae4f98b92d` | 辅助对照；量程和接线检查以实物、上位机读回为准 |
| MG4005E-i10 型号页与双编码器原图（官网 HTTP） | 型号 v3 | 原图 `f5b1f8e2eb414240d8938d7a03799e5d1708960892fe06c947dc0b71465d1352` | 图片直接标注电机端 18 位单圈绝对值、减速机 14 位单圈绝对值、输出绝对位置断电无需找零 |
| 厂家产品目录（英文镜像） | 100 页 | `3ae5828d1c2188225ad70ba3d4bed79190b38f86e8cf2bf510c7f2e987fd21a9` | 第 49 页命名规则 E=Dual encoder；第 52 页（印刷 C2）MG4005E-i10v3 为 18bit(motor)+14bit(reducer) |
| 本地 `LK-demo-MCF302CB-CAN` | STM32F302 主控例程 | — | `Core/Src/main.c` 发送 `0xA7` 并从回包 Byte6/7 取编码器；Read me 写“版权所有，仅供参考”，未见整体复用许可。其 HEX 是 F302 主控例程，不是 MG 电机固件；未复制代码 |
| 本地 `2.38上位机/LK motor tool V2.38.exe`、`LK_Motor Test CAN V2.35` | PC 工具二进制 | — | 仅作为上位机行为参考；未反编译，不把工具默认值当本车标定 |
| 官网 V2.40 上位机包/工具包 | 仅 EXE/DLL/字体/参数目录 | 见 `.Doc/UPSTREAM_REFERENCES.md` 历史记录 | 未发现 MG 电机固件源码或匹配本实物的固件镜像 |

说明：本地 `MG4005E` 目录中的两个 PDF 只有 V2.36 协议和 MS 手册；V2.40 协议和 MG40~50 手册是此前从厂家官网下载到系统临时目录的只读缓存。迁移或换机时仍需从厂家官网核对版本；厂家资料受版权约束，仅用于协议事实研究，没有复制厂家实现代码。

### 2.1 型号/版本冲突归类

1. **本地 MS 手册误放**：`20260609135514f.pdf` 首页明确“本手册适用于 MS40-MS120 系列”，其 Test 页面模式（Open Control/Speed Control）与 MG 的 Torque/Speed/Multi Loop 等不同；不得作为 MG 依据。
2. **电流比例资料冲突**：V2.36 第 7 页 MG `Iq` 分辨率 `(66/4096 A)/LSB`、第 10 页 `±2048` 对应 MG `±33A`；MG40~50 手册第 15 页写 `±2048 对应 ±16.5A`（约 `33/4096 A/LSB`）；V2.40 第 6 页要求用只读参数 `0x00A4` F32（第 16 页示例值为 `0.01611328125 = 66/4096`）。因此驱动不硬编码比例，必须由配置传入并经实物/0x00A4 核对。
3. **产品目录细节**：目录与手册对驱动板型号/位置环频率的描述存在差异（如 DG40R/C7 与 DF40、8 kHz 与 4 kHz），不影响本驱动使用的 CAN 协议字段；以实物标签和只读产品信息为准。
4. **资料版本与固件版本**：型号“MG4005E-i10 v3”不能证明实物固件是 V2.36 或 V2.40。V2.40 可通过只读 `0xE042/0xE041/0xE040` 与 `0xE010~E029` 读回；实机版本尚未读回。禁止按回包外观自动猜版本，否则 `0x9A` 故障字、`0x90` 布局、`0x40` 参数帧和 ID 范围会全部错位。

## 3. 双编码器真实工作原理（重点）

### 3.1 已确认的硬件与厂家说明

1. **电机端主编码器：18 位单圈绝对值**。位于电机转子侧，测量电机转子单圈绝对角；驱动器用它做 FOC 换相和电机侧角度/速度反馈。
2. **减速机端辅助编码器：14 位单圈绝对值**。位于减速机输出端，测量输出轴单圈绝对位置；厂家型号页明确写“减速机输出绝对值位置感知（单圈），断电后无需找零”。
3. **MG40~50 用户手册第 12 页**的上位机截图把编码器参数分成两组：
   - `Motor / Encoder Setting`：`18Bit Encoder`、`Encoder Position`、`Motor Phase Sequence`、`Motor/Encoder Offset`、`Motor/Encoder Align Ratio`、`Motor/Encoder Align Voltage`、`Motor Zero Position(ROM)`；
   - `Reducer / Encoder Setting`：`Reduction Ratio`、`Reducer/Encoder Align Value`、`Reducer Zero Position`。
   这说明电机编码器和减速机辅助编码器是分开配置、分别对齐零位的两个物理编码器，而不是同一个字段的两种显示。
4. **MG40~50 用户手册第 14 页**单圈位置模式注意事项：“1. 保持通电情况下，电机按照原路径方向返回 0 点位置；2. 重新上电情况下，电机按照最短路径方向返回 0 点位置。” 与“断电后无需找零”的厂家说明一致，表明固件在上电后知道输出端绝对位置，可用于恢复目标位置。
5. **V2.40 协议第 11 页 `0x20`**：“减速机编码器与电机编码器对齐。主机发送该命令以控制电机的位置增量…该命令同时采样电机编码器和第二编码器的当前位置，计算主副编码器关联值并立即保存到 Flash。执行时必须保持轴静止。” 成功回复含 `encoderRelateValue16`（U16）和 `encoderRelateValueFlag`（成功为 1）。仅支持 `moduleEncoderNum=MODULE_ENCODER_NUM_DUAL_ASSISTANT1` 的双编码器辅助方案。
6. **V2.40 附录 A.7**公开只读/标定参数：`moduleReductionRatioNumerator/Denominator (0x00BE/0x00BF)`、`moduleEncoderNum (0x00C0)`、`motorEncoderDirection (0x00C4)`、`motorEncoderAlignValue16/Ratio/GoodFlag (0x00C6/C7/C8)`、`motorEncoderLinearizeRatio/GoodFlag/Enable (0x00C9/CA/CB)`、`motorEncoderOffset (0x00CC)`、`encoderRelateValue16 (0x00D9)`、`encoderRelateValueFlag (0x00DA)`、`secondEncoderOffset (0x00DB)`。但 `moduleEncoderNum` 的枚举含义和 `encoderRelateValue16` 的量化公式未公开。
7. **V2.36 协议**没有 `0x20`，也没有 `moduleEncoderNum`、`encoderRelateValue16`、`secondEncoderOffset` 等公开参数或参数读类型帧；其 `0x90` 只有三个 14 位字段（修正位置/原始位置/零偏），`0x9C` 只有一个编码器位置字段。

### 3.2 逐项回答重点问题

| 问题 | 能确认的结论 | 不能确认/边界 |
|---|---|---|
| 两个编码器分别测量什么 | 主编码器测电机转子端 18 位单圈绝对角；辅助编码器测减速机输出轴 14 位单圈绝对角 | 两者在各自外壳上的精确绝对零位方向需实物/参数确认 |
| 两编码器在内部 FOC/速度/位置环的作用 | 主编码器用于电机换相（`0x18` 电机/编码器对齐、相序/对齐值/比例）和电机侧角度速度反馈；`0x92` 明确为电机侧多圈角，`0xA2/A4` 普通单节点目标为电机侧坐标（V2.40 第 2.2 节） | 辅助编码器是否参与正常运行时的速度/位置闭环、是否做齿隙补偿，公开手册未说明 |
| 辅助编码器是否已参与内部位置闭环 | 厂家提供 `0x20` 主副编码器对齐、关联值和第二编码器零偏，并宣传输出绝对位置断电保持，说明固件确实使用辅助编码器（至少用于输出绝对位置/零点恢复）；优先使用厂家已有能力 | 没有资料能证明它在普通位置环中的具体融合权重、采样频率或齿隙补偿算法 |
| 是否已实现双编码器融合/背隙补偿/断电输出绝对位置恢复 | 断电后输出绝对位置恢复/无需找零是厂家明确宣传能力；`0x20` 关联值 + `secondEncoderOffset` + `encoderRelateValueFlag` 证明内部保存了对齐关系 | 具体融合/背隙补偿算法未公开；不能把“上电恢复输出位置”外推为“运行中实时融合两路原始值” |
| CAN 是否有独立读取两编码器实时位置的接口 | 没有找到。V2.36/V2.40 均只提供单个“模组编码器值/编码器位置”字段、电机侧多圈角 `0x92` 和单圈角 `0x94` | `0x90` 的“修正/原始模组值”是同一模组值的不同处理形式，不是主/副两个物理传感器；`0x9C` 的编码器位置是经固件归一化/修正的单个字段 |
| `0x90/0x92/0x94/0x9C` 反馈物理意义 | 见下表 | `0x90` 无通用物理单位；`0x94` 具体是否来自主编码器归一化还是辅助编码器融合，协议未说明 |
| 使用电机侧还是输出侧坐标 | `0x92` 是电机侧多圈角；`0xA2/A4` 普通单节点命令是电机侧坐标；输出轴位置由 `0x92/R` 换算。`0x94` 量程 `0..36000*R-1`，跨一个减速比 R 的电机角范围，按 0.01° 计；除以 R 对应输出单圈角（推断，协议未单列公式）。`0x90` 模组值无通用单位 | 不能把 `0x90/0x94` 当作独立辅助编码器原始值；V2.36 `0x9C` 的 14/15/16 位范围说明是通用协议描述，MG4005E-i10 v3 的 18 位主编码器与 `0x9C` 位宽映射未公开 |
| 双编码器关联参数、零点与校准机制 | V2.40：`0x20` 采样两编码器并保存关联值/标志到 Flash（要求轴静止，仅支持双编码器辅助方案 1）；`0x19` 保存当前电机编码器零偏到 Flash（带减速器单编码器配置拒绝）；`0x95` 设当前位置为 RAM 零点；手册上位机有 `Reducer Zero Position`。相关只读参数见 3.1 第 6 条 | 枚举值、关联值公式未公开；这些命令会写 Flash/改变零点，驱动从不自动发送，只允许人工在厂家工具/明确授权下使用 |
| V2.36 与 V2.40 双编码器支持差异 | V2.36 无 `0x20` 主副对齐命令和主副编码器参数；`0x90` 为三个 14 位字段；`0x9C` 为通用 14/15/16 位单字段。V2.40 增加 `0x20`、`moduleEncoderNum`、`encoderRelateValue16/Flag`、`secondEncoderOffset`、`motorEncoderOffset`，`0x90` 改为选择器+U32 模组编码器值（修正/原始），`0x9C` 明确“经减速比修正/归一化的原始位置值” | 两版都**没有**独立的两端实时原始角字段；V2.40 的参数读回可以核对双编码器配置/对齐是否有效，但不能直接读出 18 位主编码器和 14 位辅编码器各自实时角 |

### 3.3 反馈字段定义核对

| 命令 | V2.36 | V2.40 | 本驱动用途 |
|---|---|---|---|
| `0x90` | 回复 Byte2..3 修正位置（原始-零偏，14 位）、Byte4..5 原始位置（14 位）、Byte6..7 零偏（14 位） | 请求 Byte1 选择器 0=修正模组值/1=原始模组值；回复 Byte1 原样返回，Byte2..3=0，Byte4..7 U32 模组编码器数值（设备相关、无通用物理单位） | 仅保存在 `MGStatus.raw.encoder`，只读诊断，不转成输出轴位置，不冒充两路编码器 |
| `0x92` | 回复 Byte1..7 S56 电机侧多圈角度，0.01°/LSB；bit55 符号扩展到 int64 | 同左 | 输出轴位置反馈：`angle_centideg * (π/180)/100 * direction / R - output_zero_rad`（需显式配置方向/R/零点） |
| `0x94` | 回复 Byte4..7 U32 单圈角，0.01°/LSB，范围 `0..36000*R-1`，以编码器零点为起点，顺时针增加 | 同左，范围 `0..36000*R-1` | 仅保存在 `MGStatus.raw.single_angle`；只读诊断/标定观察，不用于控制反馈 |
| `0x9C` 及 `A1..A8` 回复 | Byte1 S8 温度，Byte2..3 S16 Iq，Byte4..5 S16 电机速度（1°/s，不是 RPM），Byte6..7 U16 编码器位置（14/15/16 位通用描述） | 同布局；明确编码器位置为“经减速比修正/归一化的原始位置值”；Iq 换算用参数 `0x00A4` F32 | 温度、Iq/电流（配置比例）、速度（电机侧 °/s 转输出 rad/s）；编码器位置只存原始值，不发布位置有效位 |
| `0x9A` | Byte1 S8 温度，Byte2..3 U16 母线电压 0.01V，Byte4..5 S16 母线电流 0.01A，Byte6 完整状态（0x00 开启/0x10 关闭），Byte7 8 位故障 | Byte1 温度，Byte2..3 电压，Byte4..5 电流，Byte6 高 4 位状态（0 INIT/1 ERROR/2 OFF/3 ON/4 CALIBRATION）、低 4 位故障位 11..8，Byte7 故障位 7..0 | 状态机用真实 ON 确认；发布温度/母线电流/故障码；V240 故障 12 位，V236 故障 8 位 |

V2.40 故障位表：0x001 欠压、0x002 过压、0x004 驱动器温度、0x008 电机温度、0x010 母线电流、0x020 I²t、0x040 堵转、0x080 输入丢失、0x100 短路/相电流硬保护/Inorm 瞬时过流、0x200 电流采样偏置、0x400 编码器异常、0x800 Flash 参数异常。V2.36 第 6 页列出低 8 位：欠压/过压/驱动温度/电机温度/过流/短路/堵转/输入信号丢失。

## 4. 控制命令与协议事实

所有单节点请求/回复：CAN 经典数据帧、11 位标准帧（默认，可配置扩展帧但本工程 Cube 固定标准帧）、DLC 固定 8、多字节小端、有符号补码。默认波特率 1 Mbit/s。V2.36 节点 ID 1..32；V2.40 节点 ID 1..63（`driverId` 参数或拨码 1..8）。默认请求/回复 ID 为 `0x140+ID`；V2.40 `differentAckId=1` 时回复 `0x180+ID`。

| 命令 | 字段与单位 | 驱动策略 |
|---|---|---|
| `0x80` 关闭 | 全 0；V2.36 会清除转动圈数和旧控制指令，LED 慢闪；V2.40 不再响应控制指令 | 仅显式 `MGDisable()` 发送；不作为普通停止，避免意外清圈数 |
| `0x88` 开启 | 全 0；V2.40 回复仅表示命令已处理，需读 `0x9A` 确认真实 ON 且故障为 0 | 启动时发送一次，再轮询 `0x9A`，看到更新后的真实 ON 才发 A2/A4 |
| `0x81` 停止 | 全 0；零扭矩电流停止，V2.40 明确“不等于机械制动/保持位置”；之后新控制指令可恢复响应 | 普通停止/急停使用；失败保持 pending 重试；不清圈数 |
| `0x9A` 读状态 1 | 见 3.3 | 周期轮询确认在线、ON 状态、故障和母线电流 |
| `0x9C` 读状态 2 | 见 3.3 | 空闲/只读轮询；运动时由 A2/A4 回包刷新 |
| `0xA1` 电流/扭矩控制 | Byte4..5 S16 原始电流 LSB，Byte6..7=0；V2.40 要求 Byte2..3=0 | **未实现接口**；拨弹应用使用速度/位置闭环，不重复 MCU 电流环（YAGNI） |
| `0xA2` 速度控制 | Byte1=0，Byte2..3 S16 扭矩/电流限制（0 表示使用内部 maxTorque），Byte4..7 S32 目标速度 0.01°/s（电机侧） | 速度模式每控制周期下发；限制 = `lround(current_limit_a / current_a_per_lsb)`，V2.36 允许 ≤2048，V2.40 按 maxTorque 范围限制 ≤2000；速度 = 输出 rad/s × 方向 × R × 180/π × 100 |
| `0xA4` 多圈位置控制（带速度限制） | Byte1=0，Byte2..3 U16 最大速度 1°/s（电机侧），Byte4..7 S32 电机侧多圈目标角 0.01° | 位置模式使用；A4 **无逐帧电流限制**，依赖内部 `0x008C maxTorque`，须先读回确认并设置机械范围；最大速度 = max_output_speed × R × 180/π（1..65535），目标 = `(output + zero) × 方向 × R × 180/π × 100` |
| `0x92` 多圈角度 | S56，0.01° 电机侧 | 位置反馈来源；按 bit55 正确符号扩展 |
| `0x94` 单圈角度 | U32，0.01°，范围 `0..36000*R-1` | 只读诊断轮询 |
| `0x90` 编码器值 | 见 3.3 | 只读诊断轮询（V240 选择器 0 和 1 各轮询一次） |
| `0x40` 读参数 | V2.40 子帧：Byte1 低 4 位类型码、高 4 位状态码；Byte2..3 U16 参数 ID；Byte4..7 原始值。类型 1=U8、3=U16、4=S16、5=U32、6=S32、7=F32。状态 0 成功、1 帧格式错、2 ID 不存在、3 类型不匹配、4 只读、5 范围错、6 保存失败 | 只在停止/只读状态排队白名单只读查询，一次一个、100 ms 超时；不发送写参数 `0x42`/保存 `0x44`/恢复默认 `0x48/0x4A`/重启 `0x07`/校准 `0x18/0x19/0x1B/0x20`/清故障 `0x9B` |

`MGReadParameter` 白名单覆盖：产品版本 `0xE042/E040/E041`、名称/芯片 ID `0xE010~E034`、电流比例 `0x00A4`、电压/母线电流比例 `0x00A0/A2`、减速比 `0x00BE/BF`、编码器配置 `0x00C0/C4/C5/C6/C7/C8/C9/CA/CB/CC/D9/DA/DB`、限流限速 `0x008C/8E/90/92/94`、通信配置 `0x0000/0001/0002/0003/0006/0008/001E/001F`、保护开关 `0x002F` 与输入丢失时间 `0x0041`、电机极数 `0x00AB`、VF 电压 `0x00B9`、设备类型 `0xE000`。未公开枚举（如 `moduleEncoderNum`）保留原始值，不解释成语义。

`0xA4` 位置模式没有逐帧电流限制；`MC02_MG_CURRENT_LIMIT_A` 只约束 `0xA2`。使用位置模式前必须通过只读 `0x008C maxTorque`/`0x008E maxSpeed`/`0x0090 maxAngle` 或上位机确认内部限制，并先完成速度模式方向和零点验证。驱动不会自动写这些参数。

## 5. 驱动架构与工程集成

### 5.1 文件与职责

| 文件 | 职责 |
|---|---|
| `modules/motor/LKmotor/lk_feedback.h/.c` | 纯协议解析：显式 V236/V240 的 `0x9A/0x9C/0x90/0x92/0x94` 与 A1..A8 控制回复字段，按类别记录帧数/时间戳；无全局状态、无旧被动猜测接口 |
| `modules/motor/LKmotor/mg_motor.h/.c` | 单实例 CAN 驱动（实车绑定CAN3，由配置句柄映射物理总线与诊断索引）：初始化登记、只读诊断轮询、使能/停止/失能、速度/位置目标、输出轴换算、反馈发布、联锁与本地故障 |
| `config/motor_config.h` | 所有 MG 实物参数集中配置；默认 0 = TODO 未配置；无冗余 CONFIRMED 宏 |
| `application/shoot/shoot.c` | `ShootInit` 注册 MG（通信参数有效即登记；运动参数完整才计入主动掩码）；`ShootTask` 下发速度/位置/停止/清本地故障并回传状态 |
| `modules/motor/motor_task.c` | Motor 任务 1 ms 无条件调用 `MGTask`（未登记为空操作）；急停调用 `MGStop` + `MGTask(...,false)`；过收模式 `MotorFeedbackInit` 注册只读 MG |
| `modules/motor/motor_manager.c/.h` | 九槽统一反馈表；MG 反馈 ID 默认 `0x140+ID`，V240 可按配置为 `0x180+ID` |
| `bench/mg4005/` | 独立最小台架镜像（默认只读，运动模式显式编译开关），见该目录 README |
| `reference/lk9025/` | 旧 LK9025 参考归档，不参与正式驱动编译，仅 `reference-check` 检查 |

### 5.2 状态机与只读/运动分离

- `MGInit` 只登记配置句柄对应总线（实车 CAN3）接收，**不发送任何帧**。校验句柄属于CAN2/CAN3并映射物理总线与诊断索引、显式协议版本 236/240、节点范围、默认/显式回复 ID、控制周期与超时关系。运动参数不完整时 `configured=false`，仍可登记为只读诊断。
- **只读诊断**：`output_enabled=false` 或运动参数不完整时，`MGTask` 只轮询 `0x9A/0x9C/0x92/0x94/0x90(修正/原始)`；V2.40 可用 `MGReadParameter` 排入只读参数查询。绝不发送 `0x88/0x80/0x81/0xA2/0xA4`。因此只填 `MC02_MG_CAN_ID` 和 `MC02_MG_PROTOCOL_VERSION`（及必要时的 `MC02_MG_FEEDBACK_ID`）即可先核对通信、版本和反馈。
- **运动输出**：运动参数全部有效（方向 ±1、减速比 >0、电流比例/限流 >0 且换算合法、最大输出速度 >0、零点有限、时序合法）且 `output_enabled=true` 才进入主动模式。`MGSetSpeed/MGSetPosition` 设置输出轴目标并请求启动；`MGTask` 先确保 `0x9A/0x9C` 在线、位置模式还需 `0x92` 有效，再发送 `0x88` 并在 `0x9A` 上确认真实 ON 后才按控制周期发送 `0xA2/0xA4`。
- **停止与失能**：普通 `MGStop` 发送 `0x81` 零扭矩停止并重试到真实回包，保留设备角度参考，不清圈数；`MGDisable` 显式发送 `0x80`；`MGClearFault` 只清本地锁存（要求停止/失能且回包在线、设备无故障、总线未 bus-off），不发送 `0x9B`、不写设备参数。
- **故障与联锁**：运动/启动中检测 Safety 禁止、所属总线（实车CAN3）bus-off 或 bus-off 事件、命令超时、真实设备故障、反馈超时/失联、位置模式位置反馈失效、设备掉 ON，锁存本地故障并转为停止。反馈/命令期限取自 `MC02_ACTUATOR_FEEDBACK_TIMEOUT_MS/COMMAND_TIMEOUT_MS`，控制周期 `MC02_MG_CONTROL_PERIOD_MS`。
- **并发与 Ozone**：CAN 接收在 ISR，发布到 `MotorManager`；状态/目标/停止共享字段用短临界区保护；`MGStatus` 包含当前/目标速度位置、反馈有效位、原始各类反馈、最近收发 8 字节帧、收发计数和时间戳，配合 `mc02_motors[MOTOR_LOADER]` 可在 Ozone 直接观察。

### 5.3 输出轴坐标换算（与实车方向/零点绑定）

- 方向 `direction`：应用输出轴正方向到协议电机正方向，`+1/-1`。
- 速度反馈：`velocity_rad_s = speed_deg_s * (π/180) * direction / R`。
- 位置反馈：`position_rad = angle_centideg(0x92) * (π/180)/100 * direction / R - output_zero_rad`。
- 速度命令 `0xA2`：`speed_raw = lroundf(output_rad_s * direction * R * (180/π) * 100)`，单位 0.01°/s。
- 位置命令 `0xA4`：`angle_raw = lroundf((output_rad + output_zero_rad) * direction * R * (180/π) * 100)`，单位 0.01°；速度字段 `lroundf(max_output_speed_rad_s * R * (180/π))`，单位 1°/s，范围 1..65535。
- 换算只乘除一次 R；MCU 速度/位置目标与反馈互逆。电机内部完成速度和位置闭环，MCU 不计算 PID/电流环。

### 5.4 配置项（全部集中在 `config/motor_config.h`）

| 宏 | 默认 | 说明 |
|---|---|---|
| `MC02_MG_CAN_ID` | 0 | 节点 ID；V236 1..32，V240 1..63。只读诊断也必填 |
| `MC02_MG_PROTOCOL_VERSION` | 0 | 必须显式填 236 或 240；只读诊断必填；禁止猜版本 |
| `MC02_MG_FEEDBACK_ID` | 0 | 0=默认 `0x140+ID`；V240 `differentAckId=1` 时填 `0x180+ID` |
| `MC02_MG_DIRECTION` | 0 | TODO(台架)：+1/-1 |
| `MC02_MG_REDUCTION_RATIO` | 0 | TODO(实物)：R，核对 `0x00BE/BF` 或铭牌 |
| `MC02_MG_CURRENT_A_PER_LSB` | 0 | TODO(实物)：A/LSB，V240 读 `0x00A4`，V236 用匹配固件资料/钳表核对 |
| `MC02_MG_CURRENT_LIMIT_A` | 0 | TODO(台架)：0xA2 限流 A |
| `MC02_MG_MAX_OUTPUT_SPEED_RAD_S` | 0 | TODO(台架)：输出轴速度上限 rad/s |
| `MC02_MG_OUTPUT_ZERO_RAD` | 0 | TODO(台架)：机械零点 rad |
| `MC02_MG_MIN_OUTPUT_POSITION_RAD` / `MAX_...` | 0 / 0 | TODO(台架)：位置模式范围；下限必须小于上限才允许 A4 |
| `MC02_MG_CONTROL_PERIOD_MS` | 5 | 控制帧发送周期 ms；通信超时复用 `MC02_ACTUATOR_FEEDBACK_TIMEOUT_MS/COMMAND_TIMEOUT_MS` |

移除了 `MC02_MG_PROFILE_CONFIRMED/PROTOCOL_CONFIRMED`、`MC02_MG_POSITION_LIMITS_CONFIRMED/POSITION_CONTROL_CONFIRMED` 等重复确认位：通信参数有效即注册只读，运动参数完整即解锁运动；未填参数保持 0 拒绝对应模式。

### 5.5 调用关系

```text
RobotInit → ShootInit → MGInit(&config) → CANRegister(rx=feedback_id)
RobotTask(5 ms) → ShootTask → MGSetSpeed/MGSetPosition/MGStop/MGClearFault
MotorControlTask(1 ms) → MGTask(HAL_GetTick(), SafetySystemReady())
MotorEmergencyStop → MGStop(); MGTask(HAL_GetTick(), false)
CAN3 RX ISR → Receive → LKMGFeedbackDecodeVersion → MotorManagerPublish(3, rx_id, &feedback)
Ozone / 调试器 → MGReadStatus(now) / mc02_motors[MOTOR_LOADER] / MGStatus
```

## 6. 最小实物调试流程

独立镜像 `bench/mg4005/` 默认只读，按以下顺序执行（细节和命令见 [bench/mg4005/README.md](../bench/mg4005/README.md)）：

1. **只读基础通信（MODE=0）**：断电核线/终端电阻/共地；只填 `MC02_MG_BENCH_CAN_ID` 与 `MC02_MG_BENCH_PROTOCOL_VERSION`，确认 `0x9A/0x9C` 收发、`last_tx/last_rx`、online；核对实际回复 ID（V240 可读 `0x0002 differentAckId`、`0x0006 canBaudRate`、`0x0008 canUseExtended`、`0x0001 busType`、`0x001F spinDirection`）。
2. **只读参数与反馈（MODE=0）**：读 `0xE042/E040/E041` 核对固件/硬件/电机版本；读 `0x00A4` 电流比例、`0x00BE/BF` 减速比、`0x00C0/D9/DA/DB/CC` 双编码器配置/关联状态、`0x008C/8E/90` 内部限流限速。观察 `MG_Bench.status.raw` 中 `0x92` 多圈角、`0x94` 单圈角和 `0x90` 修正/原始模组值。不要发送任何校准/写 Flash/清故障命令。
3. **空载低速速度（MODE=1）**：架空电机，填方向/减速比/电流比例/小限流/低速度上限/零点，编译运行短时目标；确认方向、速度单位（°/s vs RPM）、电流反馈与限流，运行时间到自动 `0x81` 停止。`MG_Bench.status.target_speed_rad_s/feedback.velocity_rad_s/current_a/temperature_c/raw.status1.motor_state/fault_flags` 可观察。
4. **空载小范围位置（MODE=2）**：先确认 `0x008C maxTorque` 和机械行程，填 `MIN/MAX/TARGET_POSITION_RAD`，小范围低速 A4；观察目标/实际位置与 `0x92` 反馈。
5. **停止与失能（MODE=3）**：使能确认 `0x9A` ON，发送 `0x81` 等待回包，确认停止；再发送 `0x80` 等待回包，确认失能。不得用 `0x81` 代替机械制动判断。
6. 台架通过后按 `config/motor_config.h` 的 TODO 填写整车参数；整车 `ShootTask` 使用相同的目标/停止/故障链路，仍默认不配置不输出。

## 7. 本次验证与修改记录

- 删除：`lk_feedback.c/.h` 中旧被动 `LKMGFeedbackDecode`/`LKMGFeedbackRegister`/`ReceiveStatus`/歧义帧逻辑和 `dual_encoder_valid`；`config/motor_config.h` 中旧 V236 被动宏和 MG 冗余确认宏；`tests/test_lk_feedback.c`、`tests/fixtures/mg_feedback_profile.h`。
- 移动：`modules/motor/LKmotor/LK9025.[ch]`、`LK_motor.md`、旧协议 PDF/图片 → `reference/lk9025/`；`Makefile` 的 `REFERENCE_SOURCES` 同步；正式 `modules/motor/LKmotor/` 只含 MG 正式驱动。
- 新增：`bench/mg4005/mg4005_bench_main.c`、`bench/mg4005/README.md`、`reference/lk9025/README.md`；`Makefile` 增加 `BENCH=mg4005` 独立镜像。
- 重构：`MGConfig/MGStatus` 精简；只读诊断轮询；显式 `MGEnable`；位置模式需先有新鲜 `0x92` 才发 A4；停止/失能回包后清除启动状态；`MGClearFault` 支持失能状态恢复；参数查询加临界区保护和超时；单位换算统一 `lroundf`；`0x90/0x94` 只读原始诊断。
- 测试：`tests/test_mg_control.c` 更新并新增只读诊断/参数查询/位置新鲜度门/失能后清故障回归；`tests/test_actuator_apps.c`、fixtures 更新；`tests/run_offline_tests.py` 移除旧被动用例，当前 **29 种主机配置及协议工具检查全部通过**。
- 编译：ARM GNU 14.2.Rel1 下 `all`、`diagnostic`、`chassis-feedback`、`synthetic`、参考对象（`reference-check` 等价命令）与独立只读 MG 台架镜像均链接通过；台架 `arm-none-eabi-nm -u` 无未定义符号。具体构建输出与警告见交付记录；旧参考源仍保留原有未用变量/校准提示警告。

## 8. 仍需实物确认 / 尚未解决

1. 实物铭牌、硬件版本和固件版本（`0xE040/E041/E042`）、实际协议是 V2.36 还是 V2.40；本地资料目录需补放正确 MG 手册与 V2.40 PDF。
2. 实际回复 ID / `differentAckId`、帧格式（标准/扩展）、波特率与 Cube FDCAN3 一致。
3. `0x00A4` 电流比例及 `0x00A2/0x008C` 限流与实测电流的对应关系；厂商文档存在 33A/16.5A 两种描述。
4. 方向、实际减速比（`0x00BE/BF`）、机械零点、输出轴机械行程、位置模式内部 `maxTorque/maxSpeed/maxAngle`。
5. 两个物理编码器的独立实时映射、`moduleEncoderNum` 枚举、`encoderRelateValue16` 量化公式，以及内部是否/如何做运行期双编码器融合和齿隙补偿；当前资料不足，驱动保持 `0x92/R` 输出轴坐标，`0x90/0x94` 仅原始诊断，不实现猜测算法。
6. 实物 `0x20/0x19/0x95/0x42/0x44` 等写/校准命令与 Flash 副作用未验证；驱动不提供调用接口，仅在明确授权时使用厂家工具或独立程序。
