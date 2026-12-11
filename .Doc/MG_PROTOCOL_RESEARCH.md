<!-- @file MG_PROTOCOL_RESEARCH.md；本项目文档。
Copyright (c) 2026 Richaelma.
@last_modified_by Richaelma
@last_modified 2026-12-12
适用现有仓库许可；文内引用和第三方声明保持各自归属。 -->
# MG4005E-i10 CAN 协议研究与驱动交付记录

核对日期：2026-12-12。没有连接、烧录或操作实物。所有原始本地资料保持只读；下载及 PDF 渲染放在系统临时目录 `mg-protocol-review/`。

## 1. 已确认的双编码器物理意义

厂家型号页：[MG4005E-i10v3](http://www.lkmotor.cn/ProDetail.aspx?ProId=247)。该页[双编码器原图](http://www.lkmotor.cn/upload/image/20230825/6382857363612697988320109.jpg)已下载并视觉核对：

- 电机端为 18 位单圈绝对值主编码器。
- 减速机端为 14 位单圈绝对值辅助编码器。
- 厂家说明辅助编码器提供减速机输出的单圈绝对位置，断电后无需找零。

原图 SHA256：`f5b1f8e2eb414240d8938d7a03799e5d1708960892fe06c947dc0b71465d1352`。

厂家产品目录的经销商镜像[英文产品手册](https://teika-machine.co.jp/wp-content/uploads/2024/09/%E4%B8%8A%E6%B5%B7%E7%93%B4%E7%A9%BA%E7%A7%91%E6%8A%80%E6%9C%89%E9%99%90%E5%85%AC%E5%8F%B8%E3%80%80%E6%96%B0%E3%82%AB%E3%82%BF%E3%83%AD%E3%82%B0.pdf)共 100 页，第 49 页命名规则说明 E=Dual encoder，第 52 页（印刷页 C2）明确 MG4005E-i10v3 的 `18bit(motor)+14bit(reducer)`；这两页均已渲染核对。

该目录 SHA256：`3ae5828d1c2188225ad70ba3d4bed79190b38f86e8cf2bf510c7f2e987fd21a9`。

**尚未确认的是两个物理编码器独立实时读回的 CAN 字段及量化公式。** 不能将 0x90 的修正值和原始值命名为电机端、输出端两个编码器；它们是同一个模组值的不同处理形式。不能将 0x92 除以减速比后声称获得了独立的 14 位输出编码器测量或已验证的齿隙补偿。代码的 `dual_encoder_valid` 继续为 false。

## 2. 一手协议与固件适用性

官网 HTTPS 存在证书/握手问题；HTTP 可正常读取。已直接核对[官方协议下载页](http://www.lkmotor.cn/Download.aspx?ClassID=47)、[型号用户手册页](http://www.lkmotor.cn/Download.aspx?ClassID=21)、[工具下载页](http://www.lkmotor.cn/Download.aspx?ClassID=45)和[例程页](http://www.lkmotor.cn/Download.aspx?ClassID=54)。

| 资料 | 版本/页数 | SHA256 |
|---|---|---|
| [CAN V2.36](http://www.lkmotor.cn/upload/20260326142653f.pdf)，本地 `D:/RoboMaster/电机/MG4005E/20260326142653f.pdf` | V2.36，23 页 | `1b6a31ab4a26a0073de4abfc6b113dd8a321220e73287200a3c7d932eb7d73b6` |
| [CAN V2.40](http://www.lkmotor.cn/upload/20261207174955f.pdf) | 下载页发布 2026-12-07；PDF 标注最后核对 2026-09-02、页眉日期 2026-09-03；26 页 | `6794a4195f78e38e85bc70b50c3555ecfb724732f3e5e1085c406deb2b7e35c2` |
| [MG40~50 用户手册](http://www.lkmotor.cn/upload/20260609135629f.pdf) | 官网标注 V2.36；16 页 | `bfab01266e687db89a295f37b1fc909ab63488b28e2cc19ff4000a37eb06e92a` |
| [MG40~50 英文用户手册镜像](https://makerselectronics.com/wp-content/uploads/2025/07/MG40-50-Motor-User-Manual-English-Version-3-1.pdf) | 15 页 | `951bebfc8e21d2a8e3bbc845adf2ec7d798c898eff1d7bf909ffa5ae4f98b92d` |

这些厂家资料受其版权声明约束，用于协议事实研究；没有复制厂家实现代码。

型号并不能证明实物已安装 V2.36 或 V2.40 固件。V2.40 可只读查询：

- `0xE010..0xE019`：驱动器名称，10 个 U32 的四字节块。
- `0xE020..0xE029`：电机名称，同上。
- `0xE040`：驱动器硬件版本 U16。
- `0xE041`：电机版本 U16，版本号乘 100。
- `0xE042`：固件版本 U16，版本号乘 100。

实际实物版本尚未读回。配置显式使用 `protocol_version=0/236/240`，0 表示未配置；禁止按数据外观自动猜测。

没有找到可证明与当前实物匹配的厂家电机固件镜像。已核对以下下载包目录：

- [LK_KY_MotorTool V2.40](http://www.lkmotor.cn/upload/20261207174646f.zip)，SHA256 `1b7bf8f3adb05b74c509a97423ab144a658a8b5b1a4f4083097da85b8e3b87f0`，仅工具 EXE、字体、PCANBasic.dll 和 parameters 目录。
- 官网标为[上位机源文件](http://www.lkmotor.cn/upload/20230620183155f.zip)，SHA256 `895f4975a50bf30cda87e025fa74252d372274162382eeae56c17ae54e3620db`，实际只有 LK_MotorTest.exe、DLL、PDB/config，没有源码。
- 本地 `LK-demo-MCF302CB-CAN/LK--MCF302CB/Core/Src/main.c` 是 STM32F302 主控制器例程，发送 0xA7 并从控制回包 Byte6..7 提取编码器值；目录 HEX 是主控制器示例固件，不能当成 MG 电机固件。其 Read me.txt 写“版权所有，仅供参考”，未找到允许整体复用用户代码的明确许可证，因此没有复制。ST 生成部分自己的 BSD-3-Clause 许可不代表厂家新增代码已开放许可。

MG 专用用户手册第 13 页说明升级后电机会自动校准；本次没有调用升级、校准、保存零位或恢复默认设置。

## 3. 会影响驱动正确性的版本差异

| 项目 | V2.36 | V2.40 |
|---|---|---|
| 单节点请求 ID | `0x140+ID`，ID 1..32 | `0x140+ID`，ID 1..63 |
| 回复 ID | 与请求相同 | 默认相同；`differentAckId=1` 为 `0x180+ID` |
| 0x9A Byte6 | 完整状态字，0x00 开启、0x10 关闭 | 高四位状态：0 INIT、1 ERROR、2 OFF、3 ON、4 CALIBRATION |
| 0x9A 故障 | Byte7 八位 | `((Byte6&0x0f)<<8)|Byte7` 十二位 |
| 0x90 | 三个 U16：Byte2 位置、Byte4 原值、Byte6 零偏 | 请求 Byte1=0 修正模组值/1 原始模组值；回复 Byte2..3=0，Byte4..7=U32 原始模组数值 |
| 电流比例 | 通用 CAN 文档 MG 为 66/4096 A/LSB | 从只读参数 `0x00A4` F32 获得，不硬编码 |
| 参数帧 | 旧式参数布局 | Byte1 低四位类型、高四位状态；Byte2..3 U16 参数 ID；Byte4..7 值 |

V2.36 第 5~7、16 页及 V2.40 第 2、4~7、13~14 页提供上述定义。V2.40 的相关关键页已渲染核对。

MG40~50 专用用户手册第 15 页又给出 `±2048 -> ±16.5A`，与通用 V2.36 的 MG 比例不同。因此主动驱动统一由配置传入 `current_a_per_lsb`；必须匹配实际驱动硬件/固件，不能仅凭 MG 型号假定量程。

旧 `LKMGFeedbackDecode/Register` 仅保留显式 V2.36 被动诊断兼容。未知版本不得退回该 API 解析实物；主动驱动调用 `LKMGFeedbackDecodeVersion`，精确区分 V236/V240。

## 4. 控制与物理量定义

V2.36 第 8、10~11、17~18 页；V2.40 第 7~8、11~12 页；MG 专用用户手册第 14 页：

- `0x88`：开启。V2.40 确认帧仅表示已处理，必须再用真实 0x9A 确认 ON 且故障为零。
- `0x81`：停止，之后新控制指令可恢复；普通停止使用它。V2.40 明确停止输出为零扭矩电流，不等于机械制动或保持位置。
- `0x80`：关闭。V2.36 明确有清圈数、清旧指令副作用；只供显式 `MGDisable()`，不代替普通 stop。
- `0xA2`：Byte2..3=S16 原始电流限制；Byte4..7=S32 电机侧速度，0.01°/s。
- `0xA4`：Byte2..3=U16 最大电机侧速度，1°/s；Byte4..7=S32 电机侧多圈位置，0.01°。
- `0x9C` 及 A1~A8 控制回复：Byte1 温度 S8，Byte2 Iq S16，Byte4 电机侧速度 S16、1°/s，Byte6 位置 U16。不能把速度当 rpm。
- `0x92`：Byte1..7 为 S56 电机侧多圈角度，0.01°；按 bit55 正确符号扩展。实际输出轴角由电机侧角除以确认过的减速比得到。
- `0x94`：Byte4..7 为 U32、0.01°，范围 0..36000×R-1。

V2.40 第 6 页将 0x9C 编码器字段称为经减速比修正/归一化的原始位置，第 6~7 页明确 0x90 没有通用物理单位。第 11 页 0x20 关联两个编码器，第 24~25 页公开 `moduleEncoderNum`、主副关联标志、两端零偏；但没有公开 `moduleEncoderNum` 的具体枚举映射或独立两端实时位置查询。代码没有猜测这些枚举、寄存器或比例。

`MGSetSpeed`/`MGSetPosition` 的应用单位为输出轴 rad/s、rad，打包时乘配置减速比与方向。反馈相反换算；位置再扣除确认过的 `output_zero_rad`。只使用有依据的 0x92 角度；不把 9C/90 原始值转成未经证实的独立两端角。

A4 不携带逐帧电流上限，依赖驱动内部 maxTorque。其开关额外要求 `position_control_confirmed`，代表已人工确认内部电流限制、零位和机械范围；不会自动写 ROM。V2.40 可只读查询 `0x008C` S16 检查内部 maxTorque。

## 5. 本次代码与验证

- `modules/motor/LKmotor/lk_feedback.[ch]`：保留旧被动 V236 API；新增显式版本解析，支持控制回复、V240 十二位故障及新版 90。
- `modules/motor/LKmotor/mg_motor.[ch]`：单实例静态驱动，复用 BSP CAN 与 MotorManager。Init 不发送；显式 Set 才请求开启，88 后用 9A 同步状态；Task 分频发送 A2/A4，并轮询状态/角度。
- 进入正常控制后，每个 `control_period_ms` 优先尝试一条 A2/A4，再最多增加一条低频查询；默认 5ms 即最高 200Hz 控制，查询不会抢占所有控制周期。20ms 反馈期限/5ms 控制周期的最小支持组合已加入速度、位置实际回归。
- Task 在短临界区同时采样 HAL tick、真实反馈及命令期限，避免传入旧时间后 ISR 跨 tick 发布新数据导致 unsigned age 假失联；MGReadStatus 同样提升已经过旧的调用方时间。该跨 tick 场景已加入回归。
- `MGStop` + `MGTask(now,false)` 会越过普通周期立即尝试 81，使用 `CANTransmit(...,0)`；入队失败或未获真实回包保留 pending 重试。仅调用一次且总线不可用时不能保证物理停机。无驱动使能历史、默认未知配置不会凭空发帧。
- 反馈丢失、命令超时、CAN2 bus-off（含已恢复事件）、真实电机故障及 Safety 禁止会停止并本地锁存。只允许 STOP、已收真实在线无故障反馈后显式 `MGClearFault`；该函数从不自动 9B 清设备故障。
- `MGReadParameter` 仅允许停止时排队白名单只读请求；不自动覆盖配置、参数或零位。
- `tests/test_mg_control.c`、`tests/fixtures/mg_control_profile.h`：版本分支、真实命令/回包封装、零角度、输出轴单位、位置门、非阻塞停机重试、使能状态确认、失联/总线/Safety/命令期限测试。全部合成实物参数只在 fixtures。

已执行并通过：

```powershell
gcc -std=c11 -Wall -Wextra -Werror -Itests/chassis_drive_stubs -Ibsp/can -Imodules/motor/LKmotor -Imodules/motor tests/test_mg_control.c modules/motor/LKmotor/mg_motor.c modules/motor/LKmotor/lk_feedback.c -lm -o $env:TEMP\mc02-mg-control.exe
& $env:TEMP\mc02-mg-control.exe
```

旧 `tests/test_lk_feedback.c` 默认及 `-include tests/fixtures/mg_feedback_profile.h` 两种编译/执行也通过。全工程 ARM 构建与完整离线套件由主集成人统一执行。

## 6. 其他源码研究与许可

实际阅读 [aliahumanoid/alia-humanoid-core](https://github.com/aliahumanoid/alia-humanoid-core/tree/ee45d5ba60fb3b6c421f90be96142f4a21918e0e)，固定 SHA `ee45d5ba60fb3b6c421f90be96142f4a21918e0e` 的 `software/firmware/joint_controller/lib/LKM_Motor/LKM_Motor.cpp`、`.h` 与 `software/host/motor_can_bench.py`。软件当前为 GPLv3，仅作协议研究，没有移植；其编码器范围注释和多型号默认值不能证明当前 MG4005E-i10 实物映射。

保留项目现有跃鹿 MIT 框架的 CAN 注册/回调、静态设备管理与 MotorManager 使用方式；没有引入第三方运行库，没有移植 GPL 或厂家许可不明的代码。

尚待实物确认：实际型号铭牌及固件、协议版本、节点与回复 ID、波特率/帧类型、输出方向、实际减速比、电流比例与上限、最高速度、机械零位/行程、A4 内部电流限制。全部默认关闭或零值，不复制目录/参考机器参数。独立两编码器 CAN 实时映射及厂家融合算法未公开，仍是资料缺项，不能把代码实现或离线验证等同实车完成。
