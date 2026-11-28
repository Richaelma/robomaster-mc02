# 硬件兼容性审计

V3 硬件适配基线为 `68b109a`，浙大资料对照从 `06754eb` 开始。参考资料来自团队 RoboMaster 资料目录和 `01_gimbal_vision` 工程。

## 设备差异

| 设备 | 查到的代码或资料 | 本版适配状态 |
|---|---|---|
| 单块 MC02 | `application/robot.c` 的 `RobotInit` 和 `RobotTask` | 复用 STM32H723、FreeRTOS 和板内消息中心。两路板载 24 V 受控输出默认关闭。 |
| 四只带减速箱 M3508 和四只 P630 | P630 `V2.0` 的 Custom User App 兼容 C620 分组电流和基本反馈。`p630电调/P630_M3508_V2.0_20260910.bin` 的 SHA-256 与原厂 Release 同名文件相符。 | CAN1 复用 DJImotor。P630 使用有符号温度和独立故障字节，故障进入四轮联锁。协议和联锁已过离线测试，逐台设置及实物失联行为待确认。 |
| 四普通全向轮底盘 | 从 `CUGB-D-000-承载总装-Z.STEP` 提取轮心、有效滚动轴和名义轮径。`omni_kinematics.c` 按这些几何及配置的齿比投影。 | CAD 几何已填入并通过离线算例。实际车体前向、带载半径和总传动比仍需核对，默认输出保持关闭。 [CAD 基准](../application/chassis/chassis.md) |
| 两只达妙 J4310 | 论文阶段一 `gimbal/modules/motor/DMmotor` 使用同一 16/12/12 位反馈格式，旧驱动的速度和扭矩量程与阶段一读回记录有差异。 | 独立 CAN3 监听补充完整 11 位设备 ID 和控制器诊断，状态解码由合成帧验证。整车应用禁用，实物协议配置待确认。 [台架说明](../bench/j4310/README.md) |
| 其他执行器 | CAN2 预留给另两只 P630。MG 系列留 RS485。本地 `20260326142653f.pdf` 是厂商 CAN 协议，`20260609135514f.pdf` 是 MS40–MS120 手册，目录内厂商示例为 CAN。厂商目录中的 MG4005E-i10 V3 有 RS485 和 CAN 版本。 | 单板保持禁用。实物型号和总线版本按铭牌或订单核实。 [厂商目录](https://teika-machine.co.jp/wp-content/uploads/2024/09/%E4%B8%8A%E6%B5%B7%E7%93%B4%E7%A9%BA%E7%A7%91%E6%8A%80%E6%9C%89%E9%99%90%E5%85%AC%E5%8F%B8%E3%80%80%E6%96%B0%E3%82%AB%E3%82%BF%E3%83%AD%E3%82%B0.pdf) |
| 裁判系统 | `2027 机甲大师高校系列赛通信协议 V1.0.0` 的常规链路，电源管理模块串口 115200。旧 `referee_protocol.h` 有不同版本的载荷布局，例如 0x0201 旧定义 27 字节，新资料为 17 字节。 | USART1 接收，验证帧边界、CRC8/CRC16 和在线状态。单板版的诊断按帧 ID、长度、计数和时间工作。对应赛季的业务字段及 UI 仍需实物验证。 |
| 手操 | `modules/remote/remote_control.c` 的 DR16/DBUS 入口，另有本地官方 `VT03&VT13使用说明书` 的 21 字节图传遥控帧和 DJI 校验例程 | UART5 是默认来源。在同一固件接口下可选择 USART10 的 VTM 来源，仅采用手操挡位、暂停和移动键。实际图传型号与固件、客户端登录与失联表现要实测。 |
| NUC 和相机 | `sp_vision_25` 的 `vision_preview`，C++17、MVS、OpenVINO、OpenCV、yaml-cpp、Eigen、fmt、spdlog；相机直接接 NUC | 当前 22 字节 SeaSky 姿态链路兼容。NUC 独立显示检测及二维运动。相机和云台的匹配标定仍待实物测量。 |
| 滑环与电气 | MC02、NUC 均在云台，上下层经 12 路滑环。工作区的 UBC/RPP PCB 参考工程和底盘制板归档未给出对应整车线束图。 | 电源沿用既有电气设计。滑环通道归属、规格、通流和转动中的通信仍按实物线束验收。海康 USB3 数据链直接接 NUC。 |

## 浙大 Hello World 公开资料对照

- Hello World 战队的 RM2026 机械公开帖区分 Omni（全向轮腿）和 Balance（串联腿平衡）两版，列出 SolidWorks、STEP 及配套报告。页面将文章标为 **CC BY-NC-ND 4.0**。检索 `D:\RoboMaster` 的文件名、文本、ZIP/7z 目录及非供应商 PDF 后，未找到可识别的对应 CAD、报告或独立电控工程。已知本车的 MC02 和 NUC 随云台安装，BMI088 位于 MC02 板上，底盘无独立 IMU。采用的分版与修订号、相机和板卡的安装方向、机械零位均按本车装配确认。 [官方发布帖](https://bbs.robomaster.com/article/1937989)
- 电控 Wiki 对照 `41a9a779da98fc0d8c8870494e23d1b5ea2a475d`，仓库许可 **GPL-3.0**。RTOS 架构文档区分 BSP、设备解析、可复用算法、模组接口和任务调度，通用框架文档强调通信双方约定字段含义、单位及超时。这些边界可映射到现有跃鹿 HAL/BSP、Modules、Application 与 FreeRTOS，设备守护和跨任务通信沿用 Daemon 和 Message Center。Wiki 指向的 `HW-Components` 此次公开访问返回 404，`DoxygenTest` 公开仓库为生成的说明页面。本次代码基于现有 MIT 工程和通用设计自行修改。 [架构文档](https://zju-helloworld.github.io/Wiki/开发指南/设计指南/机器人软件系统架构/) · [通用软件框架](https://zju-helloworld.github.io/Wiki/开发指南/设计指南/机器人通用软件框架/) · [固定版本许可证](https://github.com/ZJU-HelloWorld/Wiki/blob/41a9a779da98fc0d8c8870494e23d1b5ea2a475d/LICENSE)
- 模块化 IMU 文档区分初始化、零漂校准和工作状态，将安装旋转与传感器采样配置分开。文中的 MC02 示例可交叉核对 BMI088 硬件，本车继续使用跃鹿 BMI088、四元数 EKF 和现有 INS 任务。Mahony、校准阈值、安装旋转和任务优先级按其自身工程配置。通用诊断口径采用「任务调用、有效样本、实际传输」分别判断。 [IMU 组件](https://zju-helloworld.github.io/Wiki/组件说明/机器人通用组件/设备应用/IMU设备组件/) · [遥控器组件](https://zju-helloworld.github.io/Wiki/组件说明/机器人通用组件/设备应用/遥控器设备组件/)
- 普通全向轮的滚动方向投影已经由 `omni_kinematics.c` 实现，继续沿用本车的前为 +X、左为 +Y、从上向下看逆时针为正的底盘约定。示例轮序、安装角、减速比和控制增益属于参考车。 [全向轮推导](https://zju-helloworld.github.io/Wiki/组件说明（旧）/机器人通用组件/算法/底盘逆运动学解算/#全向轮解算)
- 本地 `D:\平面定位系统论文\01_gimbal_vision\gimbal\modules\motor\DMmotor` 的 `dmmotor.c`、`.h` 和论文资料中的 `电机test数据/J4310—feedback.csv` 用于对照反馈位宽、状态、温度与历史应答。旧驱动是工作区参考副本，未纳入论文仓库当前提交。其初始化和周期任务含主动设备操作，并依赖自身的 CAN、Daemon、PID 与 RTOS。根目录未找到适用于整套工程的独立公开许可。当前台架复用已有纯反馈解码器和静默 CAN 入口，历史量程用于测试对照。 [本地台架说明](../bench/j4310/README.md)

## 普通全向轮的开源对照

- 港科大 ENTERPRIZE 在同一个底盘控制器内分别实现麦轮和普通全向轮，适合对照固定 X 型布局的轮速系数。 [底盘源码](https://github.com/hkustenterprize/RM2024-PowerModule/blob/main/Mecanum_and_Omni/ChassisController.cpp#L134-L146)
- 重庆理工大学士继 DREAMER 公开了全向轮步兵的电控源码，其底盘代码围绕自身轴向和轮序分配。该仓库已归档。 [队伍底盘源码](https://github.com/du-yicheng23/OmniWheel-Infantry/blob/main/Application/InfantryStructures/Chassis/chassis.h#L53-L93)

## 视觉遥测契约

MC02 在 INS 更新后以约 10 ms 的间隔尝试提交一帧。数据传输走 Type‑C USB CDC，帧头 `0xA5`、载荷长度 14、命令 `0x0002`，载荷包含两字节状态和三个 IEEE 754 float32 欧拉角，角度单位为度，多字节字段按小端序。帧头 CRC8 和帧尾 CRC16 使用工程里的 SeaSky 实现。USB 未枚举或发送繁忙时跳过该轮。NUC `io/seasky/seasky.cpp` 保留半包、校验并取最新有效帧，记录的时间是 NUC 收到字节的单调时钟。帧内没有 MC02 采样时间。NUC 当前无应用级串口自动重连，重新枚举后可重新打开桌面入口。

同一个 INS 任务先更新样本，再调用 `VisionSend`。USB 发送只接受本轮新提交的有限数值，限频、繁忙或断线时跳过的样本会被丢弃。该检查验证 INS 到 USB 之间的数据交接，BMI088 驱动当前未向上层返回每次 SPI 读取结果。线上三个角保留 `QuaternionEKF.c` 的字段定义和符号，发送的是折返 `Yaw`。按解算器的单轴旋转约定，`Yaw`、`Pitch`、`Roll` 分别对应 Z、X、Y。它们描述板载 INS 姿态，使用相机坐标或车体坐标仍需独立的装配基准。

该链路用于独立视觉与姿态诊断。拔掉 NUC 不参与 MC02 的手操状态判断。 [姿态发送](../modules/master_machine/master_process.c) · [欧拉角定义](../modules/algorithm/QuaternionEKF.c#L200)

## 资料索引和缺项

- MC02 本地 `dm-mc02/2D图纸/原理图/CtrBoard-H7_V1.0-240124.pdf`、V1.1 说明书与原厂例程核对板载接口。实际板版和插座丝印需现场确认。
- J4310 的类型差异见 `电机/DM-J4310-2EC/说明书`；参考工程的历史限位及协议量程属于其特定装配。
- VTM 帧校验以 [DJI 官方 C 校验例程](https://rm-static.djicdn.com/tem/17348/Example_Code_for_Data_Frame_and_Validation.c) 的反射算法、低字节优先为准。手册正文对 CRC 的称呼与例程不同。
- P630 以用户提供的飞书正文和原厂 `V2.0` 源码为依据。经典 CAN 的 `0x200`、`0x1FF` 命令为大端有符号值，原始 `±16384` 对应 `±20 A`。`0x200 + ID` 反馈为 8 字节，角度为 `0–8191`，速度为转子机械 RPM，电流字段为原始量，字节 6 和 7 分别是有符号温度与电调故障码，字节从 0 计。无编码器时角度可能不更新，编码器模式掉线可能仍发送速度为零的反馈。固件默认 1 Mbit/s、1 kHz 反馈、500 ms 控制超时，MC02 的反馈和命令期限独立判断。实际模式、ID、反馈频率、限流和失联行为按每只电调读回实测。 [P630 V2.0 CAN 源码](https://github.com/njupt-robomasters/630/blob/9178e8fac4209e49989565b160a6c7611e0ae7bd/applications/app_custom_can_dji.c) · [同版本固件](https://github.com/njupt-robomasters/630/releases/expanded_assets/V2.0)
- DJI M3508 P19 原厂手册给出精确减速比 `3591/187`。项目里的总减速比留空，按四只实物的减速箱及轮端传动确认。 [DJI M3508 手册](https://rm-static.djicdn.com/tem/17348/RoboMaster%20M3508%E7%9B%B4%E6%B5%81%E6%97%A0%E5%88%B7%E5%87%8F%E9%80%9F%E7%94%B5%E6%9C%BA%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8EV1.0%EF%BC%88%E4%B8%AD%E8%8B%B1%E6%97%A5%EF%BC%89.pdf)
- 2027 通信协议 V1.0.0 已查阅。本地检索找到 2026 制作规范和规则，未找到正式生效的 2027 制作规范或规则副本，实物合规结论仍需对照正式资料。
