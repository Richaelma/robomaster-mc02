# 硬件兼容性审计

本轮基线为 `68b109a4ea3c554ded5b189eea855ce0e7b798c9`。参考资料来自团队 RoboMaster 资料目录和 `01_gimbal_vision` 工程。

## 设备差异

| 设备 | 查到的代码或资料 | 本版适配状态 |
|---|---|---|
| 单块 MC02 | `application/robot_def.h` 的 `ONE_BOARD`，`application/robot.c` 的 `RobotInit` 和 `RobotTask` | 复用 STM32H723、FreeRTOS 和板内消息中心。两路板载 24 V 受控输出默认关闭。 |
| 四只带减速箱 M3508 和四只 P630 | P630 `V2.0` 的 Custom User App 兼容 C620 分组电流和基本反馈。`p630电调/P630_M3508_V2.0_20260910.bin` 的 SHA-256 与原厂 Release 同名文件相符。 | CAN1 复用 DJImotor。P630 使用有符号温度和独立故障字节，故障进入四轮联锁。协议和联锁已过离线测试，逐台设置及实物失联行为待确认。 |
| 四普通全向轮底盘 | `application/chassis/omni_kinematics.c` 用每轮中心和正向滚动方向做速度投影，按轮半径和齿比换算到电机轴。 | 中心位置及滚动方向待 CAD 或实测，默认底盘确认开关关闭。 |
| 两只达妙 J 系列 | 论文阶段一 `gimbal/modules/motor/DMmotor` 使用同一 16/12/12 位反馈格式，旧 `DMMotorInit` 会发送使能，旧通用驱动的速度和扭矩量程也与阶段一读回记录有差异。 | 新增独立 CAN3 静默监听 ELF，解码通过离线测试。整车的两轴保持禁用，型号、协议配置和实物验证待确认。 [台架说明](../bench/j4310/README.md) |
| 其他执行器 | CAN2 预留给另两只 P630。MG 系列留 RS485。本地 `20260326142653f.pdf` 是厂商 CAN 协议，`20260609135514f.pdf` 是 MS40–MS120 手册，目录内厂商示例为 CAN。厂商目录中的 MG4005E-i10 V3 有 RS485 和 CAN 版本。 | 单板保持禁用。实物型号和总线版本按铭牌或订单核实。 [厂商目录](https://teika-machine.co.jp/wp-content/uploads/2024/09/%E4%B8%8A%E6%B5%B7%E7%93%B4%E7%A9%BA%E7%A7%91%E6%8A%80%E6%9C%89%E9%99%90%E5%85%AC%E5%8F%B8%E3%80%80%E6%96%B0%E3%82%AB%E3%82%BF%E3%83%AD%E3%82%B0.pdf) |
| 裁判系统 | `2027 机甲大师高校系列赛通信协议 V1.0.0` 的常规链路，电源管理模块串口 115200。旧 `referee_protocol.h` 有不同版本的载荷布局，例如 0x0201 旧定义 27 字节，新资料为 17 字节。 | USART1 接收，验证帧边界、CRC8/CRC16 和在线状态。单板版的诊断按帧 ID、长度、计数和时间工作。对应赛季的业务字段及 UI 仍需实物验证。 |
| 手操 | `modules/remote/remote_control.c` 的 DR16/DBUS 入口，另有本地官方 `VT03&VT13使用说明书` 的 21 字节图传遥控帧和 DJI 校验例程 | UART5 是默认来源。在同一固件接口下可选择 USART10 的 VTM 来源，仅采用手操挡位、暂停和移动键。实际图传型号与固件、客户端登录与失联表现要实测。 |
| NUC 和相机 | `sp_vision_25` 的 `vision_preview`，C++17、MVS、OpenVINO、OpenCV、yaml-cpp、Eigen、fmt、spdlog；相机直接接 NUC | 当前 22 字节 SeaSky 姿态链路兼容。NUC 独立显示检测及二维运动。相机和云台的匹配标定仍待实物测量。 |
| 滑环与电气 | MC02、NUC 均在云台，上下层经 12 路滑环。工作区的 UBC/RPP PCB 参考工程和底盘制板归档未给出对应整车线束图。 | 电源沿用既有电气设计。滑环通道归属、规格、通流和转动中的通信仍按实物线束验收。海康 USB3 数据链直接接 NUC。 |

## 普通全向轮的开源对照

- 港科大 ENTERPRIZE 在同一个底盘控制器内分别实现麦轮和普通全向轮，适合对照固定 X 型布局的轮速系数。 [底盘源码](https://github.com/hkustenterprize/RM2024-PowerModule/blob/main/Mecanum_and_Omni/ChassisController.cpp#L134-L146)
- 浙江大学 Hello World 给出从轮心位置和滚动方向推导普通全向轮速度投影的方法。当前实现用这一数学模型，适用于矩形及不对称布局。 [普通全向轮推导](https://zju-helloworld.github.io/Wiki/组件说明（旧）/机器人通用组件/算法/底盘逆运动学解算/#全向轮解算)
- 重庆理工大学士继 DREAMER 公开了全向轮步兵的电控源码，其底盘代码围绕自身轴向和轮序分配。该仓库已归档。 [队伍底盘源码](https://github.com/du-yicheng23/OmniWheel-Infantry/blob/main/Application/InfantryStructures/Chassis/chassis.h#L53-L93)

## 视觉遥测契约

MC02 在 INS 更新后以约 10 ms 的间隔尝试提交一帧。数据传输走 Type‑C USB CDC，帧头 `0xA5`、载荷长度 14、命令 `0x0002`，载荷包含两字节状态和三个 IEEE 754 float32 欧拉角，角度单位为度，多字节字段按小端序。帧头 CRC8 和帧尾 CRC16 使用工程里的 SeaSky 实现。USB 未枚举或发送繁忙时跳过该轮。NUC `io/seasky/seasky.cpp` 保留半包、校验并取最新有效帧，记录的时间是 NUC 收到字节的单调时钟。帧内没有 MC02 采样时间。NUC 当前无应用级串口自动重连，重新枚举后可重新打开桌面入口。

相关资料包括 `modules/master_machine/master_process.c` 的 `VisionSend`、`seasky_protocol.c`、NUC 的 `SeaSky::poll`。该链路用于独立视觉与姿态诊断。拔掉 NUC 不参与 MC02 的手操状态判断。

## 资料索引和缺项

- MC02 本地 `dm-mc02/2D图纸/原理图/CtrBoard-H7_V1.0-240124.pdf`、V1.1 说明书与原厂例程核对板载接口。实际板版和插座丝印需现场确认。
- J4310 的类型差异见 `电机/DM-J4310-2EC/说明书`；参考工程的历史限位及协议量程属于其特定装配。
- VTM 帧校验以 [DJI 官方 C 校验例程](https://rm-static.djicdn.com/tem/17348/Example_Code_for_Data_Frame_and_Validation.c) 的反射算法、低字节优先为准。手册正文对 CRC 的称呼与例程不同。
- P630 以用户提供的飞书正文和原厂 `V2.0` 源码为依据。经典 CAN 的 `0x200`、`0x1FF` 命令为大端有符号值，原始 `±16384` 对应 `±20 A`。`0x200 + ID` 反馈为 8 字节，角度为 `0–8191`，速度为转子机械 RPM，电流字段为原始量，字节 6 和 7 分别是有符号温度与电调故障码，字节从 0 计。无编码器时角度可能不更新，编码器模式掉线可能仍发送速度为零的反馈。固件默认 1 Mbit/s、1 kHz 反馈、500 ms 控制超时，MC02 的反馈和命令期限独立判断。实际模式、ID、反馈频率、限流和失联行为按每只电调读回实测。 [P630 V2.0 CAN 源码](https://github.com/njupt-robomasters/630/blob/9178e8fac4209e49989565b160a6c7611e0ae7bd/applications/app_custom_can_dji.c) · [同版本固件](https://github.com/njupt-robomasters/630/releases/expanded_assets/V2.0)
- DJI M3508 P19 原厂手册给出精确减速比 `3591/187`。项目里的总减速比留空，按四只实物的减速箱及轮端传动确认。 [DJI M3508 手册](https://rm-static.djicdn.com/tem/17348/RoboMaster%20M3508%E7%9B%B4%E6%B5%81%E6%97%A0%E5%88%B7%E5%87%8F%E9%80%9F%E7%94%B5%E6%9C%BA%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8EV1.0%EF%BC%88%E4%B8%AD%E8%8B%B1%E6%97%A5%EF%BC%89.pdf)
- 2027 通信协议 V1.0.0 已查阅。本地检索找到 2026 制作规范和规则，未找到正式生效的 2027 制作规范或规则副本，实物合规结论仍需对照正式资料。
