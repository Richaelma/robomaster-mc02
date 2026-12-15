<!-- @file CALIBRATION_CHECKLIST.md；本项目文档。
Copyright (c) 2026 Richaelma.
@last_modified_by Richaelma
@last_modified 2026-12-15
适用现有仓库许可；文内引用和第三方声明保持各自归属。 -->
# 实物标定清单

先打开 `config/motor_config.h`。默认零值与确认位 0 表示 UNCONFIGURED，完成对应台架检查后再确认。已知的 CAN 总线和串口映射位于 `config/board_config.h`。

| 参数 | 配置位置 | 单位或取值 | 确认依据 |
| --- | --- | --- | --- |
| 四轮电调 ID 与 LF/RF/LB/RB 对应 | `motor_config.h` 的 `MC02_WHEEL_*_ID` | 当前同组驱动为 1–4 且各不相同 | 逐轮原厂工具读回，转子/轮位观察 |
| 四轮方向 | `MC02_WHEEL_*_DIRECTION` | +1 / -1 | 抬轮、低输出逐轮验证，与车体投影一致 |
| 车体前左轴、轮心、滚动角 | `MC02_WHEEL_*_POSE` | mm、deg | 已有 CAD 基准，按最终装配复核 |
| 带载有效轮半径 | `MC02_WHEEL_RADIUS_MM` | mm | 当前 76.5 为 CAD 名义值，带载滚动距离实测 |
| 原装 P19 传动 | `MC02_WHEEL_GEAR_RATIO` | 转子/轮端，3591/187 | 已确认原装 P19 直连，实物无附加传动时沿用 |
| 转速、电流指令硬上限 | `MC02_CHASSIS_MAX_MOTOR_RPM/MAX_CURRENT_COMMAND` | 转子 RPM、原始计数 | P630/M3508 安全范围、供电与低速台架 |
| 速度 PID、积分及输出限幅 | `MC02_CHASSIS_SPEED_*` | 输入转子 deg/s，输出电流指令计数，dt 秒 | 单轮合成接口已测，增益需本车台架整定 |
| 人工最大平移/转向 | `MC02_OPERATOR_MAX_LINEAR_MM_S/MAX_YAW_RAD_S` | mm/s、rad/s | 场地、制动距离与机械条件 |
| 底盘整体确认 | `MC02_CHASSIS_PROFILE_CONFIRMED` | 0 / 1 | 上述全部确认且低输出失联停车通过 |
| P630 固件模式、ID、反馈频率、内部限流和控制超时 | 逐台电调；MC02 的 `*_TIMEOUT_MS` | ms、Hz、A | 原厂上位机读回及断线实测，MC02 默认反馈20 ms、参考30 ms独立联锁 |
| P630 角度可信性 | `MC02_P630_ENCODER_CONFIRMED` | 0 / 1 | 实际有编码器模式、掉编码器后的反馈行为 |
| 两只摩擦轮及 MG ID | `MC02_FRICTION_*_ID/MC02_MG_CAN_ID` | P630 1–8（CAN2），MG按协议版本（CAN3） | 原厂读回；MG只填ID与协议版本即可先在 bench/mg4005 只读查询 |
| CAN2/CAN3 波特率与协议 | `MC02_CAN{2,3}_BITRATE_CONFIRMED`、`MC02_MG_PROTOCOL_VERSION`、`MC02_J4310_PROTOCOL_CONFIRMED` | bit/s、0/236/240、0 / 1 | CAN2（摩擦轮+Pitch）与CAN3（Yaw+MG）分别与 Cube FDCAN 配置逐台比对；MG显式填236或240并读回固件版本，J4310确认MIT模式与内部限流 |
| 摩擦轮方向、转速、电流和 PID | `MC02_FRICTION_DIRECTIONS/MAX_RPM/CURRENT_LIMITS/SPEED_PIDS/PROFILE_CONFIRMED` | ±1、RPM、原始计数、deg/s→计数 | 两只分别空载台架验证，禁止复制参考车增益 |
| MG 固件协议、反馈地址、电流比例 | `MC02_MG_PROTOCOL_VERSION/FEEDBACK_ID/CURRENT_A_PER_LSB` | 0 / 236 / 240，11 bit，A/LSB | 上位机或 V240 只读参数 `0xE042/0x0002/0x00A4` 核对，不按型号猜量程；0x00A4 F32 为 A/LSB |
| MG 方向、减速比、电流和速度上限 | `MC02_MG_DIRECTION/REDUCTION_RATIO/CURRENT_LIMIT_A/MAX_OUTPUT_SPEED_RAD_S` | ±1、比值、A、输出轴rad/s | 本车实测与厂家参数读回 |
| MG 零位、行程和位置模式内部限流 | `MC02_MG_OUTPUT_ZERO_RAD/MIN_OUTPUT_POSITION_RAD/MAX_OUTPUT_POSITION_RAD` | 输出轴rad | 下限须小于上限才允许A4；A4依赖电机内部限流，先只读确认 `0x008C/8E/90`，不自动写寄存器 |
| MG 双编码器诊断 | bench/mg4005 只读查询 `0x90/0x92/0x94`、`0x00BE/BF/C0/D9/DA/DB/CC` | 原始值、rad、计数 | 确认输出轴 `0x92/R` 方向/零点；独立两端实时原始角接口未公开，0x90/0x94仅作原始诊断 |
| J4310 设备 ID、Master ID 与模式 | `MC02_{YAW,PITCH}_CAN_ID/MASTER_ID` | ESC_ID 已冻结：Yaw 0x02(CAN3)、Pitch 0x01(CAN2)；Master ID待读回 | 本机标签、原厂上位机读回；Master ID不得用ESC_ID代填，同总线须唯一，先只收核对 |
| J4310 量程 | `MC02_{YAW,PITCH}_{POSITION_LIMIT_RAD,VELOCITY_LIMIT_RAD_S,TORQUE_LIMIT_NM}` | rad、rad/s、N·m | PMAX/VMAX/TMAX 实际读回 |
| 云台方向、外传动、零位、限位与PID | `MC02_GIMBAL_DIRECTIONS/EXTERNAL_RATIOS/JOINT_ZEROS_RAD/MIN_ANGLES_RAD/MAX_ANGLES_RAD/MAX_SPEEDS_RAD_S/TORQUE_LIMITS_NM/POSITION_PIDS/VELOCITY_PIDS` | ±1、比值、rad、rad/s、输出轴Nm | 与 PMAX/VMAX 域一致；不重复计入电机内部减速 |
| 云台串联顺序与安装轴向 | `MC02_GIMBAL_AXES_HOME/KINEMATICS_CONFIRMED/PROFILE_CONFIRMED` | 校正IMU刚体坐标中的单位正轴、0 / 1 | Yaw在前、Pitch在后，确认前禁用姿态模式 |
| IMU 安装旋转及确认 | `imu_config.h` 的 `MC02_IMU_SENSOR_TO_GIMBAL_Q/INSTALLATION_CONFIRMED` | {w,x,y,z}，单位四元数 | MC02 安装方向与右手坐标验证 |
| 陀螺仪零偏、加速度比例及确认 | `imu_config.h` 的 BIAS、SCALE 配置 | rad/s、比例 | 静止重复标定，记录温度与测量方法 |
| 温控目标、PID、compare 上限及确认 | `imu_config.h` 的 HEATER 配置 | °C、原始 compare | 升温曲线、温度稳定性与过热保护 |
| 人工来源、波特率和超时 | `communication_config.h` | VTM/DBUS、bit/s、ms | 实物设备型号、官方协议、无线时延 |
| 裁判赛季版本 | `MC02_REFEREE_PROTOCOL_VERSION` | 当前 2027 V1.0.0 | 参赛赛季正式协议和实际接收长度 |
| 电源 PCB、ADC 比例与供电功率 | `robot_config.h` 的受控电源状态及后续标定字段 | V、A、W、比例 | 最终 PCB 原理图、分流/分压实测，本版只提供 ADC 原始数值 |
| 滑环线序、CAN 终端与电调失联停车 | 实物检查记录 | 线序、Ω、ms | 断电核线、转动时丢包/断线/复位试验 |

CAN2（摩擦轮+Pitch）与CAN3（Yaw+MG）监听开关不会授权电机使能或运动。主动控制另需对应 PROFILE、完整参数及显式周期命令。实物参数填写后先执行离线测试和相应构建，再按 [DEVELOPMENT_GUIDE](DEVELOPMENT_GUIDE.md) 开展联调。控制接口与状态见 [MOTOR_CONTROL_CHAIN](MOTOR_CONTROL_CHAIN.md)。
