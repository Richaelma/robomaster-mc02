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
| 两只摩擦轮及 MG ID | `MC02_FRICTION_*_ID/MC02_MG_CAN_ID` | P630 1–8，MG 1–32 | 原厂读回后只开放 CAN2 监听 |
| MG 编码器字段/位宽和角度适用性 | `MC02_MG_ENCODER_COUNTS/OUTPUT_ENCODER_CONFIRMED/ANGLE_FEEDBACK_CONFIRMED` | counts/rev、0 / 1 | 本机固件版本及原厂说明，双路映射尚未证实 |
| J4310 设备 ID、Master ID 与模式 | `MC02_{YAW,PITCH}_CAN_ID/MASTER_ID` | 11 bit，Master 各不相同 | 本机标签、原厂上位机读回，CAN3 只收 |
| J4310 量程 | `MC02_{YAW,PITCH}_{POSITION_LIMIT_RAD,VELOCITY_LIMIT_RAD_S,TORQUE_LIMIT_NM}` | rad、rad/s、N·m | PMAX/VMAX/TMAX 实际读回 |
| 云台机械零位、限位、相机到云台外参 | 后续 Application 配置 | rad、m | 实际装配测量，本版无主动云台控制 |
| IMU 安装旋转及确认 | `imu_config.h` 的 `MC02_IMU_SENSOR_TO_GIMBAL_Q/INSTALLATION_CONFIRMED` | {w,x,y,z}，单位四元数 | MC02 安装方向与右手坐标验证 |
| 陀螺仪零偏、加速度比例及确认 | `imu_config.h` 的 BIAS、SCALE 配置 | rad/s、比例 | 静止重复标定，记录温度与测量方法 |
| 温控目标、PID、compare 上限及确认 | `imu_config.h` 的 HEATER 配置 | °C、原始 compare | 升温曲线、温度稳定性与过热保护 |
| 人工来源、波特率和超时 | `communication_config.h` | VTM/DBUS、bit/s、ms | 实物设备型号、官方协议、无线时延 |
| 裁判赛季版本 | `MC02_REFEREE_PROTOCOL_VERSION` | 当前 2027 V1.0.0 | 参赛赛季正式协议和实际接收长度 |
| 电源 PCB、ADC 比例与供电功率 | `robot_config.h` 的受控电源状态及后续标定字段 | V、A、W、比例 | 最终 PCB 原理图、分流/分压实测，本版只提供 ADC 原始数值 |
| 滑环线序、CAN 终端与电调失联停车 | 实物检查记录 | 线序、Ω、ms | 断电核线、转动时丢包/断线/复位试验 |

CAN2/CAN3 监听开关不会授权电机使能或运动。实物参数填写后先执行离线测试和相应构建，再按 [DEVELOPMENT_GUIDE](DEVELOPMENT_GUIDE.md) 开展联调。
