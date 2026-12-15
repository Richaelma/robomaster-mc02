<!-- @file MOTOR_CONTROL_CHAIN.md；本项目文档。
Copyright (c) 2026 Richaelma.
@last_modified_by Richaelma
@last_modified 2026-12-15
适用现有仓库许可；文内引用和第三方声明保持各自归属。 -->
# MC02 整车电机控制链路与联调记录

日期：2026-12-12，2026-12-15 按最终拓扑更新。当前分支 `feat/can-topology-split`，从基线 `bb525af` 增量开发。本文记录 CAN2/CAN3 主动控制的代码、配置入口与实际验证结果，供填参和联调使用。最终拓扑为 CAN2=摩擦轮+Pitch（ESC_ID 0x01），CAN3=Yaw（ESC_ID 0x02）+MG；未烧录、上电驱动或操作实物。

## 1. 各电机完成情况

表中“已实现”表示有真实协议打包、接收和任务调用链，不表示实物已调通。默认配置下，各新增主动配置确认位为 0，未确认的 ID、量程、方向、PID 和机械参数保持未配置，不能输出。CAN1 原有底盘控制方式保留。

| 电机 | 初始化 | CAN 反馈 | 主动发送 | 控制算法 | 应用接入 |
|---|---|---|---|---|---|
| CAN1 四轮 M3508/P630 | 保留 `ChassisInit` | 保留 P630 RPM、电流、温度、故障；位置须编码器确认 | 保留四轮电流组帧 | 全向运动学＋原速度 PID，四轮联锁 | `ChassisTask`，原人工底盘入口 |
| CAN2 左摩擦轮 | 已实现，独立配置 | 已实现 P630 反馈 | 已实现对应分组/槽位 | MCU 速度 PID，独立目标与停止 | `ShootTask` |
| CAN2 右摩擦轮 | 已实现，独立配置 | 已实现 P630 反馈 | 已实现对应分组/槽位 | MCU 速度 PID，独立目标与停止 | `ShootTask` |
| CAN3 MG4005E-i10 | 已实现，显式选择 V236/V240；仅填 ID/版本即可只读登记 | 已实现状态、电流、速度、0x92 多圈角及 0x90/0x94 原始诊断；独立双编码器实时字段未公开 | 只读模式仅查询；运动参数完整且CAN3波特率确认后实现 0x88、0x81、0xA2、0xA4（位置模式先等新鲜 0x92） | 电机内部速度/位置环，MCU 换算及保护 | `ShootTask`速度/位置/停止；`bench/mg4005`台架 |
| CAN3 Yaw J4310 | 已实现，初始化不发帧 | 已实现 16/12/12 反馈、状态、双温度与原始帧 | 已实现 MIT、FC 使能、FD 停止 | MCU 角度/角速度串级 PID，MIT 纯扭矩输出 | `GimbalTask` |
| CAN2 Pitch J4310 | 已实现，ESC_ID 0x01，初始化不发帧 | 同 Yaw，独立 Master ID（待读回） | 同 Yaw，独立实例；TX/RX走CAN2 | 同 Yaw，独立 PID/零点/限位 | `GimbalTask` |

MG 已确认硬件是电机端 18 位主编码器＋减速机端 14 位辅助编码器；V2.40 公开 0x20 主副编码器对齐和关联参数，但没有可靠依据确认两端独立实时位置的 CAN 字段。`0x92/R` 是电机侧角度换算得到的输出轴坐标，不是独立辅助编码器测量；`0x90/0x94` 仅作原始诊断，不实现猜测性融合。

## 2. 完整调用链与上层使用

### 共用任务及 CAN 入口

`application/robot.c:RobotInit()` 顺序调用 `ChassisInit()`、`MotorFeedbackInit()`、`GimbalInit()`、`ShootInit()`。主动应用直接注册自己的设备；只收诊断配置与对应主动配置互斥，避免重复注册同一反馈 ID。`MC02_CAN2_FEEDBACK_ONLY` 登记摩擦轮与Pitch，`MC02_CAN3_FEEDBACK_ONLY` 登记Yaw与MG。

| 周期 | 实际入口 | 本次处理 |
|---|---|---|
| INS 1 ms | `application/robot_task.c:StartINS → INS_Task` | 复用既有 BMI088、EKF、`INSReadSnapshot` |
| Motor 1 ms | `StartMotor → modules/motor/motor_task.c:MotorControlTask` | `DJIMotorControl`、`MGTask`、`DMMotorControl`；MG 按自身配置分频 |
| Robot 5 ms | `StartRobot → RobotTask` | 原 `RobotCMDTask/ChassisTask`，以及实际 `GimbalTask/ShootTask` |
| Safety 10 ms | `StartSafety` | CAN 服务、反馈新鲜度、watchdog 等既有服务 |
| Telemetry 10 ms | `StartTelemetry` | 既有遥测/视觉数据发送 |

接收的共同路径是：

```text
HAL_FDCAN_RxFifo0Callback / HAL_FDCAN_RxFifo1Callback
  → bsp/can/bsp_can.c:ReceiveFIFO
  → 按 CAN 句柄及标准反馈 ID 查找 CANInstance
  → 各驱动接收回调
  → MotorManagerPublish(bus, feedback_id, feedback)
```

发送的共同末端是 `bsp/can/bsp_can.c:CANTransmit → HAL_FDCAN_AddMessageToTxFifoQ`。新增主动驱动均使用 timeout=0，不等待 FIFO；失败由各驱动记录，具体重试、超时和锁存行为见下文。

### CAN1 四轮底盘

| 环节 | 文件与实际函数 |
|---|---|
| 初始化 | `application/chassis/chassis.c:ChassisInit → InitWheels → DJIMotorInitP630Wheel`；`modules/motor/DJImotor/dji_motor.c:InitProtectedSpeedMotor → InitMotor → CANRegister` |
| 接收解析 | `dji_motor.c:DecodeDJIMotor`，解析转子角度、RPM、电流、有符号温度和 P630 故障字节 |
| 设备管理 | `modules/motor/motor_manager.c:MotorManagerPublish/Read`；`DJIMotorFeedbackOnline/TakeDriveFault`；`SafetyUpdateChassis` 四轮联锁 |
| 上层命令 | `application/cmd/robot_cmd.c:RobotCMDTask → PubPushMessage("chassis_cmd") → ChassisTask → UpdateWheelDrive` |
| 目标与算法 | `application/chassis/omni_kinematics.c:OmniMotorTargets` 生成四轮转子速度目标；`DJIMotorSetRef/Enable`；`DJIMotorControl → PIDCalculate` |
| 打包发送 | `DJIMotorControl` 写入 0x200 电流组帧，`QueueWheelGroup → CANTransmit`；任一轮关键故障/失联使组输出归零 |

底盘仍只接原有人工命令，不引入虚构底盘姿态或新的自动控制源。

### CAN2 左右摩擦轮 P630

| 环节 | 文件与实际函数 |
|---|---|
| 初始化 | `application/shoot/shoot.c:ShootInit → InitFriction → DJIMotorInitP630Speed → InitProtectedSpeedMotor → InitMotor → CANRegister` |
| 接收解析 | `dji_motor.c:DecodeDJIMotor → MotorManagerPublish(2, 0x200+ID, ...)` |
| 设备管理 | `MotorManagerRead(MOTOR_FRICTION_LEFT/RIGHT, ...)`；`DJIMotorFeedbackOnline/TakeDriveFault` |
| 应用控制 | `ShootSetCommand → ShootTask → DJIMotorSetRef/Enable/Stop` |
| 速度控制 | 上层输入为转子 RPM；应用乘 6 转为现有 PID 使用的转子 deg/s；`DJIMotorControl → PIDCalculate` 输出电流原始计数 |
| 打包发送 | ID 1..4 使用 0x200，5..8 使用 0x1FF，各占独立双字节槽位；`QueueWheelGroup → CANTransmit` |

P630 按已阅读固件确认 `0x200+ID` 反馈、8192 格角度、转子机械 RPM、电流比例 20/16384 A、有符号温度和 Byte7 故障。左右轮共享组帧时，停止一轮只清该槽位；四轮底盘的整组联锁仍保留。发送组失败会锁存受该组影响的故障。

### CAN3 MG4005E-i10

| 环节 | 文件与实际函数 |
|---|---|
| 初始化 | `shoot.c:ShootInit → modules/motor/LKmotor/mg_motor.c:MGInit → CANRegister`，绑定CAN3，只收注册，无自动使能；只填节点 ID/协议版本即登记只读，运动参数完整才置 configured |
| 接收解析 | `mg_motor.c:Receive → lk_feedback.c:LKMGFeedbackDecodeVersion`，显式区分 V236/V240；`Feedback` 只发布仍新鲜且物理意义明确的字段，0x90/0x94 只保留原始诊断 |
| 设备管理 | `MotorManagerPublish(3, feedback_id, ...)`（总线号由MG配置句柄映射）；应用使用 `MGReadStatus` 读取状态、目标/实际值、原始反馈、有效位和锁存故障 |
| 应用控制 | `ShootSetCommand → ShootTask → MGSetSpeed / MGSetPosition / MGStop`；`MGEnable/MGDisable` 供台架显式使能/失能 |
| 控制/打包 | `MotorControlTask → MGTask`：只读模式只轮询 0x9A/0x9C/0x92/0x94/0x90 与 V2.40 只读参数；运动模式先确认在线和位置新鲜，再发 0x88 并用真实 0x9A ON 确认，按方向/减速比换算 A2/A4，轮询 0x9A/0x92 |
| 实际发送 | `MGTask → Send/Command → CANTransmit`；请求 ID 为 0x140+ID，回复 ID 默认 0x140+ID，V2.40 可显式 0x180+ID；只读模式不发送 0x88/0x80/0x81/A2/A4 |

0x9C/控制回复的速度单位是电机侧 °/s，不能按 RPM 解释。0x92 是有符号 56 位电机侧 0.01°，经确认的减速比换算为输出轴 rad，再扣机械零点。0x90 的“修正值/原始值”不能命名为两个物理编码器。

普通停止使用 0x81，保留角度参考；显式 `MGDisable()` 才使用可能清圈数的 0x80。A4 没有逐帧电流上限，必须确认内部限流与机械范围并设置有效 MIN<MAX 后才允许位置控制；位置模式先等新鲜 0x92。`MGReadParameter()` 仅在停止/只读时排队白名单只读查询，不自动改配置、写 ROM、清错或校零。

### CAN3 Yaw / CAN2 Pitch J4310

| 环节 | 文件与实际函数 |
|---|---|
| 初始化 | `application/gimbal/gimbal.c:GimbalInit → modules/motor/DMmotor/dmmotor.c:DMMotorInit → CANRegister`，固定两实例，Yaw绑定CAN3、Pitch绑定CAN2，无线程/动态分配，无TX；两路波特率确认后才登记 |
| 接收解析 | `dmmotor.c:DecodeDMFeedback → dm_feedback.c:DmFeedbackDecode`，保留寄存器回包歧义判断、原始帧、状态及时间戳 |
| 设备管理 | `MotorManagerPublish(bus, master_id, ...)`（Yaw=3、Pitch=2，按各实例配置句柄映射）；`DMMotorReadStatus` 返回反馈、在线状态及本地故障 |
| 应用控制 | `GimbalSetCommand → GimbalTask`；读取电机与 `INSReadSnapshot`；`PIDCalculateWithDt` 生成输出轴扭矩 |
| 控制/打包 | `GimbalTask → DMMotorSetMITCommand`；`MotorControlTask → DMMotorControl → ControlMotor → PackMIT` |
| 实际发送 | TX=ESC_ID、RX=MST_ID；先 FF×7+FC，收到其后新鲜 status=1 才发正常 MIT；停止 FF×7+FD，经 `CANTransmit` 分别发到 Yaw CAN3 / Pitch CAN2 |

J4310 厂家 V1.1/V1.2 手册明确支持 MIT。正常命令为 P16/V12/Kp12/Kd12/T12；反馈为 P16/V12/T12、状态和两温度。P/V/T 使用实机读回量程，不能把手册示例、额定扭矩或峰值机械扭矩直接填作 TMAX。当前 Gimbal 使用 `kp=kd=0` 的 MIT 纯扭矩，MCU 自己闭环；驱动保留真实 MIT 参数接口，Kp/Kd 仅按协议范围验证。若调用者使用内置 PD，其总输出仍取决于已确认的电机内部限流，FF 限幅不能代替该限流。

初始化不发送 FC、FE、FB 或寄存器写。使能请求能在首次尚无反馈时触发反馈，避免“必须先在线才能使能”的死锁。反馈/命令超时、设备故障、bus-off 事件或 Safety 禁止均锁停；清本地故障不会重放旧目标。MIT 数据与厂家保留管理帧碰撞时拒绝发送，避免意外校零/清错。

### 上层入口、模式和姿态补偿

`ShootSetCommand(const Shoot_Ctrl_Cmd_s*)` 接受周期命令：左右 `friction_rpm[2]`、独立 `friction_enable_mask`、拨弹 `LOAD_STOP/LOAD_SPEED/LOAD_POSITION`。拨弹目标单位为输出轴 rad/s 或相对机械零位的 rad。`ShootStop()` 立即更新停止标志；`clear_fault` 仅在 `SHOOT_OFF` 接受。

`GimbalSetCommand(const Gimbal_Ctrl_Cmd_s*)` 接受周期命令：

| 模式/字段 | 意义 |
|---|---|
| `GIMBAL_ZERO_FORCE` / `GimbalStop()` | 两轴停止；`clear_fault` 仅在此模式接受 |
| `GIMBAL_FREE_MODE` | `yaw_rad/pitch_rad` 是机械关节目标 rad，不依赖尚未确认的 IMU 安装 |
| `GIMBAL_GYRO_MODE` | `yaw_rad/pitch_rad` 是 INS 参考系标准 ZYX 姿态角 rad；需要新鲜且安装/零偏已确认的 IMU 与运动学参数 |
| `rate_feedforward_rad_s[2]` | 两个当前关节轴上的目标角速度前馈，rad/s |

应用调用沿用 Robot 5 ms，命令必须在 `MC02_ACTUATOR_COMMAND_TIMEOUT_MS` 内刷新。命令结构用短临界区复制，最终两轴/多执行器参考成批提交；generation 检查防止计算中的旧命令覆盖新停止请求。PID 计算放在临界区外。默认 `RobotCMDTask` 仍只发布人工底盘命令，USB CDC/NUC/SeaSky 没有接入 `ShootSetCommand`、`GimbalSetCommand` 或执行器目标，不能将当前接口理解为已开放视觉自动控制。

MC02 与 BMI088 在云台，底盘没有独立 IMU。`config/imu_config.h` 的传感器到云台安装四元数及零偏确认后，INS 的四元数、Gyro 才用于姿态控制；云台直接使用标准四元数工具，避免混用旧 SeaSky 的度制及历史 Pitch=X/Roll=Y 字段。

关节坐标使用 `q_joint = direction × (q_motor - zero) / external_ratio`。`external_ratio` 只表示 J4310 输出轴到关节的额外传动，不重复除内部减速比。运动学明确为 Yaw 在前、Pitch 在后，两个零位轴向在已校正 IMU 刚体坐标下配置；运行时按 Pitch 旋转 Yaw 轴。

姿态模式由当前/目标四元数得到刚体坐标下的旋转误差，再投影到两关节轴。小陀螺补偿使用以下角速度关系：

```text
omega_base_est = gyro_body - yaw_axis * yaw_joint_rate - pitch_axis * pitch_joint_rate
joint_rate_ref = angle_PID + rate_feedforward - dot(omega_base_est, joint_axis)
torque_ref = direction * rate_PID(error = joint_rate_ref - measured_joint_rate)
```

这里的 `omega_base_est` 是剔除两关节运动后的基座角速度估计，不是底盘姿态测量；通过 `base_rate_body_rad_s/base_rate_valid` 发布。目标仍受机械角度、关节速度和输出轴扭矩限制。没有引入底盘四元数、额外姿态滤波框架或自动修改安装轴向；INS 参考系初始方向及实际偏航漂移需要实测。

统一急停入口为 `modules/motor/motor_task.c:MotorEmergencyStop`，watchdog/fatal 使用该入口：P630立即尝试零电流，MG立即尝试0x81，DM强制待停止帧到期并立即调用Control尝试FD。失败保留停止请求；timeout0仅保证不阻塞，不能保证总线不可用时物理停机，实机必须确认各电调/电机自身的通信超时停机。

## 3. 待确认实物参数

以下“实测值”列有意留空。零点可以真实为零，但必须连同对应确认位一起确认；不能靠非零与否推断已标定。合成参数仅在 `tests/fixtures/`，不得复制进实车配置。

配置入口是 `config/motor_config.h`、`config/imu_config.h`；冻结句柄在 `config/board_config.h`，CAN 实际时序在 Cube 配置中，确认位不修改硬件波特率。

| 宏/项目 | 物理意义与单位 | 实测值 |
|---|---|---|
| `MC02_WHEEL_LF/RF/LB/RB_ID`、对应 `*_DIRECTION` | 原四轮位置到 ID 映射；方向 ±1 | |
| `MC02_CHASSIS_MAX_MOTOR_RPM`、`MC02_CHASSIS_MAX_CURRENT_COMMAND` | 原底盘转子 RPM 上限；电流原始计数 | |
| `MC02_CHASSIS_SPEED_KP/KI/KD`、`*_INTEGRAL_LIMIT`、`*_OUTPUT_LIMIT` | 输入转子 deg/s，输出电流原始计数；积分按时间定义 | |
| `MC02_OPERATOR_MAX_LINEAR_MM_S`、`MC02_OPERATOR_MAX_YAW_RAD_S` | 原人工底盘 mm/s、rad/s | |
| 带载轮半径、轮位、`MC02_WHEEL_GEAR_RATIO` | 核对既有几何；mm、度、转子/轮轴比 | |
| `MC02_CAN2_BITRATE_CONFIRMED`、`MC02_CAN3_BITRATE_CONFIRMED` | CAN2（摩擦轮/Pitch）与CAN3（Yaw/MG）实测波特率匹配冻结总线；确认位，无量纲 | |
| `MC02_FRICTION_LEFT_ID`、`MC02_FRICTION_RIGHT_ID` | P630 节点 ID，无量纲 | |
| `MC02_FRICTION_DIRECTIONS` | 左/右应用转速到电机方向，±1 | |
| `MC02_FRICTION_MAX_RPM` | 左/右无额外减速摩擦轮的转子 RPM 上限 | |
| `MC02_FRICTION_CURRENT_LIMITS` | 左/右 P630 电流原始计数 | |
| `MC02_FRICTION_SPEED_PIDS` | 转子 deg/s → 电流原始计数 | |
| `MC02_MG_CAN_ID`、`MC02_MG_FEEDBACK_ID` | MG 节点与真实回复 ID，无量纲 | |
| `MC02_MG_PROTOCOL_VERSION` | 显式 236 或 240；只填 ID 与版本即可在 bench/mg4005 只读查询，禁止自动猜版本 | |
| `MC02_MG_DIRECTION`、`MC02_MG_REDUCTION_RATIO` | 方向 ±1；电机侧/输出轴比，无量纲 | |
| `MC02_MG_CURRENT_A_PER_LSB`、`MC02_MG_CURRENT_LIMIT_A` | 实际电流换算 A/LSB；允许电流 A | |
| `MC02_MG_MAX_OUTPUT_SPEED_RAD_S` | 输出轴速度上限 rad/s | |
| `MC02_MG_OUTPUT_ZERO_RAD` | 输出轴坐标中的机械零点 rad | |
| `MC02_MG_MIN_OUTPUT_POSITION_RAD`、`MC02_MG_MAX_OUTPUT_POSITION_RAD` | 输出轴机械范围 rad；下限必须小于上限才允许 A4 | |
| `MC02_YAW_CAN_ID/MASTER_ID`、`MC02_PITCH_CAN_ID/MASTER_ID` | ESC_ID 已冻结：Yaw=0x02(CAN3)、Pitch=0x01(CAN2)；Master ID待读回，同总线须唯一且不能与同总线其它反馈帧冲突 | |
| `MC02_YAW_POSITION_LIMIT_RAD`、`MC02_PITCH_POSITION_LIMIT_RAD` | 实际 PMAX 对称协议量程 rad | |
| `MC02_YAW_VELOCITY_LIMIT_RAD_S`、`MC02_PITCH_VELOCITY_LIMIT_RAD_S` | 实际 VMAX 协议量程 rad/s | |
| `MC02_YAW_TORQUE_LIMIT_NM`、`MC02_PITCH_TORQUE_LIMIT_NM` | 实际 TMAX 协议量程 Nm；名称虽含LIMIT，不是应用允许扭矩 | |
| `MC02_GIMBAL_DIRECTIONS`、`MC02_GIMBAL_EXTERNAL_RATIOS` | 电机输出到关节方向 ±1；额外传动比 | |
| `MC02_GIMBAL_JOINT_ZEROS_RAD` | 电机反馈坐标下机械零点 rad | |
| `MC02_GIMBAL_MIN_ANGLES_RAD`、`MC02_GIMBAL_MAX_ANGLES_RAD` | Yaw/Pitch 关节机械范围 rad | |
| `MC02_GIMBAL_MAX_SPEEDS_RAD_S` | Yaw/Pitch 关节速度上限 rad/s | |
| `MC02_GIMBAL_TORQUE_LIMITS_NM` | J4310输出轴实际允许扭矩指令 Nm | |
| `MC02_GIMBAL_POSITION_PIDS`、`MC02_GIMBAL_VELOCITY_PIDS` | 角度 rad → 关节 rad/s；关节 rad/s → 电机输出轴 Nm | |
| `MC02_GIMBAL_AXES_HOME`、`MC02_GIMBAL_KINEMATICS_CONFIRMED` | 零Pitch时两关节正轴单位向量、串联顺序及零位确认，无量纲 | |
| `MC02_IMU_SENSOR_TO_GIMBAL_Q` | 传感器到云台刚体坐标旋转四元数，w/x/y/z，无量纲 | |
| `MC02_IMU_GYRO_BIAS_RAD_S`、`MC02_IMU_ACCEL_SCALE` | 三轴零偏 rad/s；加速度比例，无量纲 | |
| `MC02_IMU_INSTALLATION_CONFIRMED`、`MC02_IMU_BIAS_CONFIRMED` | 安装/零偏确认，无量纲 | |
| 各电机内部通信超时、内部电流/扭矩限制 | 厂家只读回或人工配置确认；ms、A/Nm，记录于台架日志 | |
| 实际摩擦轮工作转速、拨弹单次行程/速度 | 上层命令所用目标；RPM、输出轴 rad/rad/s | |

`MC02_CHASSIS_PROFILE_CONFIRMED`、`MC02_FRICTION_PROFILE_CONFIRMED`、`MC02_GIMBAL_PROFILE_CONFIRMED`、`MC02_J4310_PROTOCOL_CONFIRMED` 等仍是其他设备/底盘确认门；MG 不再使用冗余确认宏，通信参数有效即只读登记、运动参数全部有效才解锁输出。J4310 协议确认包括实机型号/固件、MIT模式、P/V/T量程及内部限流；MG 仍需人工核对实机版本、协议及电流比例后填写参数。

`MC02_ACTUATOR_COMMAND_TIMEOUT_MS/FEEDBACK_TIMEOUT_MS`、`MC02_MG_CONTROL_PERIOD_MS` 是现有软件调度策略，单位 ms，现场根据实际反馈周期确认。`MC02_P630_ENCODER_CONFIRMED` 只控制已核实的 P630 位置有效位；MG 旧被动宏已删除，0x90/0x94 只作原始诊断，不能当作独立双编码器映射。

## 4. 实际参考资料、版本与许可

完整文件哈希见 [UPSTREAM_REFERENCES.md](UPSTREAM_REFERENCES.md)；本次 MG 新增官网资料、版本差异、缺失项及下载包哈希见 [MG_PROTOCOL_RESEARCH.md](MG_PROTOCOL_RESEARCH.md)。以下记录本次主动链路实际采用的内容；厂家资料用于协议事实，GPL 代码只研究，未移植。

| 来源/固定版本 | 实际阅读文件或章节 | 许可与本工程采用方式 |
|---|---|---|
| 跃鹿 MC02 `14ea0f490ba984015f775c39da75887b6cfe446c` | `bsp/can/bsp_can.c`、电机模块、`modules/algorithm/controller.c` | MIT；在既有 C BSP/PID/任务上增量适配，不引入新运行库 |
| Meta-Team `Meta-Embedded-NG`，`a0ebb9596b9cf5a827140eb4209af1628ea67525` | `module/motor/DMmotor/dmmotor.c/.h`、`application/gimbal/2yaw_gimbal.c` | MIT；核对MIT位打包、目标与反馈分工和运动基座补偿关系；不复制量程、PID、安装轴或自动使能/校零行为 |
| NJUPT `630`，`9178e8fac4209e49989565b160a6c7611e0ae7bd` | `applications/app_custom_can_dji.c` | GPL-3.0-or-later；研究P630真实分组、RPM、电流比例、温度/故障字段；继续使用现有MIT DJImotor适配协议 |
| J4310-2EC V1.2 使用说明书V1.4、V1.1 使用说明书V1.3，均2026-09-14 | 第10–19页；模式、MIT帧、状态、FC/FD及参数定义 | 厂家文档版权；作为协议主要依据，实机量程须另读回 |
| dmBots `damiao-document`，`5e5a6932b8f013636415174c7433b9685ba24aa2` | 达妙通用驱动协议V1.4，2024-03-06 | 未见统一代码授权；仅作历史协议对照，优先采用对应J4310手册 |
| UIC `UICRM-Embedded`，`f57b5cc1c52f611bd3474a4e59491578fc2ea80e` | `boards/drivers/src/Motor/DmMotorBase.cpp`及头文件 | GPL-3.0-or-later；仅交叉核对MIT帧和显式Enable/Disable，不移植其C++框架、自动清错/重启逻辑 |
| 瓴控 CAN V2.36 `20260326142653f.pdf`、V2.40 `20261207174955f.pdf` | 状态、0x90/92/94、A2/A4、参数查询章节 | 厂家资料；明确版本分支和字段单位，无厂家代码复制 |
| MG40–50用户手册 `20260609135629f.pdf`、厂家MG4005E-i10v3页及双编码器图 | 型号、电流比例差异、18位主/14位辅物理结构、升级副作用 | 厂家资料；不把通用协议值直接当作实机标定 |
| 厂家 `LK-demo-MCF302CB-CAN` | `Core/Src/main.c`、Read me、主控HEX与上位机包目录 | 用户代码仅供参考、未见明确移植授权；只研究。其HEX是F302主控例程，不是匹配的MG电机固件 |
| `aliahumanoid/alia-humanoid-core`，`ee45d5ba60fb3b6c421f90be96142f4a21918e0e` | `LKM_Motor.cpp/.h`、`motor_can_bench.py` | GPLv3；仅协议研究，多型号默认值不作为本车物理映射 |

同一物理总线上的J4310设备ID低8位与Master ID仍去重，跨总线相同ID不视为冲突。J4310第12页文字称节点ID取低8位，但反馈字节表和第14页调试界面只有低4位ID，高4位为状态。因此接收仍依赖唯一Master ID，低4位只作候选验证，并保留寄存器回复歧义统计。

## 5. 编译与测试记录

使用 Arm GNU Toolchain 14.2.Rel1（GCC 14.2.1）、Windows MinGW GCC 8.1.0 与 Python 执行。以下命令均已实际执行，退出码为0。主机编译统一为 C11、`-Wall -Wextra -Werror`。

| 验证命令/配置 | 结果 | 说明 |
|---|---|---|
| `python tests/run_offline_tests.py` | 29种原生可执行配置及协议工具检查通过 | 2026-12-15 拓扑调整后复核；覆盖新CAN2/CAN3设备归属、跨总线RX ID隔离、分总线bus-off与只收无主动发送 |
| `mingw32-make -s -j8 all diagnostic chassis-feedback synthetic reference-check actuators-synthetic` | 全部通过（2026-12-15 复核） | 默认、诊断、CAN1只收、底盘合成、参考对象、九电机合成；另通过只读 MG 台架与CAN2/CAN3只收构建 |
| `mingw32-make BENCH=mg4005 ...` | 通过 | 独立只读 MG 台架镜像已改为CAN3（PD12/PD13），无未定义符号；见 `bench/mg4005/README.md` |
| `mingw32-make BUILD_DIR=build/passive EXTRA_DEFS="-include tests/fixtures/passive_motors_profile.h"` | 通过 | CAN2只收摩擦轮+Pitch、CAN3只收Yaw+MG；跨总线相同RX ID合成用例；无运动发送入口 |
| `mingw32-make BUILD_DIR=build/dbus EXTRA_DEFS="-DMC02_OPERATOR_USE_VTM=0"` | 通过 | 保留DBUS人工底盘构建 |
| `mingw32-make RTT=1 BUILD_DIR=build/rtt` | 通过 | 保留RTT日志构建 |
| `mingw32-make BENCH=j4310 EXTRA_DEFS="-include tests/fixtures/j4310_bench_profile.h"` | 通过 | 保留独立J4310只收台架 |
| `arm-none-eabi-nm -u`，全部9个链接镜像 | 无未定义符号 | 九电机镜像同时保留 `ShootTask/GimbalTask/DJIMotorControl/MGTask/DMMotorControl/MotorEmergencyStop` |
| `git diff --check` | 通过 | 修改与新增源文件格式检查 |

本机 make 为 `D:/mingw64/bin/mingw32-make.exe`，各ARM命令实际追加 `GCC_PATH=C:/Users/marui/AppData/Local/Temp/ghost-manta-toolchain/bin`。ARM全构建日志在 `build/motor-control-final-profiles.log`，兼容构建在 `build/motor-control-{passive,dbus,rtt,j4310}.log`；最终主机日志在 `build/motor-control-offline-final.log`。日志为本机产物，不提交仓库；CI已增加 `actuators-synthetic`，远端CI尚未执行。

P630新增测试覆盖独立目标/槽位停止、1..4与5..8分组、速度反馈及故障；原有四种CAN1配置全部通过。MG测试覆盖V236/V240字段、0x92符号扩展、只读轮询/参数查询、88后的真实ON确认、位置模式先等新鲜0x92、A2/A4字节与单位、短反馈期限下控制不被查询饿死、冷启动位置模式、跨tick更新、停止/失能回包、失能清故障与故障联锁。默认应用以及误开确认位但参数仍空的配置均零注册、零CAN发送。合成应用链接真实Gimbal/Shoot、五台设备驱动、PID、MotorManager和Safety；CAN/INS使用有限mock，覆盖外传动/负方向、±179°短弧、旋转基座补偿、5ms/1ms交接、独立摩擦轮故障、MG速度/位置、失联与Stop抢占旧命令。DM驱动专项还链接实际CAN BSP及HAL FIFO接收路径。

本轮工作树验收镜像的链接布局如下，RAM含链接脚本预留的C堆/MSP栈区域，不代表运行时已用堆或栈水位；提交后来源字符串变化可能造成少量Flash差异。

| 镜像 | Flash，B | AXI RAM布局，B |
|---|---:|---:|
| 默认 / diagnostic | 105704 | 97104 |
| chassis-feedback | 107568 | 103088 |
| synthetic | 110504 | 103184 |
| actuators-synthetic，九电机 | 116648 | 103568 |
| CAN2/CAN3只收 | 110360 | 103088 |
| DBUS | 103640 | 97136 |
| RTT | 105240 | 97008 |
| 独立J4310只收 | 7672 | 41296 |

首轮reference-check发现旧裁判UI仍使用 `lid_mode_e`，恢复兼容枚举后重跑通过。参考LK9025保留原有未用变量警告，独立bench保留newlib/nosys未实现系统调用警告。最终无未解决的编译、链接或离线断言失败；硬件时序、栈最低余量和真实控制性能尚未测量。

J4310测试已经覆盖：初始化无TX、显式FC、等待真实使能反馈、MIT字节端点与FF限幅、两轴区分、FD失败后同tick急停重试、设备/命令/反馈/总线/Safety故障锁存、清本地故障不自动重启、任务快照后停止竞态、CAN ISR跨tick发布新反馈、禁止误发校零/清错管理帧。

合成目标只验证计算和链路，`synthetic`与`actuators-synthetic`镜像不得烧录实车。没有执行实物烧录、上电驱动或机械运动测试。

## 6. 剩余工作与联调观察点

1. 已实现：四类设备的实际控制路径、Shoot/Gimbal接口、显式版本/配置门、必要停止与故障处理；没有增加独立电机任务、动态设备系统或第三方依赖。
2. 已通过离线验证：31种主机配置及协议工具、9个ARM链接镜像与参考源码编译；具体范围见第5节。测试没有替代实机响应和标定验证。
3. 等待实物参数：逐台读取型号、固件、ID、波特率、范围及内部限制，填写第3节，再按轴/电机逐步确认方向、零位、PID与机械行程。
4. 等待资料/实物确认：MG 独立两物理编码器实时 CAN 映射与匹配固件镜像仍缺失；V2.40 公开 0x20 对齐及关联参数但不提供两路独立实时角字段。当前 0x92/R 公共坐标与 0x90/0x94 原始诊断不能消除这项缺口。
5. 等待实车联调：验证各电机命令周期、反馈延迟、断线/总线恢复与设备端超时，随后验证云台安装旋转、关节轴方向、姿态模式和旋转底盘下补偿。滑环传输、零力停止后的惯性及真实输出限制均需现场记录。

首次联调观察 `ShootReadFeedback()` 的configured/online/enabled mask、目标/实际RPM、loader有效位与faults；观察 `GimbalReadFeedback()` 的关节/IMU/base-rate有效位、参考速度、扭矩与faults；同时查看`mc02_motors`、`mc02_can_diagnostics`、`DMMotorReadStatus()`及`MGReadStatus()`的原始帧/设备状态/本地故障。只在停止模式显式清本地锁存，再给新的周期目标；不通过清错、校零或改电机寄存器掩盖安装/协议问题。
