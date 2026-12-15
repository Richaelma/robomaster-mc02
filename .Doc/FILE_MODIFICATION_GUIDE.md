<!-- @file FILE_MODIFICATION_GUIDE.md；按功能查找修改入口。
Copyright (c) 2026 Richaelma.
@last_modified_by Richaelma
@last_modified 2026-12-15
适用现有仓库许可，引用和第三方声明保持原有归属。 -->
# RoboMaster MC02 文件修改导航表

本表针对功能基线 `bb80ccc`，与 [README](../README.md) 配套。先确认要修改的是目标/业务、物理配置、协议还是硬件收发，再进入对应文件，避免跨层修改。

## 整车与任务

| 功能 | 优先文件 | 核心入口 | 配置入口与注意事项 |
|---|---|---|---|
| 启动顺序 | [robot.c](../application/robot.c)、[main.c](../Core/Src/main.c) | `RobotInit`、`main` | 设备登记先于调度，INS初始化在StartINS，USB在Default；Cube修改只放可保留区 |
| 应用顺序 | [robot.c](../application/robot.c) | `RobotTask` | 固定RobotCMD→Chassis→Gimbal→Shoot，电机发帧在独立Motor任务 |
| 任务周期 | [robot_config.h](../config/robot_config.h)、[robot_task.c](../application/robot_task.c) | `StartINS/Motor/Robot/Safety/Telemetry`、`EndPeriod` | 周期宏以ms计，真实执行耗时/间隔需测量，改周期要复核驱动分频与期限 |
| 优先级/栈 | [robot_task.c](../application/robot_task.c)、[freertos.c](../Core/Src/freertos.c) | `OSTaskInit`、`MX_FREERTOS_Init` | 五业务任务与Default分开创建，栈深度为32位字；保留原第三方/Cube声明 |
| 冻结硬件接口 | [board_config.h](../config/board_config.h)、[资源图](MC02_RESOURCE_MAP.md) | `MC02_*_CAN_HANDLE`、`MC02_*_UART` | 不能因软件方便改变CAN1/2/3、UART或SPI分配；修改需有硬件依据 |

## 底盘、云台与发射

| 功能 | 优先文件 | 核心入口 | 配置入口与注意事项 |
|---|---|---|---|
| 人工按键/摇杆 | [robot_cmd.c](../application/cmd/robot_cmd.c) | `ReadOperator`、`RobotCMDTask` | `communication_config.h`选择VTM/DBUS；运动上限在motor_config.h |
| 停止回中/重新使能 | [operator_state.h](../application/cmd/operator_state.h) | `OperatorUpdate`、`OperatorNeutralStop` | 保留epoch变化、失联和模式变化撤销旧使能；不要只看一个开关位 |
| 底盘目标与联锁 | [chassis.c](../application/chassis/chassis.c) | `InitWheels`、`UpdateWheelDrive`、`ChassisTask` | `MC02_WHEEL_*`、`MC02_CHASSIS_*`；车体mm/s、rad/s到转子deg/s |
| 全向轮几何/解算 | [omni_kinematics.c](../application/chassis/omni_kinematics.c)、[接口](../application/chassis/omni_kinematics.h) | `OmniKinematicsInit`、`OmniMotorTargets`、`OmniBodyVelocity` | 轮心mm、滚动角deg；转子/轮端比只计一次，转速同比限幅；不是完整里程计 |
| 云台关节/姿态目标 | [gimbal.c](../application/gimbal/gimbal.c)、[接口](../application/gimbal/gimbal.h) | `GimbalInit`、`GimbalSetCommand`、`GimbalTask` | `MC02_GIMBAL_*`；Yaw=CAN3(ESC_ID 0x02)、Pitch=CAN2(ESC_ID 0x01)，两路波特率确认才登记；FREE关节rad、GYRO参考系ZYX rad，目标必须周期刷新 |
| 旋转基座补偿 | [gimbal.c](../application/gimbal/gimbal.c) | `OrientationError`、`GimbalTask` | 轴向与安装确认后使用gyro-J*qdot；这是基座角速度估计，没有底盘IMU |
| 左右摩擦轮 | [shoot.c](../application/shoot/shoot.c) | `InitFriction`、`ShootSetCommand`、`ShootTask` | `MC02_FRICTION_*`；上层转子RPM，驱动速度环deg/s，两个槽独立停机 |
| MG拨弹速度/位置 | [shoot.c](../application/shoot/shoot.c)、[mg_motor.h](../modules/motor/LKmotor/mg_motor.h) | `MGEnable`、`MGSetSpeed`、`MGSetPosition`、`MGStop`、`MGDisable` | `MC02_MG_*`；绑定CAN3，主动输出需CAN3波特率确认；只填ID/版本先只读；输出轴rad/s或相对机械零点rad，A4须范围有效并先确认内部限流 |
| 发射状态/新策略 | [shoot.h](../application/shoot/shoot.h)、[shoot.c](../application/shoot/shoot.c) | `ShootReadFeedback`、`ShootTask` | 当前是基本启停/期限/故障；弹速、单发/连发与热量策略均需另行明确需求 |

## 电机协议与反馈

| 功能 | 优先文件 | 核心入口 | 配置入口与注意事项 |
|---|---|---|---|
| P630/M3508 | [dji_motor.c](../modules/motor/DJImotor/dji_motor.c)、[接口](../modules/motor/DJImotor/dji_motor.h) | `DecodeDJIMotor`、`DJIMotorInitP630Wheel/Speed`、`DJIMotorControl` | 大端反馈/组帧、转子RPM、D7故障；四轮同组保护，摩擦轮逐槽保护 |
| MG V236/V240 | [mg_motor.c](../modules/motor/LKmotor/mg_motor.c)、[lk_feedback.c](../modules/motor/LKmotor/lk_feedback.c) | `MGInit`、`Receive`、`MGTask`、`LKMGFeedbackDecodeVersion`、`MGReadParameter` | 实车CAN3，诊断/发布总线由配置句柄映射；显式版本、AckID、电流比例；只读/运动分离；0x92/R为推导坐标，0x90/0x94仅诊断；旧LK9025已归档到reference/lk9025 |
| J4310 MIT | [dmmotor.c](../modules/motor/DMmotor/dmmotor.c)、[dm_feedback.c](../modules/motor/DMmotor/dm_feedback.c) | `DMMotorInit`、`PackMIT`、`DMMotorControl`、`DmFeedbackDecode` | 每轴按句柄绑定CAN总线（Yaw CAN3/Pitch CAN2），诊断与发布使用同一总线；ESC_ID 0x02/0x01已冻结，MST_ID与PMAX/VMAX/TMAX待实机读回；不自动FB/FE或写寄存器 |
| 统一反馈表 | [motor_manager.c](../modules/motor/motor_manager.c)、[接口](../modules/motor/motor_manager.h) | `MotorManagerPublish/Read/ConfigValid` | 静态九槽，configured是身份、online是新鲜帧、valid是逐字段可用，均非输出授权 |
| 只收与统一更新 | [motor_task.c](../modules/motor/motor_task.c) | `MotorFeedbackInit/Task`、`MotorControlTask` | CAN2只收摩擦轮+Pitch，CAN3只收Yaw+MG；只收与对应主动登记互斥，避免重复rx_id；MG主动/只收都需明确版本 |
| CAN底层 | [bsp_can.c](../bsp/can/bsp_can.c)、[接口](../bsp/can/bsp_can.h) | `CANRegister`、`ReceiveFIFO`、`CANTransmit`、`CANServiceTask` | 回调运行在ISR，不能阻塞；timeout0只入队一次，恢复不自动解除运动故障 |

协议版本、原始文档页码和许可依据见 [UPSTREAM_REFERENCES](UPSTREAM_REFERENCES.md) 与 [MG_PROTOCOL_RESEARCH](MG_PROTOCOL_RESEARCH.md)。改协议时先读实际字节布局，保留原始帧和有效位，不凭型号猜数值。

## INS、数学和基础服务

| 功能 | 优先文件 | 核心入口 | 配置入口与注意事项 |
|---|---|---|---|
| IMU安装/零偏/温控 | [imu_config.h](../config/imu_config.h) | `MC02_IMU_*` | 旋转为传感器→云台刚体，q={w,x,y,z}；未确认只诊断，温控另有确认门 |
| BMI088 SPI采样 | [BMI088driver.c](../modules/imu/BMI088driver.c)、[BMI088Middleware.c](../modules/imu/BMI088Middleware.c) | `BMI088Init/Read`、`BMI088CalibrateGyro` | SI输出，SPI失败不刷新有效样本，静态标定仅显式执行 |
| INS快照 | [ins_task.c](../modules/imu/ins_task.c)、[接口](../modules/imu/ins_task.h) | `INS_Init`、`INS_Task`、`INSReadSnapshot` | q测量坐标→重力参考；旧姿态字段度制Pitch=X/Roll=Y，与标准ZYX不能混用 |
| 姿态EKF | [QuaternionEKF.c](../modules/algorithm/QuaternionEKF.c)、[kalman_filter.c](../modules/algorithm/kalman_filter.c) | `IMU_QuaternionEKF_Init/Update`、`Kalman_Filter_Update` | gyro rad/s、accel m/s²、dt秒；保留Wang Hongxi等原作者声明，无绝对Yaw观测 |
| PID/串级 | [controller.c](../modules/algorithm/controller.c)、[接口](../modules/algorithm/controller.h) | `PIDInit/Reset/CalculateWithDt`、`PIDCascadeCalculateWithDt` | 输出/积分限幅同单位，增益依实际物理环；不能直接复制另一台机器PID |
| 四元数/滤波 | [control_math.c](../modules/algorithm/control_math.c)、[接口](../modules/algorithm/control_math.h) | `QuaternionRotate/InverseRotate`、`ControlLowPass/Ramp` | 标准ZYX rad；RC/dt为秒，旋转必须说明源与目标坐标 |
| 应用消息 | [message_center.c](../modules/message_center/message_center.c)、[接口](../modules/message_center/message_center.h) | `PubRegister/PushMessage`、`SubRegister/GetMessage` | 静态登记，按值复制，队列1覆盖旧参考；不是可靠事件队列 |
| 设备生命计数 | [daemon.c](../modules/daemon/daemon.c) | `DaemonRegister/Reload/Task` | tick默认10 ms，回调在Safety上下文，不代替电机毫秒时间戳联锁 |
| 安全与统一停止 | [safety.c](../modules/safety/safety.c)、[motor_task.c](../modules/motor/motor_task.c) | `SafetyUpdateChassis`、`SafetyLatchCritical`、`MotorEmergencyStop` | 分清系统故障、四轮与各设备锁存；总线失效下只能尽力提交停止 |
| 看门狗/运行统计 | [robot_task.c](../application/robot_task.c)、[diagnostics.c](../modules/diagnostics/diagnostics.c) | `CheckWatchdog`、`DiagnosticsTaskBegin/End` | 目标周期不是实测值，栈水位为字，静态链接占用不是当前运行堆余量 |

## 外部通信、构建与文档

| 功能 | 优先文件 | 核心入口 | 配置入口与注意事项 |
|---|---|---|---|
| VTM/DBUS接收 | [vtm_operator.c](../modules/remote/vtm_operator.c)、[remote_control.c](../modules/remote/remote_control.c) | `VtmOperatorInit/Read`、`RemoteControlInit/Read` | `communication_config.h`选择来源；USART10引用波特率宏，UART5按Cube配置 |
| 裁判系统 | [rm_referee.c](../modules/referee/rm_referee.c)、[referee_stream.c](../modules/referee/referee_stream.c)、[referee_data.c](../modules/referee/referee_data.c) | `RefereeRxCallback`、`RefereeStreamFeed`、`RefereeReadData` | 显式2027布局、CRC/长度/时效；旧UI不在运行路径 |
| NUC遥测 | [master_process.c](../modules/master_machine/master_process.c)、[diagnostic_protocol.c](../modules/master_machine/diagnostic_protocol.c) | `VisionSetAltitude/Send`、`MC02DiagnosticEncode/Decode` | 22 B SeaSky度制姿态和42 B诊断分开；尚无视觉目标到Gimbal的链路 |
| USB设备接入 | [usbd_cdc_if.c](../USB_DEVICE/App/usbd_cdc_if.c)、[freertos.c](../Core/Src/freertos.c) | CDC回调、`StartDefaultTask` | 保留ST原始许可，Cube修改放USER CODE，不能覆盖未完成IN缓冲 |
| 外设时序与DMA | `Core/Src/`、[Basic_Framework_MC02.ioc](../Basic_Framework_MC02.ioc) | `MX_*_Init` | 生成配置与源码一致；D-cache启用须先解决DMA内存/缓存一致性 |
| 构建源与配置 | [Makefile](../Makefile)、[firmware.yml](../.github/workflows/firmware.yml) | `all/diagnostic/chassis-feedback/synthetic/actuators-synthetic/reference-check` | C_SOURCES为运行源，REFERENCE_SOURCES仅编译检查；切宏换BUILD_DIR |
| 主机验证 | [run_offline_tests.py](../tests/run_offline_tests.py)、`tests/test_*.c` | `CASES`及各回归主函数 | 不增加无效覆盖指标；只测协议、数值、失联及关键联锁 |
| 合成参数 | `tests/fixtures/` | 各测试配置头 | 不能复制进实物config，也不能把合成镜像直接烧录实车 |
| 台架验证 | [bench/j4310/README](../bench/j4310/README.md)、[bench/mg4005/README](../bench/mg4005/README.md) | `BENCH=j4310`、`BENCH=mg4005` | 独立入口；MG默认只读，运动模式需显式编译参数 |
| 维护与许可 | [README](../README.md)、[UPSTREAM_REFERENCES](UPSTREAM_REFERENCES.md)、[LICENSE](../LICENSE) | 文件头、`.Doc/CHANGELOG.md`、Git提交 | 保留上游作者/许可；不把修改人写成全部原始作者 |

## 修改后的核对顺序

1. 先按 [标定清单](CALIBRATION_CHECKLIST.md) 判断是可选软件策略还是必须实测的物理量。`MC02_IMU_ACCEL_LPF_RC_S`当前未被运行代码使用，受控电源状态宏也不会自动驱动GPIO。
2. 修改目标的来源/单位与消费者同时核对。数据经过坐标或单位转换时，在转换边界更新注释，避免只改字段名。
3. 纯文档/注释先检查 `git diff --check` 和非注释代码一致性；行为、协议或参数改变时运行对应离线测试与ARM构建，更新实际验证记录。
4. 实车先只收读回，再单设备限流标定与失联停车，最后组合控制。软件验证通过不能替代现场授权与实物验收。
