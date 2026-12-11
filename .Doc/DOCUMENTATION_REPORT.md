<!-- @file DOCUMENTATION_REPORT.md；本轮文档、注释与版权整理记录。
Copyright (c) 2026 Richaelma.
@last_modified_by Richaelma
@last_modified 2026-12-12
原始来源与第三方许可不变。 -->
# 工程文档、源码注释与版权整理报告

本轮从 `codex/motor-control-chain` 的功能提交 `bb80ccc` 建立独立分支 `codex/project-documentation`。日期2026-12-12，最后修改人Richaelma。开始时仅有未跟踪 `.waylog/`，其内容未改动。

## 1. README 总入口

根 [README](../README.md) 已按任务书整理为20章，依次覆盖项目、硬件、分层、目录、启动、FreeRTOS、CAN、六个控制对象、底盘、云台、发射、MotorManager/MessageCenter、INS/算法、Safety/Diagnostics、裁判/NUC、配置、编译、修改入口、已知限制及版权。包含硬件、软件层次、CAN链路三幅Mermaid图，任务/单位/配置/入口对照表，并链接现有协议与验收文档。

旧README的上游历史部分完整转存至 [UPSTREAM_README](UPSTREAM_README.md)，保留原引用与致谢，标记旧硬件示例和链接基准；归档时仅清理5处原有空白排版错误，使新增文件通过diff检查。它是历史资料，不与当前MC02总入口混用。新README明确整车九台电机、INS在任务首次运行初始化、Default初始化USB，以及尚未接通视觉控制/遥控云台发射映射的边界。

## 2. 注释与模块覆盖

| 范围 | 已补说明 | 修改导航 |
|---|---|---|
| 5份config头 | 作用、范围、填写/测量依据、输出影响、重新编译；重要宏逐个写明单位 | [配置章节](../README.md#16-配置文件说明) |
| Application | 文件职责、任务/周期、目标来源与去向；初始化、底盘、云台、发射核心函数 | [功能导航](FILE_MODIFICATION_GUIDE.md) |
| P630驱动 | 静态实例、转子RPM→deg/s、速度PID、电流计数、大端字节、分组/逐槽保护 | [电机链路](MOTOR_CONTROL_CHAIN.md) |
| MG驱动 | V236/V240、AckID、启停、A2/A4小端字段、输出轴换算、内限流与双编码器缺口 | [MG协议研究](MG_PROTOCOL_RESEARCH.md) |
| J4310驱动 | ESC_ID/MST_ID、MIT位段、16/12/12回包、量程来源、FC/FD和管理帧边界 | [电机链路](MOTOR_CONTROL_CHAIN.md) |
| INS/BMI088 | 采集与失败传播、q和测量坐标、安装旋转、旧度制字段、快照与标定确认 | [算法说明](CONTROL_ALGORITHMS.md) |
| PID/四元数/Kalman | 增益/限幅单位、dt秒、源/目标旋转方向、重力初态和Yaw观测边界 | [算法导航](FILE_MODIFICATION_GUIDE.md) |
| CAN/消息/安全/诊断/Daemon | ISR/任务上下文、静态登记、按值复制、覆盖规则、故障锁存、心跳与统计单位 | [运行说明](../README.md#14-safety-和-diagnostics) |
| 裁判/USB/VTM | 接收→解析→快照、缓冲所有权、时效、旧协议兼容与当前业务范围 | [通信说明](COMMUNICATION_PROTOCOLS.md) |
| 本项目测试/fixture/替身/bench | 简洁文件头、使用范围、合成参数不是实物标定；未逐行重复解释测试断言 | [测试入口](../tests/run_offline_tests.py) |

修正了与当前实现不符的旧说明：INS不能在RTOS初始化的旧提示、电机实例malloc描述、P630发送高低字节注释、消息发布返回订阅者数量、CAN timeout未来改us的旧提示，以及旧MG被动段落被误作当前主动协议的风险。所有修正仅涉及注释或文档。

USART10初始化实际引用 `MC02_OPERATOR_BAUD_RATE`，现在说明它会改变USART10配置而不是VTM注册校验；`MC02_IMU_ACCEL_LPF_RC_S`当前未被运行路径引用，已明确预留状态。受控电源宏也不被描述为能自动打开GPIO。

## 3. 版权与文件头

以本仓库上游对象 `14ea0f4` 的路径和原文件头为来源边界，结合已有 [UPSTREAM_REFERENCES](UPSTREAM_REFERENCES.md) 保留作者、版本、历史日期与许可。新增本项目文件写Richaelma版权，继承文件只写维护者与本次修改日期；不把修改人替换成原始作者。

- 88个本项目新增C/H（含测试与最小接口替身）具备 `Copyright (c) 2026 Richaelma`、`@last_modified_by Richaelma`和 `@last_modified 2026-12-12`。
- 42个继承C/H保留原作者/原日期/原版权，补 `@modified_by`、最后修改人和本次日期，不添加独占原创归属。
- 重要项目文档具备同类中文用途与维护记录；历史README仅标维护，不改标为本项目原创。
- 根 [LICENSE](../LICENSE) 与 `bb80ccc` 逐字节相同，仍为原MIT文本和 `Copyright (c) 2024 LitzJ`。
- `Core/`、`Drivers/`、`Middlewares/`、`USB_DEVICE/` 未修改；ST、Arm、FreeRTOS、SEGGER及各组件原始条款原样保留。
- 未移植新第三方代码、未新增许可协议、未改Makefile、配置值、函数签名或控制语句。

<details>
<summary>新增本项目版权头的88个C/H文件</summary>

- [application/chassis/omni_kinematics.c](../application/chassis/omni_kinematics.c)
- [application/chassis/omni_kinematics.h](../application/chassis/omni_kinematics.h)
- [application/cmd/operator_state.h](../application/cmd/operator_state.h)
- [application/robot_task.c](../application/robot_task.c)
- [bench/j4310/j4310_bench_main.c](../bench/j4310/j4310_bench_main.c)
- [config/board_config.h](../config/board_config.h)
- [config/communication_config.h](../config/communication_config.h)
- [config/imu_config.h](../config/imu_config.h)
- [config/motor_config.h](../config/motor_config.h)
- [config/robot_config.h](../config/robot_config.h)
- [modules/algorithm/control_math.c](../modules/algorithm/control_math.c)
- [modules/algorithm/control_math.h](../modules/algorithm/control_math.h)
- [modules/diagnostics/diagnostics.c](../modules/diagnostics/diagnostics.c)
- [modules/diagnostics/diagnostics.h](../modules/diagnostics/diagnostics.h)
- [modules/master_machine/diagnostic_protocol.c](../modules/master_machine/diagnostic_protocol.c)
- [modules/master_machine/diagnostic_protocol.h](../modules/master_machine/diagnostic_protocol.h)
- [modules/motor/DMmotor/dm_feedback.c](../modules/motor/DMmotor/dm_feedback.c)
- [modules/motor/DMmotor/dm_feedback.h](../modules/motor/DMmotor/dm_feedback.h)
- [modules/motor/LKmotor/lk_feedback.c](../modules/motor/LKmotor/lk_feedback.c)
- [modules/motor/LKmotor/lk_feedback.h](../modules/motor/LKmotor/lk_feedback.h)
- [modules/motor/LKmotor/mg_motor.c](../modules/motor/LKmotor/mg_motor.c)
- [modules/motor/LKmotor/mg_motor.h](../modules/motor/LKmotor/mg_motor.h)
- [modules/motor/motor_manager.c](../modules/motor/motor_manager.c)
- [modules/motor/motor_manager.h](../modules/motor/motor_manager.h)
- [modules/referee/referee_data.c](../modules/referee/referee_data.c)
- [modules/referee/referee_data.h](../modules/referee/referee_data.h)
- [modules/referee/referee_stream.c](../modules/referee/referee_stream.c)
- [modules/referee/referee_stream.h](../modules/referee/referee_stream.h)
- [modules/remote/vtm_operator.c](../modules/remote/vtm_operator.c)
- [modules/remote/vtm_operator.h](../modules/remote/vtm_operator.h)
- [modules/safety/safety.c](../modules/safety/safety.c)
- [modules/safety/safety.h](../modules/safety/safety.h)
- [tests/chassis_drive_stubs/arm_math.h](../tests/chassis_drive_stubs/arm_math.h)
- [tests/chassis_drive_stubs/bsp_dwt.h](../tests/chassis_drive_stubs/bsp_dwt.h)
- [tests/chassis_drive_stubs/bsp_log.h](../tests/chassis_drive_stubs/bsp_log.h)
- [tests/chassis_drive_stubs/fdcan.h](../tests/chassis_drive_stubs/fdcan.h)
- [tests/chassis_drive_stubs/ins_task.h](../tests/chassis_drive_stubs/ins_task.h)
- [tests/chassis_drive_stubs/main.h](../tests/chassis_drive_stubs/main.h)
- [tests/chassis_drive_stubs/master_process.h](../tests/chassis_drive_stubs/master_process.h)
- [tests/chassis_omni_test.c](../tests/chassis_omni_test.c)
- [tests/dbus_operator_stubs/usart.h](../tests/dbus_operator_stubs/usart.h)
- [tests/dm_feedback_test.c](../tests/dm_feedback_test.c)
- [tests/fixtures/actuator_profile.h](../tests/fixtures/actuator_profile.h)
- [tests/fixtures/can2_feedback_profile.h](../tests/fixtures/can2_feedback_profile.h)
- [tests/fixtures/dm_control_profile.h](../tests/fixtures/dm_control_profile.h)
- [tests/fixtures/j4310_bench_profile.h](../tests/fixtures/j4310_bench_profile.h)
- [tests/fixtures/mg_control_profile.h](../tests/fixtures/mg_control_profile.h)
- [tests/fixtures/mg_feedback_profile.h](../tests/fixtures/mg_feedback_profile.h)
- [tests/fixtures/omni_profile.h](../tests/fixtures/omni_profile.h)
- [tests/fixtures/passive_motors_profile.h](../tests/fixtures/passive_motors_profile.h)
- [tests/ins_stubs/arm_math.h](../tests/ins_stubs/arm_math.h)
- [tests/ins_stubs/bsp_dwt.h](../tests/ins_stubs/bsp_dwt.h)
- [tests/ins_stubs/bsp_log.h](../tests/ins_stubs/bsp_log.h)
- [tests/ins_stubs/main.h](../tests/ins_stubs/main.h)
- [tests/ins_stubs/master_process.h](../tests/ins_stubs/master_process.h)
- [tests/ins_stubs/spi.h](../tests/ins_stubs/spi.h)
- [tests/ins_stubs/tim.h](../tests/ins_stubs/tim.h)
- [tests/pwm_stubs/tim.h](../tests/pwm_stubs/tim.h)
- [tests/rs485_usart_stubs/main.h](../tests/rs485_usart_stubs/main.h)
- [tests/seasky_host_stubs/serial/serial.h](../tests/seasky_host_stubs/serial/serial.h)
- [tests/test_actuator_apps.c](../tests/test_actuator_apps.c)
- [tests/test_algorithm_math.c](../tests/test_algorithm_math.c)
- [tests/test_bsp_can.c](../tests/test_bsp_can.c)
- [tests/test_bsp_pwm.c](../tests/test_bsp_pwm.c)
- [tests/test_chassis_drive.c](../tests/test_chassis_drive.c)
- [tests/test_controller.c](../tests/test_controller.c)
- [tests/test_dbus_operator.c](../tests/test_dbus_operator.c)
- [tests/test_dm_control.c](../tests/test_dm_control.c)
- [tests/test_ins_ekf.c](../tests/test_ins_ekf.c)
- [tests/test_ins_sensor.c](../tests/test_ins_sensor.c)
- [tests/test_lk_feedback.c](../tests/test_lk_feedback.c)
- [tests/test_mg_control.c](../tests/test_mg_control.c)
- [tests/test_motor_feedback_runtime.c](../tests/test_motor_feedback_runtime.c)
- [tests/test_operator_state.c](../tests/test_operator_state.c)
- [tests/test_p630_speed.c](../tests/test_p630_speed.c)
- [tests/test_protocol_data.c](../tests/test_protocol_data.c)
- [tests/test_protocol_referee.c](../tests/test_protocol_referee.c)
- [tests/test_referee_stream.c](../tests/test_referee_stream.c)
- [tests/test_rs485_usart.c](../tests/test_rs485_usart.c)
- [tests/test_seasky_attitude.c](../tests/test_seasky_attitude.c)
- [tests/test_services.c](../tests/test_services.c)
- [tests/test_system_services.c](../tests/test_system_services.c)
- [tests/test_vtm_operator.c](../tests/test_vtm_operator.c)
- [tests/vision_usb_stubs/FreeRTOS.h](../tests/vision_usb_stubs/FreeRTOS.h)
- [tests/vision_usb_stubs/task.h](../tests/vision_usb_stubs/task.h)
- [tests/vision_usb_stubs/usbd_cdc_if.h](../tests/vision_usb_stubs/usbd_cdc_if.h)
- [tests/vtm_operator_stubs/main.h](../tests/vtm_operator_stubs/main.h)
- [tests/vtm_operator_stubs/robot_def.h](../tests/vtm_operator_stubs/robot_def.h)

</details>

<details>
<summary>保留上游版权并补维护记录的42个C/H文件</summary>

- [application/chassis/chassis.c](../application/chassis/chassis.c)
- [application/chassis/chassis.h](../application/chassis/chassis.h)
- [application/cmd/robot_cmd.c](../application/cmd/robot_cmd.c)
- [application/cmd/robot_cmd.h](../application/cmd/robot_cmd.h)
- [application/gimbal/gimbal.c](../application/gimbal/gimbal.c)
- [application/gimbal/gimbal.h](../application/gimbal/gimbal.h)
- [application/robot.c](../application/robot.c)
- [application/robot.h](../application/robot.h)
- [application/robot_def.h](../application/robot_def.h)
- [application/robot_task.h](../application/robot_task.h)
- [application/shoot/shoot.c](../application/shoot/shoot.c)
- [application/shoot/shoot.h](../application/shoot/shoot.h)
- [bsp/bsp_init.h](../bsp/bsp_init.h)
- [bsp/can/bsp_can.c](../bsp/can/bsp_can.c)
- [bsp/can/bsp_can.h](../bsp/can/bsp_can.h)
- [modules/algorithm/QuaternionEKF.c](../modules/algorithm/QuaternionEKF.c)
- [modules/algorithm/QuaternionEKF.h](../modules/algorithm/QuaternionEKF.h)
- [modules/algorithm/controller.c](../modules/algorithm/controller.c)
- [modules/algorithm/controller.h](../modules/algorithm/controller.h)
- [modules/algorithm/kalman_filter.c](../modules/algorithm/kalman_filter.c)
- [modules/algorithm/kalman_filter.h](../modules/algorithm/kalman_filter.h)
- [modules/daemon/daemon.c](../modules/daemon/daemon.c)
- [modules/daemon/daemon.h](../modules/daemon/daemon.h)
- [modules/imu/BMI088Middleware.c](../modules/imu/BMI088Middleware.c)
- [modules/imu/BMI088Middleware.h](../modules/imu/BMI088Middleware.h)
- [modules/imu/BMI088driver.c](../modules/imu/BMI088driver.c)
- [modules/imu/BMI088driver.h](../modules/imu/BMI088driver.h)
- [modules/imu/ins_task.c](../modules/imu/ins_task.c)
- [modules/imu/ins_task.h](../modules/imu/ins_task.h)
- [modules/master_machine/master_process.c](../modules/master_machine/master_process.c)
- [modules/master_machine/master_process.h](../modules/master_machine/master_process.h)
- [modules/message_center/message_center.c](../modules/message_center/message_center.c)
- [modules/message_center/message_center.h](../modules/message_center/message_center.h)
- [modules/motor/DJImotor/dji_motor.c](../modules/motor/DJImotor/dji_motor.c)
- [modules/motor/DJImotor/dji_motor.h](../modules/motor/DJImotor/dji_motor.h)
- [modules/motor/DMmotor/dmmotor.c](../modules/motor/DMmotor/dmmotor.c)
- [modules/motor/DMmotor/dmmotor.h](../modules/motor/DMmotor/dmmotor.h)
- [modules/motor/motor_def.h](../modules/motor/motor_def.h)
- [modules/motor/motor_task.c](../modules/motor/motor_task.c)
- [modules/motor/motor_task.h](../modules/motor/motor_task.h)
- [modules/referee/rm_referee.c](../modules/referee/rm_referee.c)
- [modules/referee/rm_referee.h](../modules/referee/rm_referee.h)

</details>

## 4. 保留原注释、未展开增补的范围

没有对整个仓库统一格式化或逐行注释。下列范围保留原内容，不代表原文件完全没有注释。

| 范围 | 原因 |
|---|---|
| Core/HAL/CMSIS/FreeRTOS/USB/RTT等生成或第三方树 | 已有版权与组件文档；本轮重点是业务维护，避免改写第三方或破坏Cube保留区 |
| 旧HT/LK9025/舵机/步进/超级电容、旧BMI088与裁判UI | 当前为保留参考或未接入设备；不借注释任务扩大功能范围或猜协议 |
| OLED、蓝牙、测距、磁力计等其他继承模块 | 未接入当前主要维护链路，保留原说明及来源 |
| 其余继承BSP、CRC、通用user_lib等 | 沿用已有接口说明，本轮优先CAN；不因统一形式改动所有模块 |
| 简单内部字节读取/写入、普通getter及测试断言 | 已有模块/协议说明足够，不重复翻译每行代码 |
| 历史教程、可选C++兼容测试和PC工具 | 保留原内容；本轮未改动其逻辑，也未给外部参考工程重新署名 |

以下71个现有C/H未新增注释，完整路径供后续按实际维护需求选择；原始声明均保留。

<details>
<summary>保留原内容的71个C/H文件</summary>

- [application/chassis/balance.h](../application/chassis/balance.h)
- [application/chassis/steering.h](../application/chassis/steering.h)
- [bsp/adc/bsp_adc.c](../bsp/adc/bsp_adc.c)
- [bsp/adc/bsp_adc.h](../bsp/adc/bsp_adc.h)
- [bsp/bsp_tools.c](../bsp/bsp_tools.c)
- [bsp/bsp_tools.h](../bsp/bsp_tools.h)
- [bsp/dwt/bsp_dwt.c](../bsp/dwt/bsp_dwt.c)
- [bsp/dwt/bsp_dwt.h](../bsp/dwt/bsp_dwt.h)
- [bsp/flash/bsp_flash.c](../bsp/flash/bsp_flash.c)
- [bsp/flash/bsp_flash.h](../bsp/flash/bsp_flash.h)
- [bsp/gpio/bsp_gpio.c](../bsp/gpio/bsp_gpio.c)
- [bsp/gpio/bsp_gpio.h](../bsp/gpio/bsp_gpio.h)
- [bsp/iic/bsp_iic.c](../bsp/iic/bsp_iic.c)
- [bsp/iic/bsp_iic.h](../bsp/iic/bsp_iic.h)
- [bsp/log/bsp_log.c](../bsp/log/bsp_log.c)
- [bsp/log/bsp_log.h](../bsp/log/bsp_log.h)
- [bsp/pwm/bsp_pwm.c](../bsp/pwm/bsp_pwm.c)
- [bsp/pwm/bsp_pwm.h](../bsp/pwm/bsp_pwm.h)
- [bsp/spi/bsp_spi.c](../bsp/spi/bsp_spi.c)
- [bsp/spi/bsp_spi.h](../bsp/spi/bsp_spi.h)
- [bsp/usart/bsp_usart.c](../bsp/usart/bsp_usart.c)
- [bsp/usart/bsp_usart.h](../bsp/usart/bsp_usart.h)
- [bsp/usb/bsp_usb.c](../bsp/usb/bsp_usb.c)
- [bsp/usb/bsp_usb.h](../bsp/usb/bsp_usb.h)
- [modules/BMI088/bmi088.c](../modules/BMI088/bmi088.c)
- [modules/BMI088/bmi088.h](../modules/BMI088/bmi088.h)
- [modules/BMI088/bmi088_regNdef.h](../modules/BMI088/bmi088_regNdef.h)
- [modules/TFminiPlus/tfminiplus.c](../modules/TFminiPlus/tfminiplus.c)
- [modules/TFminiPlus/tfminiplus.h](../modules/TFminiPlus/tfminiplus.h)
- [modules/alarm/buzzer.c](../modules/alarm/buzzer.c)
- [modules/alarm/buzzer.h](../modules/alarm/buzzer.h)
- [modules/algorithm/crc16.c](../modules/algorithm/crc16.c)
- [modules/algorithm/crc16.h](../modules/algorithm/crc16.h)
- [modules/algorithm/crc8.c](../modules/algorithm/crc8.c)
- [modules/algorithm/crc8.h](../modules/algorithm/crc8.h)
- [modules/algorithm/user_lib.c](../modules/algorithm/user_lib.c)
- [modules/algorithm/user_lib.h](../modules/algorithm/user_lib.h)
- [modules/bluetooth/HC05.c](../modules/bluetooth/HC05.c)
- [modules/bluetooth/HC05.h](../modules/bluetooth/HC05.h)
- [modules/can_comm/can_comm.c](../modules/can_comm/can_comm.c)
- [modules/can_comm/can_comm.h](../modules/can_comm/can_comm.h)
- [modules/general_def.h](../modules/general_def.h)
- [modules/imu/BMI088reg.h](../modules/imu/BMI088reg.h)
- [modules/master_machine/seasky_protocol.c](../modules/master_machine/seasky_protocol.c)
- [modules/master_machine/seasky_protocol.h](../modules/master_machine/seasky_protocol.h)
- [modules/motor/HTmotor/HT04.c](../modules/motor/HTmotor/HT04.c)
- [modules/motor/HTmotor/HT04.h](../modules/motor/HTmotor/HT04.h)
- [modules/motor/LKmotor/LK9025.c](../modules/motor/LKmotor/LK9025.c)
- [modules/motor/LKmotor/LK9025.h](../modules/motor/LKmotor/LK9025.h)
- [modules/motor/servo_motor/servo_motor.c](../modules/motor/servo_motor/servo_motor.c)
- [modules/motor/servo_motor/servo_motor.h](../modules/motor/servo_motor/servo_motor.h)
- [modules/motor/step_motor/step_motor.c](../modules/motor/step_motor/step_motor.c)
- [modules/motor/step_motor/step_motor.h](../modules/motor/step_motor/step_motor.h)
- [modules/oled/oled.c](../modules/oled/oled.c)
- [modules/oled/oled.h](../modules/oled/oled.h)
- [modules/oled/oledfont.h](../modules/oled/oledfont.h)
- [modules/referee/crc_ref.c](../modules/referee/crc_ref.c)
- [modules/referee/crc_ref.h](../modules/referee/crc_ref.h)
- [modules/referee/referee_UI.c](../modules/referee/referee_UI.c)
- [modules/referee/referee_UI.h](../modules/referee/referee_UI.h)
- [modules/referee/referee_protocol.h](../modules/referee/referee_protocol.h)
- [modules/referee/referee_task.c](../modules/referee/referee_task.c)
- [modules/referee/referee_task.h](../modules/referee/referee_task.h)
- [modules/remote/remote_control.c](../modules/remote/remote_control.c)
- [modules/remote/remote_control.h](../modules/remote/remote_control.h)
- [modules/standard_cmd/std_cmd.c](../modules/standard_cmd/std_cmd.c)
- [modules/standard_cmd/std_cmd.h](../modules/standard_cmd/std_cmd.h)
- [modules/super_cap/super_cap.c](../modules/super_cap/super_cap.c)
- [modules/super_cap/super_cap.h](../modules/super_cap/super_cap.h)
- [modules/unicomm/unicomm.c](../modules/unicomm/unicomm.c)
- [modules/unicomm/unicomm.h](../modules/unicomm/unicomm.h)

</details>

## 5. 检查与实际验证

| 检查 | 本轮结果 |
|---|---|
| 与bb80ccc比较130个C/H的非注释词法标记 | 全部相同，字符串/字符常量、标识符、数字、操作符及预处理标记均保留 |
| 原作者、历史日期、版权与SPDX标记 | 检查通过，原始声明保留；未叠加重复文件头 |
| 根LICENSE及生成/第三方目录 | LICENSE逐字节相同，四个目录无改动 |
| README、导航及本报告本地链接和章节锚点 | 通过，381处本地文件链接及章节锚点可解析（历史归档正文按原根路径保留） |
| git diff --check | 通过，修改与新增文件无空白错误 |
| 现有31项主机配置及协议工具 | 通过，31种原生可执行配置及协议工具检查；未运行可选SPVision外部源码测试 |
| ARM all、diagnostic、chassis-feedback、synthetic、reference-check、actuators-synthetic | 全部通过，实际命令见下文 |

实际ARM命令为 `mingw32-make -s -j8 GCC_PATH=C:/Users/marui/AppData/Local/Temp/ghost-manta-toolchain/bin all diagnostic chassis-feedback synthetic reference-check actuators-synthetic`，主机命令为 `python tests/run_offline_tests.py`，退出码均为0。参考构建保留旧LK9025未用变量警告和旧BMI088校准提示；当前运行源与主机回归没有新增编译错误。

本轮未新增测试用例或重构测试环境。按工程约定重复使用现有主机回归与ARM构建，验证注释未破坏编译；核心不变性证据是非注释代码一致。临时核对脚本和日志放在忽略的 `build/`，不作为项目运行依赖。

最终日志：`build/documentation-offline.log`、`build/documentation-arm.log`、`build/documentation-verification.json`。它们为本机产物，远端CI未在本轮触发。

**实际功能没有改变。** 实物参数保持原值与原确认位，CAN1/CAN2/CAN3、任务、算法、控制、保护和通信路径保持功能基线。未烧录、上电或操作机器人。

## 6. 后续入口

日常修改从 [RoboMaster MC02 文件修改导航表](FILE_MODIFICATION_GUIDE.md) 开始，实物参数按 [CALIBRATION_CHECKLIST](CALIBRATION_CHECKLIST.md) 填写。MG独立两端CAN映射、J4310实机量程和内部限制、IMU标定、NUC视觉目标链路、动态功率与真实控制性能仍是原有待确认/待开发事项，本轮没有把它们写成已完成。
