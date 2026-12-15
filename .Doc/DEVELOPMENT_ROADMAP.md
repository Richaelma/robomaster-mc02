<!-- @file DEVELOPMENT_ROADMAP.md；本项目文档。
Copyright (c) 2026 Richaelma.
@last_modified_by Richaelma
@last_modified 2026-12-15
适用现有仓库许可；文内引用和第三方声明保持各自归属。 -->
# 实物联调与开发顺序

软件构建和离线回归状态见 [TEST_REPORT](TEST_REPORT.md)，配置及入口见 [DEVELOPMENT_GUIDE](DEVELOPMENT_GUIDE.md)。

1. 断电核对 MC02 版本、CAN 线序、滑环通道、终端、电源输出与电调 ID。保持 CAN2/CAN3 仅监听（CAN2：摩擦轮+Pitch；CAN3：Yaw+MG）。
2. 使用 CAN1 只收镜像识别轮位、方向、编码器模式、反馈频率与故障字段，记录电调自身控制超时。
3. 抬轮、限制电流与速度，整定四轮 PID，核对有效轮径和方向投影。确认手操停止回中流程。
4. 逐项验收人工断线、单轮反馈断线、P630故障、短暂bus-off、CAN提交失败、任务超时及复位，测量实际停车行为。
5. 测量 BMI088 安装方向、零偏、温控和采样时序，确认姿态使用的刚体及坐标。记录任务周期、栈最低余量和堆最低值。
6. 用正式裁判、图传和 NUC 检查2027字段、USB断线恢复及遥测延迟。核对供电PCB比例后再做功率相关应用开发。
7. 本轮已实现 Gimbal/Shoot 主动接口。填写 CAN2/CAN3 参数、先只收确认单位和方向，再在现场授权下限流验证使能/停止、关节限位、摩擦轮独立停机和 MG 运动；最后测试姿态保持与小陀螺补偿。调用链及验证状态见 [MOTOR_CONTROL_CHAIN](MOTOR_CONTROL_CHAIN.md)。

P1 的底盘里程计、动态功率分配和轨迹规划留待实际测量与 Application 需求确定。独立双编码器完整协议仍需可靠的型号/固件依据。P2 的 ADRC/LQR/S 曲线当前没有引入。
