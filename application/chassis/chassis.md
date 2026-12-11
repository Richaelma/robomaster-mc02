# 四普通全向轮底盘

单板的 `RobotTask()` 先调用 `RobotCMDTask()`，再调用 `ChassisTask()`。`chassis_cmd` 传车体速度，`chassis_feed` 传四轮在线位图和故障状态。实车参数确认后，`ChassisInit()` 才注册 CAN1 四轮；默认构建保留消息入口，轮组禁用。

`config/motor_config.h` 按 LF、RF、LB、RB 配置四个 `MC02_WHEEL_*_POSE`，每项为 `{x_mm, y_mm, drive_angle_deg}`。几何来自 `D:\RoboMaster\机械\CUGB-D-000-承载总装-Z.STEP`。取上下承载板中心及云台轴共同的水平位置为原点（STEP X = −29.422905 mm，Z = 0 mm），STEP +X 映射车体前向，STEP −Z 映射车体左向，STEP +Y 向上。实车前向、轮位与电调编号的映射在台架核对。

对四组轮毂同轴圆柱、装配变换和两排滚子几何取中心，得到配置中的滚动角和轮心。使用 Open CASCADE 7.9.3.1 复核装配变换及轮轴。名义滚动半径为滚子轴线距轮心 67.0 mm 加滚子中部半径 9.5 mm。带载有效半径需实测。用户确认原装 M3508 P19、轮端直连，配置已填精确减速比 `3591/187`。 [M3508 手册](https://cdn-hz.robomaster.com/robomasters/public/document/RoboMaster%20M3508%20P19%20Brushless%20DC%20Gear%20Motor.pdf)

复核左前轮相对对称轮位偏移 `(-1.971, +1.971) mm`，该偏移沿其滚动方向，与轮轴垂直，来自总装变换。保留实际轮位数据，四轮的转向投影力臂均约为 210.675 mm。

设 `c/s` 为滚动方向的余弦和正弦，轮缘速度是 `c * vx + s * vy + (x * s - y * c) * wz`。系数在初始化时计算，配置必须支持三个独立运动方向。超过轴速上限时，四轮按同一比例缩放。

独立电机任务读取 P630 的转速反馈，计算四轮速度 PID 并提交 CAN 电流指令。当前底盘使用车体坐标和电机反馈。板载 IMU 供姿态遥测，裁判系统供接收状态观察。

确认动力配置之前，可以用独立 CAN1 反馈构建在 Ozone 观察电调数据。调 PID 时，用正常手操入口给测试目标，用 Ozone 看轮速和 PID。`tests/` 里的底盘测试走电脑端主机回归。 [调试顺序](../../.Doc/DEVELOPMENT_ROADMAP.md) · [PID 观测表](../../.Doc/合理地进行PID参数整定.md)

跃鹿旧版麦轮、云台跟随和双板接口的说明保留在 Git 历史，可用 `git show 7e3005b:application/chassis/chassis.md` 查看。

正运动学 `OmniBodyVelocity` 使用与逆运动学相同的独立轮位投影，在初始化时建立最小二乘系数，输入为已修正安装方向的转子deg/s，输出mm/s与rad/s。有限性与往返测试随主机回归执行。
