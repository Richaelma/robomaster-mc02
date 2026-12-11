<!-- @file CONTROL_ALGORITHMS.md；本项目文档。
Copyright (c) 2026 Richaelma.
@last_modified_by Richaelma
@last_modified 2026-12-12
适用现有仓库许可；文内引用和第三方声明保持各自归属。 -->
# 控制算法与板载 INS

算法沿用跃鹿的 PID、Kalman 和 Quaternion EKF。新增的 `control_math` 只依赖 C 标准库。参数单位与采样周期由调用者明确传入，实车增益集中在 `config/`。测试使用独立的合成对象。

| 功能 | 入口 | 当前验证 |
| --- | --- | --- |
| 位置式 PID、积分限幅、抗积分饱和 | `controller.h` 的 `PIDInit`、`PIDReset`、`PIDCalculateWithDt` | 原生数值测试通过 |
| 微分先行、微分低通、输出低通 | `PID_Derivative_On_Measurement`、`PID_DerivativeFilter`、`PID_OutputFilter` | 原生数值测试通过 |
| 串级控制 | `PIDCascadeCalculateWithDt` | 合成位置环与速度环通过 |
| 一阶低通、斜坡、环绕 | `control_math.h` 的 `ControlLowPass`、`ControlRamp`、`ControlWrapPi` | 原生测试通过 |
| 编码器多圈 | `EncoderUnwrapUpdate` | 跨零位双向样本通过 |
| 四元数及变换 | `QuaternionFromGravity`、`QuaternionFromEuler`、`QuaternionToEuler`、`QuaternionRotate` | 水平、倒置、单轴、往返变换通过 |
| Quaternion EKF | `QuaternionEKF.h` | 静止、合成 90° Yaw、无效输入、重新初始化通过 |
| 普通全向轮运动学 | `application/chassis/omni_kinematics.h` | 见底盘测试与集成报告 |
| 通用 Kalman、滑动平均 | 既有 `kalman_filter.h`、`user_lib.h` | EKF 路径覆盖了 Kalman 的现有调用方式 |

`PIDCalculate` 保留现有 DWT 计时方式。PC 模型可使用 `PIDCalculateWithDt` 的秒单位周期，测试为兼容的 DWT 入口提供替身。PID 初始化会检查参数。非法输入清空动态状态并返回零。零周期保留 P 与已积累的 I，跳过 I 的增加和 D 的计算。串级的外环输出作为内环设定，分别使用各自的限幅。

`ControlWrapPi` 的区间为 [-π, π)。编码器首次有效读数建立当前位置，之后每个采样间隔内的真实位移必须小于半圈。四元数为 `{w,x,y,z}`，`QuaternionFromEuler` 和 `QuaternionToEuler` 使用 ZYX 弧度。向量变换允许原地操作。

Kalman 初始化将原有多次分配合并为一块存储。当前 6 状态、3 观测 EKF 使用 1604 字节 C 库堆，运行更新阶段无动态分配。同容量初始化复用该存储，分配失败由 `Initialized=0` 向 INS 传播。主机测试直接编译仓库 CMSIS-DSP 的矩阵源码。

## INS 配置和数据使用

首先填写 `config/imu_config.h` 的传感器到云台安装四元数、陀螺仪零偏、加速度比例及各自确认位。默认确认位为零，姿态仍可用于传感器坐标诊断。MC02 装在云台，姿态描述云台上的刚体。机器人底盘坐标变换需要单独的安装基准。

`INSReadSnapshot(&snapshot, HAL_GetTick())` 原子复制四元数、角速度、加速度、温度、时间戳、计数和有效性。返回值要求最近一次采样成功且年龄不超过 10 ms。`installation_confirmed` 与 `bias_confirmed` 必须由使用方同时检查，才能把姿态用于已标定的机器人坐标运算。

保留的 `attitude_t`、SeaSky 与 `QuaternionToEularAngle` 使用历史字段约定，Yaw 为 Z、Pitch 为 X、Roll 为 Y，单位为度。新的标准 ZYX 接口使用 `control_math.h`。

BMI088 初始化只尝试一次，寄存器读回失败立即记录错误。SPI 事务遇到 HAL 失败后跳过剩余字节，单次 HAL 等待上限为 2 ms。失败、零重力和数值异常不会刷新有效姿态。运行采样恢复后可以继续诊断，初始化失败后需排除故障并重新启动固件。

零偏可通过 `BMI088CalibrateGyro(100..6000)` 在静止台架显式采集，时间约为样本数乘 1 ms 加 SPI 用时。该接口要求样本重力模长接近 9.81 m/s²、角速度绝对值小于 0.1 rad/s、窗口变化小于 0.02 rad/s。成功后需记录温度与测量结果，确认可重复性再写入集中配置。常规启动直接读取未修正的传感器数据，等待本车标定。

温控必须填写目标温度、Kp、Ki、积分限幅和 TIM3 compare 上限，并设置独立确认位。默认 compare 为零。有效上限还必须小于等于 TIM3 的 ARR。采样故障立即将加热 compare 清零。

加速度计配置继续采用 800 Hz，陀螺仪采用原有 2 kHz。INS 的 1 ms 调用目标属于 MCU 调度周期，时间戳记录 SPI 采集时间。传感器同步、真实采样时延、安装旋转、静态噪声和温控仍待实测。[Bosch BMI088 数据手册 1.9](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf)
