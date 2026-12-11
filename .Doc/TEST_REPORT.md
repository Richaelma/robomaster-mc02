<!-- @file TEST_REPORT.md；本项目文档。
Copyright (c) 2026 Richaelma.
@last_modified_by Richaelma
@last_modified 2026-12-12
适用现有仓库许可；文内引用和第三方声明保持各自归属。 -->
# V1.0 集成验收报告

本文件保留 `codex/driver-platform-v1` 平台阶段的验收快照。后续 CAN2/CAN3 主动驱动、Gimbal/Shoot 接入及最新构建结果以 [MOTOR_CONTROL_CHAIN](MOTOR_CONTROL_CHAIN.md) 为准。

验收日期为 2026-12-12，开发分支 `codex/driver-platform-v1`。基线为 `4e6ee39`，`main` 为 `7e3005b`。开始时已有未跟踪 `.waylog/`，保持原状。原始资料保留在 `D:/RoboMaster`，当前任务未烧录或操作实物。

## 实际执行的验证

本机为 Windows PowerShell、GNU Make 4.2.1、Arm GNU 14.2.Rel1 / GCC 14.2.1、MinGW GCC/G++ 8.1.0、Python 3.10.11。ARM 工具链临时目录为 `C:/Users/marui/AppData/Local/Temp/ghost-manta-toolchain/bin`，使用原厂 ZIP 解压。本地编译命令中的 make 对应 `D:/mingw64/bin/mingw32-make.exe`。

| 检查 | 结果与范围 |
| --- | --- |
| 基线 `python tests/run_offline_tests.py` | 原有14组通过 |
| 最终 `python tests/run_offline_tests.py` | 25种原生可执行配置通过，C/Python协议工具交叉检查通过 |
| 最终加 `--spvision-root D:/RoboMaster/视觉/sp_vision_25` | 共26种配置通过，使用本地SPVision实际C++接收源码验证SeaSky兼容 |
| 全新 `BUILD_DIR=build/clean-v2` ARM 构建 | 成功编译及链接，随后对最终改动执行增量联编 |
| `make`、`make diagnostic`、`make chassis-feedback`、`make synthetic` | 成功编译及链接，各自独立产物目录 |
| `make reference-check` | 旧通用模块对象编译通过，不加入整车运行链路 |
| CAN2/CAN3 passive fixture、DBUS、RTT、J4310独立监听 | 成功编译及链接，合成ID保存在tests/fixtures |
| CI YAML | 本地语法解析通过，包含原生测试及9种ARM构建配置 |
| Git 与链接检查 | diff whitespace检查、版本符号保留、LOAD段权限及map资源核对 |

9种ARM构建配置由8个ELF及一组旧模块对象检查构成。GitHub Actions已配置，本次没有远程运行记录。TCP已在本机loopback端到端接收20帧混合遥测，共520 B，CRC检查invalid=0、trailing=0。串口实连与真实USB CDC等待实物验证。

主机回归使用真实解析器和算法源码，覆盖PID限幅/抗饱和/微分/重置、串级数值异常、滤波/斜坡/环绕/多圈、普通全向轮正逆解算、真实Quaternion EKF和CMSIS矩阵、BMI088 SPI失败与INS新鲜度、CRC/粘包/分包/UART错误恢复、2027版本长度拒绝、USB忙/断线/过期数据、MG原始帧与56bit符号扩展、DM原始及量程解析、CAN FIFO排空/容量/冲突/无效DLC/bus-off重试、四轮故障注入和回中重新使能。新CAN2/CAN3测试通过真实 `MotorFeedbackInit` 接入监听和统一反馈表。

虚拟MC02工具与C生成诊断帧交叉校验，实际录制回放205帧。主机测试生成的合成参数独立于实车配置。

## 链接资源

下表由最终ELF的LOAD段、section大小和链接器输出核对，单位为字节。AXI RAM容量131072，内部Flash容量1048576。独立监听镜像沿用同一链接脚本的堆栈预算。

| 构建 | Flash使用 | AXI RAM布局 | RAM布局剩余 |
| --- | ---: | ---: | ---: |
| 默认 | 96,200 | 96,112 | 34,960 |
| diagnostic | 96,200 | 96,112 | 34,960 |
| chassis-feedback | 98,008 | 102,096 | 28,976 |
| synthetic | 102,236 | 102,192 | 28,880 |
| CAN2/CAN3只收合成身份 | 99,436 | 102,160 | 28,912 |
| DBUS | 96,600 | 96,208 | 34,864 |
| RTT | 98,216 | 96,112 | 34,960 |
| 独立J4310监听 | 7,672 | 41,296 | 89,776 |

默认固件 `.data=1724 B`、`.bss=53424 B`，链接脚本最小C堆与MSP栈各预留20480 B，另有对齐。`.bss` 已包含25600 B的FreeRTOS heap_4，统计只计入一次。C堆实际边界由 `_sbrk` 与MSP预留区控制，最小预留值并非运行时已用字节。EKF在初始化期从C堆申请1604 B工作区。

五个业务任务加Default的声明栈合计11264 B，动态TCB、USB分配和对齐另计。Idle/Timer为静态栈。实际FreeRTOS当前/最低剩余堆、任务栈最低余量、CPU占用与周期抖动等待目标板测量，固件已有可观测变量。ITCM、DTCM、D2、D3当前没有链接输出段。

常规镜像的Flash LOAD段为RX，数据段为RW，版本字符串通过KEEP保留。`reference-check` 的停用LK驱动仍有日志关闭产生的未用局部变量警告，旧BMI088有校准提示pragma。独立J4310链接的newlib/nosys有未实现系统调用警告，镜像没有文件/终端业务入口。上述检查以实际编译和链接成功为准。

本地完整控制台输出保存在 `build/offline-final.log`、`build/verify-release.log`、`build/verify-clean.log` 及各 `verify-*.log`。这些是本机生成产物，GitHub运行结果以实际CI执行为准。

## 模块状态

| 模块 | 实现与编译 | 实际入口 | 离线覆盖 | 待实物或保留范围 |
| --- | --- | --- | --- | --- |
| P630四轮 | 完成 | ChassisInit/Task、MotorControlTask | 四种配置、帧/故障/饱和/超时/bus-off | ID、方向、PID、有效轮径、停止行为 |
| MotorManager | 完成 | 各反馈回调、MotorFeedbackTask、应用状态 | 身份冲突、新鲜度、有效位、隔离 | 设备实测反馈 |
| CAN2 P630/MG | 完成被动解析 | 配置只收时MotorFeedbackInit | 运行注册、状态/编码器/角度 | 双路编码器映射缺可靠依据，当前有效位false |
| CAN3 J4310 | 完成被动解析 | 配置只收时MotorFeedbackInit，独立bench | 原始/范围/歧义及运行注册 | 型号、ID、模式、量程读回 |
| PID/数学/四元数/EKF | 完成 | Motor、INS；通用接口供应用调用 | 数值及合成对象通过 | 控制增益、噪声参数与安装标定 |
| 普通全向轮 | 完成 | 逆解算接Chassis，正解算可供应用调用 | 独立轮位、限幅、往返正逆解算 | 实际几何和轮速方向 |
| BMI088/INS | 完成 | INS任务 | SPI失败、有界初始化、有效快照、EKF | 安装、零偏、同步、温控 |
| DBUS/VTM | 保留并接入 | 构建选择的RobotCMD来源 | 超时、CRC、回中与恢复 | 实际接收机/无线链路 |
| 裁判系统 | 完成当前业务字段 | USART1->流->2027解码 | 版本/长度/CRC/错误/新鲜度 | 正式设备和对应赛季核对 |
| USB/虚拟MC02 | 完成 | 10ms遥测任务及CDC，PC工具 | 兼容、CRC、忙/断线、录制回放 | 实际USB重枚举及端到端时延 |
| RTOS/Safety/Daemon/消息中心 | 完成 | 五任务、独立安全状态 | 核心服务、四轮故障及时间统计 | 周期、栈余量、硬件看门狗复位 |
| ADC | 完成raw服务 | main启动DMA | 编译/资源静态审查 | 校准/采样和电压电流比例 |
| Flash | 完成H723接口 | 库可调用，当前无业务擦写 | 编译/地址保护审查 | 需预留持久化扇区后上板验证 |
| SPI/I2C/GPIO/PWM/DWT/RS485 | 已审查与修复 | BMI088、蜂鸣器及备用BSP接口 | CAN/UART/PWM专项，其他编译与审查 | 电气时序、长时间DMA及备用外设联调 |
| Gimbal/Shoot | 禁用状态骨架 | RobotInit/RobotTask | 已编译、入口及隔离审查 | 命令/旧姿态字段为预留，实际姿态用INSReadSnapshot |
| 电源及功率应用 | 安全默认值、裁判字段与ADC raw | GPIO默认低，数据读取接口 | 默认输出审查 | 最终PCB比例与功率管理，动态分配尚未实现 |

## 未完成项与外部依赖

实物参数全部在标定清单中，未知项未填估计值。电机响应、断线停车距离、bus-off与电调超时、滑环转动丢包、真实任务时序、温控、ADC和Flash需要现场验证。MG双编码器的独立完整字段映射需可靠的型号/固件协议补充，已检索本地和互联网并保留证据。

Gimbal/Shoot当前提供隔离骨架与状态，自动瞄准、拨弹/发射流程和比赛策略属于后续Application。P1底盘里程计、动态功率分配、轨迹规划以及P2算法留待真实需求与参数确定。

## 提交与后续入口

- `d942b7e` 实现底层平台、集中配置、设备反馈、算法/INS、服务、通信和离线回归。
- `74c40d2` 保留固件来源符号并跟踪链接脚本依赖。
- `086153d` 将IWDG模块使能放入CubeMX保留块，保持Safety任务拥有启动时序。
- `1f9014d` 将UART8/9处理函数整理为与CubeMX生成一致的区段，避免再生成后的重复函数。

最终资源复核的固件来源标记为实现提交 `1f9014d`。验收文档随独立提交保存，完整记录使用 `git log --oneline -6` 查看。当前分支保留本地提交。

第一步打开 [motor_config.h](../config/motor_config.h)，按 [CALIBRATION_CHECKLIST](CALIBRATION_CHECKLIST.md) 填写，再参考 [DEVELOPMENT_GUIDE](DEVELOPMENT_GUIDE.md) 的编译、Ozone和Application入口。
