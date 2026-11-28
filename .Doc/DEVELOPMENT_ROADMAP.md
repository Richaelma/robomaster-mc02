# 单板 MVP 开发和验收顺序

本阶段交付对象是非发射运动和诊断验证。ARM 编译、主机协议样例和 NUC 离线录像验证分开记录。实物验证待独立授权。

## 初始检查

1. 用既有 VS Code 和 ARM GCC 工作流构建默认镜像。该镜像保持电机配置为未确认，可先核对手操状态、裁判接收和姿态遥测。DAPLink 通过 OpenOCD 供 Ozone 附加，RTT 日志默认关闭。
2. 对照实板确认 CAN 插座、P15、UART5、USART1、电源模块和 12 路滑环。记录板版、RC 型号、图传发射/接收端型号与固件版本。TTL 串口、倒相 DBUS、RS485 与 USB CDC 是独立接口。
3. 在 `robot_def.h` 核对 CAD 轮位、滚动方向、名义轮径和已确认的 P19 齿比。实测带载有效轮径。P630 用 VESC Tool 配置 Custom User App / C620 兼容协议并读回模式、速率及编号，逐只记录反馈、方向、失联行为和实测上限。完成参数确认后才启用底盘。 [CAD 基准](../application/chassis/chassis.md)

ARM GCC 加入 PATH 后运行 `mingw32-make -j8`，默认 ELF 在 `build/Basic_Framework_MC02.elf`，与 Ozone 工程路径一致。电脑回归使用 `python tests/run_offline_tests.py`。有本地 SPVision 源码时可加 `--spvision-root` 验证解包。

`mingw32-make diagnostic`、`chassis-feedback`、`synthetic` 分别使用独立目录。实车参数确认后在 `robot_def.h` 打开底盘配置，以 `mingw32-make BUILD_DIR=build/chassis` 生成该实车镜像。`reference-check` 仅编译停用的旧应用和通用模块。

临时键盘操作安装 `pyserial` 后运行 `python tools/vtm_keyboard.py --port COM6`，COM6 替换为电脑侧无线模块端口。点击窗口后用 C 回中停车、N 请求使能、WASD 平移、Q/E 旋转，Esc 或失去焦点时暂停。默认 921600 8N1，每 14 ms 一帧。改变无线模块串口速率时，同时修改两侧模块、`MC02_OPERATOR_BAUD_RATE` 与程序的 `--baud`。模块吞吐、缓存和断链行为需台架验收。

## 手动底盘

1. 电调只收调试可用 `mingw32-make -j8 BUILD_DIR=build/chassis-feedback EXTRA_DEFS=-DMC02_CHASSIS_FEEDBACK_ONLY=1`。在 Ozone 加载该目录的 ELF，查看 `mc02_p630_feedback_by_id[ID-1]` 和 `mc02_p630_healthy_ids`。该构建只读 CAN1 反馈，不向电调发控制帧。
2. 确认机械与电调配置和可用手操输入后，用实测参数构建常规固件。先确认每只轮的新鲜反馈，再核对前进、左移和旋转的速度符号及轮位映射。
3. DBUS 模式使用右开关下挡、回中，再切右开关上挡完成本地确认。左开关下挡时右摇杆平移、左摇杆横轴旋转，上挡使用键盘，中挡禁止驱动。VTM 模式使用 C 挡回中后切 N 挡，暂停键和 S 挡均停止。键盘用 WASD 平移，Q/E 控制车体逆时针和顺时针旋转。
4. 对四轮分别模拟掉线，检查停止、故障锁存及重新确认。检查人机输入拔出、停更、错误帧、上电先有非中性输入和中途切换来源。恢复连接后先验证无自动动作，再执行中性确认。
5. 用官方选手端时，先观察机器人端 USART10 原始操作帧与暂停状态，再验收选手端断开和图传失联时的数据变化。使用 `MC02_OPERATOR_USE_VTM=1` 的构建时，UART5 不作为运行期自动替代来源。

DR16 说明的位表与同文档解析示例对两开关位位置的描述有差异。这里沿用原代码和示例中的位序，先在诊断镜像下用 `mc02_operator_debug` 检查两拨杆的实际对应关系。[DJI DR16 协议与解析示例](https://cdn-hz.robomaster.com/tem/09f88aafe7ae51516874829340553427.pdf)

## 裁判与 NUC

- USART1 连电源管理模块用户端。按实际版本确认 `115200 8N1` 与电气接口，并通过 Ozone 观察 `mc02_referee_diagnostics` 的有效帧、坏帧、ID、长度和在线状态。配套 ID 与 UI 语义按赛季协议另行验收。
- NUC 先播放带标定录像，随后以 Type‑C 连接指定 MC02 设备节点。核对约 100 Hz 的姿态、方向和坏帧数。USB 拔出测试应保持手操状态由 MC02 独立决定。按重新连接后的设备节点手动重开 NUC 入口。
- J4310 的独立静默接收镜像已编译，反馈解析通过离线测试。整车相关执行器保持禁用。 [J4310 台架](../bench/j4310/README.md)

## 非发射验收清单

- [ ] 板上两路 24 V 可控口上电保持禁止，默认镜像未发送轮电机命令。
- [ ] 人机输入和四轮反馈都有效后，经过中性确认才有驱动。
- [ ] 手操超时、暂停、任一轮反馈超时与任务输出期限超时进入停止。
- [ ] 故障恢复需重新完成中性确认。NUC 掉线与底盘手操状态无耦合。
- [ ] 对应实物上分别收到裁判和官方选手端数据，输入停更可识别。
- [ ] 用 SWD 检查任务栈余量、CAN 错误计数和 DMA 错误，记录供电与滑环条件。
