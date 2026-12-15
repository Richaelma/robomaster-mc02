# GHOST-MANTA MC02 开发约定

基线 `review/hardware-adaptation` 的 `4e6ee39`，按现有跃鹿 MIT 框架增量开发。遵守 KISS、YAGNI、DRY，复用现有实现，避免额外抽象和运行期动态分配。

- 冻结资源见 `config/board_config.h`。CAN1 四轮 P630，CAN2 两个 P630 加 Pitch J4310-2EC（ESC_ID 0x01），CAN3 Yaw J4310-2EC（ESC_ID 0x02）加 MG4005E-i10。UART5 DBUS、USART10 VTM、USART1 裁判、USB CDC NUC、SPI2 BMI088、TIM3 CH4 温控。
- MC02 和 BMI088 在云台，底盘无独立 IMU。安装旋转和零偏确认前只能作传感器诊断。
- 未确认的实物参数留在 `config/`，零值/确认位表示 UNCONFIGURED。合成数据只放 `tests/fixtures/`。禁止复制参考车 PID、量程或机械零位。
- 默认禁用输出。当前任务已授权CAN2摩擦轮/Pitch与CAN3 Yaw/MG主动控制，须完成集中参数确认并收到显式应用命令后才输出。注册时保持停止，不自动清零或修改电机配置。保留CAN1行为，NUC诊断接收不直接驱动执行器。
- 原始资料在 `D:/RoboMaster`，只读引用。查阅实现并记录版本和许可，GPL 来源只用于协议研究。
- 在独立分支开发，保留用户未提交工作。多人修改时按文件划分，Makefile、公共配置和任务入口由集成人统一维护。
- 验证 `make`、`make diagnostic`、`make chassis-feedback`、`make synthetic`、`make reference-check`、`python tests/run_offline_tests.py`。Windows 可用 `mingw32-make`，工具链通过 PATH 或 GCC_PATH。
- 测试聚焦协议、数值、断线与联锁。交付记录编译、离线测试和待实物验证的区别。
- CubeMX 文件修改放 USER CODE 段并同步 `.ioc` 可表达的设置。默认 D-cache 关闭，启用前必须完成 DMA 内存和缓存一致性设计。
- 未经授权不得烧录或操作实物，也不得强推或合并主分支。
