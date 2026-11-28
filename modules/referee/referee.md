# 裁判系统

`RobotInit()` 在 USART1 注册裁判串口。BSP 将数据块交给 `RefereeStreamFeed()`，解析器保留未收齐的数据并验证 CRC8 和 CRC16。Daemon 任务定期更新 `mc02_referee_diagnostics`，可用 Ozone 观察最近的命令 ID、载荷长度、收包计数和在线状态。

`referee_protocol.h` 保存原赛季协议定义供对照，当前收包统计基于帧格式。跃鹿原 UI 发送代码及使用说明可在 Git 历史中查看。
