# Gimbal 禁用骨架

`GimbalInit`、`GimbalTask` 已由整车入口调用，`GimbalReadFeedback` 提供隔离标志和CAN3两轴反馈在线掩码。该模块不发送控制或配置命令。实际姿态通过 `INSReadSnapshot` 获取，并检查坐标和标定状态。

后续云台行为从 `gimbal.c` 开发，设备身份和量程在 `config/motor_config.h`。原GM6020示例可从Git基线查看。
