# Shoot 禁用骨架

`ShootInit`、`ShootTask` 已由整车入口调用，`ShootReadFeedback` 提供隔离标志及CAN2三个设备的在线掩码。该模块不发送摩擦轮、拨弹或发射命令。

设备被动反馈在 `modules/motor`，配置在 `config/motor_config.h`。后续获准的行为从 `shoot.c` 开发，原M2006示例可从Git基线查看。
