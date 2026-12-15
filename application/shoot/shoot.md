# Shoot 发射机构模块

`ShootInit`、`ShootTask` 已由整车入口调用。左右摩擦轮在 CAN2，MG4005E-i10 在 CAN3；默认配置不注册、不输出。`ShootReadFeedback` 提供隔离标志、在线与使能掩码、实际RPM、拨弹状态/位置有效位及故障。

协议打包与保护在驱动和 Motor 任务中，设备身份与参数在 `config/motor_config.h`，入口与安全确认见 [shoot.c](shoot.c)。
