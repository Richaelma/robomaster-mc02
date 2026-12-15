# Gimbal 云台控制模块

`GimbalInit`、`GimbalTask` 已由整车入口调用。Yaw 绑定 CAN3（ESC_ID 0x02），Pitch 绑定 CAN2（ESC_ID 0x01）；两路波特率确认、机械/协议参数和PID有效后才登记，默认不输出。`GimbalReadFeedback` 提供隔离标志、在线掩码、关节/IMU/基座角速度有效位及故障。

控制算法、模式与安全确认见 [gimbal.c](gimbal.c)，身份、Master ID、量程与机械参数在 `config/motor_config.h`；Master ID 与量程仍待实机读回。
