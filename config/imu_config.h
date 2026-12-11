/**
 * @file imu_config.h
 * @brief BMI088安装、零偏、温控及INS样本时效配置。
 * @details
 * 用户按本车静态采样和安装测量填写旋转四元数、零偏、比例与温控参数。
 * 确认前只作传感器诊断；安装和零偏确认影响云台姿态模式，温控确认影响TIM3 CH4输出。
 * 采样超时/滤波参数属于软件策略，需实测时序后调整。所有修改均需重新编译。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#ifndef MC02_IMU_CONFIG_H
#define MC02_IMU_CONFIG_H

/* Sensor-frame diagnostics work before calibration. Confirm these on this robot. */
#define MC02_IMU_INSTALLATION_CONFIRMED 0 // 确认安装旋转后置1，否则仅传感器坐标诊断。
#define MC02_IMU_BIAS_CONFIRMED 0 // 本车陀螺仪零偏/比例标定确认位，姿态控制还需安装确认。
#define MC02_IMU_HEATER_CONFIRMED 0 // 温控目标、PID和compare上限实测确认后才允许加热。
#define MC02_IMU_SENSOR_TO_GIMBAL_Q {1.0f, 0.0f, 0.0f, 0.0f} // 单位四元数{w,x,y,z}，主动旋转：传感器向量→云台刚体坐标。
#define MC02_IMU_GYRO_BIAS_RAD_S {0.0f, 0.0f, 0.0f} // 传感器坐标三轴静态零偏rad/s，先扣除再作安装旋转。
#define MC02_IMU_ACCEL_SCALE 1.0f // 加速度整体比例，无量纲；由本车重力测量确认。

#define MC02_IMU_HEATER_TARGET_C 0.0f // 温控目标°C，0未配置，不是上电默认加热温度。
#define MC02_IMU_HEATER_KP 0.0f // 温度误差°C到定时器compare的比例增益。
#define MC02_IMU_HEATER_KI 0.0f // 温度误差按秒积分的增益，输出compare。
#define MC02_IMU_HEATER_MAX_COMPARE 0u // TIM3 CH4最大compare计数，须不大于ARR，不是百分比。
#define MC02_IMU_HEATER_INTEGRAL_LIMIT 0.0f // 温控PID积分项限幅，单位compare计数。

#define MC02_IMU_SPI_TIMEOUT_MS 2u // 单次SPI HAL等待上限ms，需结合1 ms任务预算实测。
#define MC02_IMU_STALE_MS 10u // INS快照最大年龄ms，过期清返回快照的valid。
#define MC02_IMU_MAX_DT_S 0.02f // INS允许的最大更新间隔s，异常周期不送入EKF。
#define MC02_IMU_ACCEL_LPF_RC_S 0.0085f // 预留加速度低通RC参数s；当前运行代码未引用，修改它不会启用滤波。

#endif
