#ifndef MC02_IMU_CONFIG_H
#define MC02_IMU_CONFIG_H

/* Sensor-frame diagnostics work before calibration. Confirm these on this robot. */
#define MC02_IMU_INSTALLATION_CONFIRMED 0
#define MC02_IMU_BIAS_CONFIRMED 0
#define MC02_IMU_HEATER_CONFIRMED 0
#define MC02_IMU_SENSOR_TO_GIMBAL_Q {1.0f, 0.0f, 0.0f, 0.0f} /* w,x,y,z */
#define MC02_IMU_GYRO_BIAS_RAD_S {0.0f, 0.0f, 0.0f}
#define MC02_IMU_ACCEL_SCALE 1.0f

#define MC02_IMU_HEATER_TARGET_C 0.0f
#define MC02_IMU_HEATER_KP 0.0f
#define MC02_IMU_HEATER_KI 0.0f
#define MC02_IMU_HEATER_MAX_COMPARE 0u
#define MC02_IMU_HEATER_INTEGRAL_LIMIT 0.0f

#define MC02_IMU_SPI_TIMEOUT_MS 2u
#define MC02_IMU_STALE_MS 10u
#define MC02_IMU_MAX_DT_S 0.02f
#define MC02_IMU_ACCEL_LPF_RC_S 0.0085f

#endif
