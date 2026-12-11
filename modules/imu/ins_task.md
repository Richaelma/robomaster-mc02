# INS

MC02 uses this directory's BMI088 driver, SPI2 polling and Yuelu Quaternion EKF.
The runtime entry points are `INS_Init` and `INS_Task`. Consumers use
`INSReadSnapshot` for a coherent sample and freshness flags. Hardware calibration
is in `config/imu_config.h`.

See [Control algorithms and INS](../../.Doc/CONTROL_ALGORITHMS.md) for axes,
units, installation, zero-bias calibration, heater configuration and test scope.
Initialization failure returns diagnostics while the remaining tasks continue.
The NUC handles the camera and receives attitude over USB CDC.
