#ifndef GIMBAL_H
#define GIMBAL_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { GIMBAL_ZERO_FORCE = 0, GIMBAL_FREE_MODE, GIMBAL_GYRO_MODE } gimbal_mode_e;

typedef struct
{
    gimbal_mode_e gimbal_mode;
    float yaw_rad;   // FREE=关节角，GYRO=INS参考系标准ZYX角。
    float pitch_rad;
    float rate_feedforward_rad_s[2]; // 当前两关节轴上的目标角速度前馈。
    bool clear_fault; // 仅ZERO_FORCE下显式清本地锁存，不发送电机清错/清零。
} Gimbal_Ctrl_Cmd_s;

enum
{
    GIMBAL_FAULT_COMMAND = 1u << 0,
    GIMBAL_FAULT_MOTOR = 1u << 1,
    GIMBAL_FAULT_IMU = 1u << 2,
    GIMBAL_FAULT_SYSTEM = 1u << 3,
};

typedef struct
{
    bool configured;
    uint8_t isolated;
    uint8_t motors_online_mask;
    uint8_t joint_valid_mask;
    gimbal_mode_e mode;
    uint32_t faults;
    uint32_t timestamp_ms;
    float joint_angle_rad[2];
    float joint_rate_rad_s[2];
    float imu_yaw_rad;
    float imu_pitch_rad;
    float imu_rate_body_rad_s[3];
    float base_rate_body_rad_s[3]; // IMU角速度减去两关节转动，属于运动学估计。
    bool imu_valid;
    bool base_rate_valid;
    float reference_joint_rate_rad_s[2];
    float torque_command_nm[2]; // J4310输出轴扭矩，不重复乘内部减速比。
} Gimbal_Upload_Data_s;

void GimbalInit(void);
// 由上层周期刷新，期限由MC02_ACTUATOR_COMMAND_TIMEOUT_MS指定。
void GimbalSetCommand(const Gimbal_Ctrl_Cmd_s *command);
void GimbalStop(void);
void GimbalTask(void);
const Gimbal_Upload_Data_s *GimbalReadFeedback(void);

#endif
