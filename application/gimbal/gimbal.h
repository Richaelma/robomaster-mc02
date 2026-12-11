#ifndef GIMBAL_H
#define GIMBAL_H

#include "ins_task.h"

// 云台禁用骨架。命令结构留给后续 Application 开发，当前只发布监听状态。
typedef enum
{
    GIMBAL_ZERO_FORCE = 0,
    GIMBAL_FREE_MODE,
    GIMBAL_GYRO_MODE,
} gimbal_mode_e;

#pragma pack(push, 1)
typedef struct
{
    float yaw;
    float pitch;
    float chassis_rotate_wz;
    gimbal_mode_e gimbal_mode;
} Gimbal_Ctrl_Cmd_s;

typedef struct
{
    uint8_t isolated;
    uint8_t motors_online_mask;
    attitude_t gimbal_imu_data;
    uint16_t yaw_motor_single_round_angle;
} Gimbal_Upload_Data_s;
#pragma pack(pop)

void GimbalInit(void);
void GimbalTask(void);
const Gimbal_Upload_Data_s *GimbalReadFeedback(void);

#endif // GIMBAL_H
