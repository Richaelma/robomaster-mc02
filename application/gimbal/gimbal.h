#ifndef GIMBAL_H
#define GIMBAL_H

#include "ins_task.h"

// 跃鹿 GM6020 云台历史接口。当前 MC02 不构建、不初始化此应用。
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
    attitude_t gimbal_imu_data;
    uint16_t yaw_motor_single_round_angle;
} Gimbal_Upload_Data_s;
#pragma pack(pop)

void GimbalInit(void);
void GimbalTask(void);

#endif // GIMBAL_H
