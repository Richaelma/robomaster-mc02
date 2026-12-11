/**
 ******************************************************************************
 * @file    ins_task.h
 * @author  Wang Hongxi
 * @author  annotation and modification by NeoZeng
 * @version V2.0.0
 * @date    2022/2/23
 * @brief
 ******************************************************************************
 * @attention INS任务的初始化不要放入实时系统!应该由application拥有实例,随后在
 *            应用层调用初始化函数.
 *
 ******************************************************************************
 */
#ifndef INS_TASK_H
#define INS_TASK_H

#include <stdbool.h>
#include <stdint.h>

#define INS_TASK_PERIOD 1

typedef struct
{
    float Gyro[3]; /* rad/s, sensor frame until installation is confirmed */
    float Accel[3]; /* m/s^2 */
    float Roll; /* Legacy SeaSky fields, degrees. Roll=Y, Pitch=X, Yaw=Z. */
    float Pitch;
    float Yaw;
    float YawTotalAngle;
} attitude_t;

typedef struct
{
    attitude_t attitude;
    float quaternion[4]; /* scalar first, measurement frame to gravity reference */
    float temperature_c;
    uint32_t sample_time_ms;
    uint32_t sample_count;
    uint32_t rejected_samples;
    uint32_t spi_errors;
    uint8_t init_error;
    uint8_t sensor_ready;
    uint8_t valid;
    uint8_t installation_confirmed;
    uint8_t bias_confirmed;
} INS_Snapshot;

attitude_t *INS_Init(void);
void INS_Task(void);
/* Copies a coherent snapshot and clears valid if it exceeds the freshness limit. */
bool INSReadSnapshot(INS_Snapshot *snapshot, uint32_t now_ms);

/* Legacy helpers use degrees and the historical Pitch=X, Roll=Y convention. */
void QuaternionUpdate(float *q, float gx, float gy, float gz, float dt);
void QuaternionToEularAngle(float *q, float *Yaw, float *Pitch, float *Roll);
void EularAngleToQuaternion(float Yaw, float Pitch, float Roll, float *q);
void BodyFrameToEarthFrame(const float *vecBF, float *vecEF, float *q);
void EarthFrameToBodyFrame(const float *vecEF, float *vecBF, float *q);

#endif
