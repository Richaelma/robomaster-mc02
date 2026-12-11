/**
 ******************************************************************************
 * @file    ins_task.h
 * @author  Wang Hongxi
 * @author  annotation and modification by NeoZeng
 * @version V2.0.0
 * @date    2022/2/23
 * @brief INS快照、有效性与保留的历史姿态接口。
 ******************************************************************************
 * @attention 当前工程由StartINS在调度器启动后首次调用INS_Init，再进入1 ms INS_Task。
 *            RobotInit只创建任务；消费者必须等有效快照和安装/零偏确认，不能假定上电即就绪。
 *
 ******************************************************************************
 * @details
 * 角速度rad/s、加速度m/s²、温度°C、时间ms，四元数{w,x,y,z}。
 * 快照valid只表示采样/算法和时效正常，姿态控制还需安装与零偏确认。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#ifndef INS_TASK_H
#define INS_TASK_H

#include <stdbool.h>
#include <stdint.h>

#define INS_TASK_PERIOD 1

typedef struct
{
    float Gyro[3]; /* rad/s，安装未确认时传感器坐标，确认后云台刚体坐标。 */
    float Accel[3]; /* m/s^2 */
    float Roll; /* 旧SeaSky欧拉角为度；Roll=Y、Pitch=X、Yaw=Z。 */
    float Pitch;
    float Yaw;
    float YawTotalAngle;
} attitude_t;

typedef struct
{
    attitude_t attitude;
    float quaternion[4]; /* {w,x,y,z}，测量坐标→重力参考；测量坐标随安装确认选择。 */
    float temperature_c;
    uint32_t sample_time_ms; // 真实成功采样的HAL毫秒时间，不是任务释放时刻。
    uint32_t sample_count;
    uint32_t rejected_samples;
    uint32_t spi_errors;
    uint8_t init_error;
    uint8_t sensor_ready;
    uint8_t valid; // 采样/EKF成功且未过期；不含安装/零偏授权。
    uint8_t installation_confirmed; // 本车传感器→云台刚体安装旋转已确认。
    uint8_t bias_confirmed; // 本车陀螺零偏/加速度比例标定已确认。
} INS_Snapshot;

attitude_t *INS_Init(void);
void INS_Task(void);
/* 复制一致快照并检查时效；安装/零偏确认由控制使用方另行检查。 */
bool INSReadSnapshot(INS_Snapshot *snapshot, uint32_t now_ms);

/* 以下欧拉角辅助接口保留历史度制与Pitch=X/Roll=Y约定，勿与标准ZYX弧度接口混用。 */
void QuaternionUpdate(float *q, float gx, float gy, float gz, float dt);
void QuaternionToEularAngle(float *q, float *Yaw, float *Pitch, float *Roll);
void EularAngleToQuaternion(float Yaw, float Pitch, float Roll, float *q);
void BodyFrameToEarthFrame(const float *vecBF, float *vecEF, float *q);
void EarthFrameToBodyFrame(const float *vecEF, float *vecBF, float *q);

#endif
