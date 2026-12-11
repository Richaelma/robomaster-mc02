/**
 * @file omni_kinematics.h
 * @brief 四全向轮几何、投影与正逆运动学接口。
 * @details
 * 输入轮端几何及转子/轮端比；轮位顺序为LF/RF/LB/RB，电机正反向由应用另行处理。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#ifndef CHASSIS_OMNI_KINEMATICS_H
#define CHASSIS_OMNI_KINEMATICS_H

#include <stdbool.h>

enum { OMNI_WHEEL_COUNT = 4 };

typedef struct
{
    float x_mm;
    float y_mm;
    float drive_angle_deg;
} OmniWheelPose;

typedef struct
{
    OmniWheelPose wheels[OMNI_WHEEL_COUNT];
    float radius_mm;
    float motor_to_wheel_ratio;
    float max_motor_rpm;
} OmniGeometry;

typedef struct
{
    float forward;
    float left;
    float yaw_arm_mm;
} OmniWheelProjection;

typedef struct
{
    OmniWheelProjection wheels[OMNI_WHEEL_COUNT];
    float motor_deg_per_mm;
    float max_motor_deg_s;
    float forward_projection[3][OMNI_WHEEL_COUNT];
} OmniKinematics;

// 车体 x 向前、y 向左，安装角从 x 轴逆时针量。
bool OmniKinematicsInit(OmniKinematics *model, const OmniGeometry *geometry);

// vx、vy 单位 mm/s，wz 单位 rad/s，逆时针为正，输出为电机转子 deg/s。
bool OmniMotorTargets(const OmniKinematics *model, float vx, float vy, float wz,
                      float targets[OMNI_WHEEL_COUNT]);

// 有效的轮端转子反馈（与安装方向一致）解算车体速度，单位 mm/s、rad/s。
bool OmniBodyVelocity(const OmniKinematics *model, const float motor_deg_s[OMNI_WHEEL_COUNT],
                      float *vx, float *vy, float *wz);

#endif
