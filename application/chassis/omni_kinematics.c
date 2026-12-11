/**
 * @file omni_kinematics.c
 * @brief 按实际轮心和滚动方向计算普通全向轮正逆运动学。
 * @details
 * 车体x前/y左，z逆时针；几何mm/deg，车体参考mm/s、rad/s，转子速度deg/s。
 * 初始化缓存投影与最小二乘正解算，运行只投影和同比限速，不访问硬件。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include "omni_kinematics.h"

#include <math.h>
#include <stddef.h>
#include "general_def.h"

static float OmniDeterminant(
    const OmniWheelProjection *a, const OmniWheelProjection *b, const OmniWheelProjection *c,
    float extent_mm)
{
    const float a_yaw = a->yaw_arm_mm / extent_mm;
    const float b_yaw = b->yaw_arm_mm / extent_mm;
    const float c_yaw = c->yaw_arm_mm / extent_mm;
    return a->forward * (b->left * c_yaw - b_yaw * c->left)
         - a->left * (b->forward * c_yaw - b_yaw * c->forward)
         + a_yaw * (b->forward * c->left - b->left * c->forward);
}

/**
 * @brief 校验几何并预计算轮位投影和最小二乘正解算矩阵。
 * @note 应用初始化调用；滚动角从车体+x逆时针量，比例为转子/轮端。
 */
bool OmniKinematicsInit(OmniKinematics *model, const OmniGeometry *geometry)
{
    model->max_motor_deg_s = 0.0f;
    if (!isfinite(geometry->radius_mm) || geometry->radius_mm <= 0.0f ||
        !isfinite(geometry->motor_to_wheel_ratio) || geometry->motor_to_wheel_ratio <= 0.0f ||
        !isfinite(geometry->max_motor_rpm) || geometry->max_motor_rpm <= 0.0f ||
        geometry->max_motor_rpm > 32767.0f)
        return false;

    const float motor_deg_per_mm = geometry->motor_to_wheel_ratio / geometry->radius_mm * RAD_2_DEGREE;
    if (!isfinite(motor_deg_per_mm) || motor_deg_per_mm <= 0.0f)
        return false;

    float extent_mm = 0.0f;
    for (size_t i = 0; i < OMNI_WHEEL_COUNT; ++i)
    {
        const OmniWheelPose *pose = &geometry->wheels[i];
        if (!isfinite(pose->x_mm) || !isfinite(pose->y_mm) || !isfinite(pose->drive_angle_deg))
            return false;
        const float heading = pose->drive_angle_deg * DEGREE_2_RAD;
        OmniWheelProjection *wheel = &model->wheels[i];
        wheel->forward = cosf(heading);
        wheel->left = sinf(heading);
        wheel->yaw_arm_mm = pose->x_mm * wheel->left - pose->y_mm * wheel->forward;
        if (!isfinite(wheel->yaw_arm_mm))
            return false;
        extent_mm = fmaxf(extent_mm, fmaxf(fabsf(pose->x_mm), fabsf(pose->y_mm)));
    }
    if (extent_mm <= 0.0f)
        return false;

    // 用无量纲投影检查是否存在独立的前进、横移和旋转自由度。
    const OmniWheelProjection *p = model->wheels;
    const float tolerance = 1.0e-4f;
    if (fabsf(OmniDeterminant(&p[0], &p[1], &p[2], extent_mm)) <= tolerance &&
        fabsf(OmniDeterminant(&p[0], &p[1], &p[3], extent_mm)) <= tolerance &&
        fabsf(OmniDeterminant(&p[0], &p[2], &p[3], extent_mm)) <= tolerance &&
        fabsf(OmniDeterminant(&p[1], &p[2], &p[3], extent_mm)) <= tolerance)
        return false;

    model->motor_deg_per_mm = motor_deg_per_mm;
    model->max_motor_deg_s = geometry->max_motor_rpm * RPM_2_ANGLE_PER_SEC;
    // 正解算缓存(AᵀA)⁻¹Aᵀ；先按轮位尺度归一化旋转列，避免mm与单位方向混合恶化条件数。
    float projection[OMNI_WHEEL_COUNT][3];
    float normal[3][3] = {0};
    for (size_t wheel = 0; wheel < OMNI_WHEEL_COUNT; ++wheel)
    {
        projection[wheel][0] = p[wheel].forward;
        projection[wheel][1] = p[wheel].left;
        projection[wheel][2] = p[wheel].yaw_arm_mm / extent_mm;
        for (size_t row = 0; row < 3; ++row)
            for (size_t col = 0; col < 3; ++col)
                normal[row][col] += projection[wheel][row] * projection[wheel][col];
    }
    const float determinant = normal[0][0] * (normal[1][1] * normal[2][2] - normal[1][2] * normal[2][1])
        - normal[0][1] * (normal[1][0] * normal[2][2] - normal[1][2] * normal[2][0])
        + normal[0][2] * (normal[1][0] * normal[2][1] - normal[1][1] * normal[2][0]);
    if (!isfinite(determinant) || determinant <= 1.0e-6f)
    {
        model->max_motor_deg_s = 0;
        return false;
    }
    for (size_t row = 0; row < 3; ++row)
        for (size_t wheel = 0; wheel < OMNI_WHEEL_COUNT; ++wheel)
        {
            float coefficient = 0;
            for (size_t col = 0; col < 3; ++col)
            {
                const size_t a = (col + 1) % 3, b = (col + 2) % 3;
                const size_t c = (row + 1) % 3, d = (row + 2) % 3;
                const float cofactor = normal[a][c] * normal[b][d] - normal[a][d] * normal[b][c];
                coefficient += cofactor / determinant * projection[wheel][col];
            }
            model->forward_projection[row][wheel] = coefficient / motor_deg_per_mm /
                                                   (row == 2 ? extent_mm : 1.0f);
        }
    return true;
}

/**
 * @brief 将车体速度投影为四轮转子deg/s，并保持比例统一限速。
 * @note rim=vx*cos(a)+vy*sin(a)+(x*sin(a)-y*cos(a))*wz；乘齿比/半径及rad→deg。
 */
bool OmniMotorTargets(
    const OmniKinematics *model, float vx, float vy, float wz, float targets[OMNI_WHEEL_COUNT])
{
    if (model->max_motor_deg_s <= 0.0f)
        return false;

    float speeds[OMNI_WHEEL_COUNT];
    float peak = 0.0f;
    for (size_t i = 0; i < OMNI_WHEEL_COUNT; ++i)
    {
        const OmniWheelProjection *wheel = &model->wheels[i];
        const float rim_mm_s = wheel->forward * vx + wheel->left * vy + wheel->yaw_arm_mm * wz;
        speeds[i] = rim_mm_s * model->motor_deg_per_mm;
        if (!isfinite(speeds[i]))
            return false;
        peak = fmaxf(peak, fabsf(speeds[i]));
    }

    float scale = 1.0f;
    if (peak > model->max_motor_deg_s)
        scale = model->max_motor_deg_s / peak;
    for (size_t i = 0; i < OMNI_WHEEL_COUNT; ++i)
        targets[i] = speeds[i] * scale;
    return true;
}

/**
 * @brief 从方向与模型一致的转子deg/s估计车体mm/s和rad/s。
 * @note 使用初始化缓存的最小二乘伪逆；这是速度解算，不含积分里程计。
 */
bool OmniBodyVelocity(const OmniKinematics *model, const float motor_deg_s[OMNI_WHEEL_COUNT],
                      float *vx, float *vy, float *wz)
{
    if (model->max_motor_deg_s <= 0)
        return false;
    float result[3] = {0};
    for (size_t row = 0; row < 3; ++row)
        for (size_t wheel = 0; wheel < OMNI_WHEEL_COUNT; ++wheel)
            result[row] += model->forward_projection[row][wheel] * motor_deg_s[wheel];
    if (!isfinite(result[0]) || !isfinite(result[1]) || !isfinite(result[2]))
        return false;
    *vx = result[0];
    *vy = result[1];
    *wz = result[2];
    return true;
}
