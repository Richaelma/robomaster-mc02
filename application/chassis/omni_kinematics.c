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
    return true;
}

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
