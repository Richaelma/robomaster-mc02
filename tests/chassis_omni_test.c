/**
 * @file chassis_omni_test.c
 * @brief 普通全向轮几何、正逆解算和同比限速回归。
 * @details
 * 由tests/run_offline_tests.py选择编译执行，合成物理参数只在fixtures/；通过不代表实车已验收。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include "general_def.h"
#include "omni_kinematics.h"
#include "robot_def.h"

static void ExpectTargets(const OmniKinematics *model, float vx, float vy, float wz,
                          const float expected[OMNI_WHEEL_COUNT])
{
    float targets[OMNI_WHEEL_COUNT];
    assert(OmniMotorTargets(model, vx, vy, wz, targets));
    for (size_t i = 0; i < OMNI_WHEEL_COUNT; ++i)
        assert(fabsf(targets[i] - expected[i]) < 1.0e-3f);
}

int main(void)
{
    // Synthetic measurements exercise both a rectangular X layout and independently placed wheels.
    const OmniGeometry x_layout = {
        .wheels = {{200, 120, 135}, {200, -120, 45}, {-200, 120, -135}, {-200, -120, -45}},
        .radius_mm = 50.0f,
        .motor_to_wheel_ratio = 2.0f,
        .max_motor_rpm = 100.0f,
    };
    OmniKinematics model = {0};
    float targets[OMNI_WHEEL_COUNT];
    assert(!OmniMotorTargets(&model, 0.0f, 0.0f, 0.0f, targets));
    assert(OmniKinematicsInit(&model, &x_layout));
    const float motor_deg_per_mm = 2.0f / 50.0f * RAD_2_DEGREE;
    const float axis = 40.0f * motor_deg_per_mm / sqrtf(2.0f);
    const float turn = 0.5f * 320.0f * motor_deg_per_mm / sqrtf(2.0f);
    ExpectTargets(&model, 0, 0, 0, (float[]){0, 0, 0, 0});
    ExpectTargets(&model, 40, 0, 0, (float[]){-axis, axis, -axis, axis});
    ExpectTargets(&model, 0, 40, 0, (float[]){axis, axis, -axis, -axis});
    ExpectTargets(&model, 0, 0, 0.5f, (float[]){turn, turn, turn, turn});
    ExpectTargets(&model, 900, 300, 0, (float[]){-300, 600, -600, 300});
    assert(!OmniMotorTargets(&model, NAN, 0.0f, 0.0f, targets));
    assert(!OmniMotorTargets(&model, 0.0f, 0.0f, FLT_MAX, targets));

    OmniGeometry layout = x_layout;
    layout.wheels[0] = (OmniWheelPose){100, 150, 90};
    layout.wheels[1] = (OmniWheelPose){150, -80, 0};
    layout.wheels[2] = (OmniWheelPose){-200, 120, 180};
    layout.wheels[3] = (OmniWheelPose){-110, -70, -90};
    assert(OmniKinematicsInit(&model, &layout));
    float vx, vy, wz;
    assert(OmniMotorTargets(&model, 30, 70, 0.5f, targets));
    assert(OmniBodyVelocity(&model, targets, &vx, &vy, &wz));
    assert(fabsf(vx - 30) < 1.0e-3f && fabsf(vy - 70) < 1.0e-3f && fabsf(wz - 0.5f) < 1.0e-5f);
    targets[0] = NAN;
    assert(!OmniBodyVelocity(&model, targets, &vx, &vy, &wz));
    ExpectTargets(&model, 30, 70, 0.5f, (float[]){
        120 * motor_deg_per_mm, 70 * motor_deg_per_mm, 30 * motor_deg_per_mm, -15 * motor_deg_per_mm
    });

    OmniGeometry invalid = x_layout;
    invalid.radius_mm = 0.0f;
    assert(!OmniKinematicsInit(&model, &invalid));
    assert(!OmniMotorTargets(&model, 1.0f, 0.0f, 0.0f, targets));
    invalid = x_layout;
    invalid.wheels[0].drive_angle_deg = NAN;
    assert(!OmniKinematicsInit(&model, &invalid));
    invalid = x_layout;
    for (size_t i = 0; i < OMNI_WHEEL_COUNT; ++i)
        invalid.wheels[i].drive_angle_deg = 0.0f;
    assert(!OmniKinematicsInit(&model, &invalid));
    invalid.wheels[0] = (OmniWheelPose){200, 0, 0};
    invalid.wheels[1] = (OmniWheelPose){0, 120, 90};
    invalid.wheels[2] = (OmniWheelPose){-200, 0, 180};
    invalid.wheels[3] = (OmniWheelPose){0, -120, -90};
    assert(!OmniKinematicsInit(&model, &invalid));

    // 采用单位传动比和测试上限，仅验证实车 CAD 的几何和各轮方向。
    const OmniGeometry cad_layout = {
        .wheels = {MC02_WHEEL_LF_POSE, MC02_WHEEL_RF_POSE, MC02_WHEEL_LB_POSE, MC02_WHEEL_RB_POSE},
        .radius_mm = MC02_WHEEL_RADIUS_MM,
        .motor_to_wheel_ratio = 1.0f,
        .max_motor_rpm = 100.0f,
    };
    assert(OmniKinematicsInit(&model, &cad_layout));
    const float cad_axis = 40.0f * RAD_2_DEGREE / (cad_layout.radius_mm * sqrtf(2.0f));
    ExpectTargets(&model, 40, 0, 0, (float[]){-cad_axis, cad_axis, -cad_axis, cad_axis});
    ExpectTargets(&model, 0, 40, 0, (float[]){cad_axis, cad_axis, -cad_axis, -cad_axis});
    assert(OmniMotorTargets(&model, 0, 0, 1.0f, targets));
    for (size_t i = 0; i < OMNI_WHEEL_COUNT; ++i)
        assert(targets[i] > 157.0f && targets[i] < 159.0f);

    puts("Ordinary omni-wheel chassis tests passed with synthetic and CAD geometries");
    return 0;
}
