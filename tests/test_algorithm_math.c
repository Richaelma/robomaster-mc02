/**
 * @file test_algorithm_math.c
 * @brief PID及控制数学工具的离线数值回归。
 * @details
 * 由tests/run_offline_tests.py选择编译执行，合成物理参数只在fixtures/；通过不代表实车已验收。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include "control_math.h"
#include "controller.h"
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>

float DWT_GetDeltaT(uint32_t *counter)
{
    (void)counter;
    return 0.001f;
}

static void Near(float value, float expected)
{
    assert(fabsf(value - expected) < 0.0001f);
}

int main(void)
{
    float state = 0.0f;
    for (unsigned sample = 0; sample < 10; ++sample)
        state = ControlLowPass(state, 1.0f, 0.1f, 0.1f);
    Near(state, 1.0f - powf(0.5f, 10.0f));
    Near(ControlLowPass(state, NAN, 0.1f, 0.1f), state);
    Near(ControlRamp(0.0f, 10.0f, 2.0f, 0.25f), 0.5f);
    Near(ControlRamp(0.4f, 0.5f, 2.0f, 0.25f), 0.5f);
    Near(ControlWrap(-1.0f, 360.0f), 359.0f);
    Near(ControlWrapPi(3.0f * CONTROL_PI), -CONTROL_PI);
    assert(isnan(ControlWrap(INFINITY, 360.0f)));
    EncoderUnwrap encoder = {0};
    (void)EncoderUnwrapUpdate(&encoder, 8190u, 8192u);
    (void)EncoderUnwrapUpdate(&encoder, 2u, 8192u);
    assert(encoder.total_counts == 8194);
    (void)EncoderUnwrapUpdate(&encoder, 8191u, 8192u);
    assert(encoder.total_counts == 8191);

    const float gravity[][3] = {{0, 0, 9.81f}, {0, 0, -9.81f}, {9.81f, 0, 0}};
    for (unsigned sample = 0; sample < 3; ++sample)
    {
        float q[4], earth[3];
        assert(QuaternionFromGravity(gravity[sample], q));
        QuaternionRotate(q, gravity[sample], earth);
        Near(earth[0], 0.0f);
        Near(earth[1], 0.0f);
        Near(earth[2], 9.81f);
    }
    float q[4], yaw, pitch, roll;
    QuaternionFromEuler(0.4f, -0.3f, 0.2f, q);
    QuaternionToEuler(q, &yaw, &pitch, &roll);
    Near(yaw, 0.4f);
    Near(pitch, -0.3f);
    Near(roll, 0.2f);
    float vector[3] = {1.0f, 2.0f, 3.0f};
    QuaternionRotate(q, vector, vector);
    QuaternionInverseRotate(q, vector, vector);
    Near(vector[0], 1.0f);
    Near(vector[1], 2.0f);
    Near(vector[2], 3.0f);

    PIDInstance outer, inner;
    const PID_Init_Config_s outer_config = {.Kp = 2.0f, .MaxOut = 3.0f};
    const PID_Init_Config_s inner_config = {.Kp = 4.0f, .MaxOut = 5.0f};
    PIDInit(&outer, &outer_config);
    PIDInit(&inner, &inner_config);
    Near(PIDCascadeCalculateWithDt(&outer, &inner, 0.0f, 1.0f, 1.0f, 0.001f), 4.0f);
    Near(PIDCascadeCalculateWithDt(&outer, &inner, NAN, 1.0f, 1.0f, 0.001f), 0.0f);
    Near(PIDCascadeCalculateWithDt(&outer, &inner, 0.0f, 1.0f, FLT_MAX, 0.001f), 0.0f);
    PID_Init_Config_s invalid = {.Kp = NAN, .MaxOut = 5.0f};
    assert(!PIDConfigurationValid(&invalid));
    PIDInit(&inner, &invalid);
    Near(PIDCalculateWithDt(&inner, 0.0f, 100.0f, 0.001f), 0.0f);
    puts("Portable filters, ramp, encoder, quaternion and cascaded PID passed");
    return 0;
}
