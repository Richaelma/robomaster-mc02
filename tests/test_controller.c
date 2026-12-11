/**
 * @file test_controller.c
 * @brief PID小误差、积分、周期和重置的离线验证。
 * @details
 * 由tests/run_offline_tests.py选择编译执行，合成物理参数只在fixtures/；通过不代表实车已验收。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "controller.h"

static uint32_t tick_ms;
static int override_elapsed;
static float elapsed_override;

float DWT_GetDeltaT(uint32_t *counter)
{
    const uint32_t elapsed_ms = tick_ms - *counter;
    *counter = tick_ms;
    return override_elapsed ? elapsed_override : (float)elapsed_ms / 1000.0f;
}

static float Step(PIDInstance *pid, uint32_t elapsed_ms, float measure, float ref)
{
    tick_ms += elapsed_ms;
    return PIDCalculate(pid, measure, ref);
}

static void ExpectNear(float actual, float expected)
{
    assert(fabsf(actual - expected) < 0.0001f);
}

static void TestFractionalErrorAndOutputSaturation(void)
{
    PIDInstance pid;
    PID_Init_Config_s config = {.Kp = 2.0f, .DeadBand = 0.25f, .MaxOut = 4.0f};
    PIDInit(&pid, &config);

    ExpectNear(Step(&pid, 1, 0.0f, 0.24f), 0.0f);
    ExpectNear(Step(&pid, 1, 0.0f, 0.5f), 1.0f);
    ExpectNear(Step(&pid, 1, 0.0f, -0.5f), -1.0f);
    ExpectNear(Step(&pid, 1, 0.0f, 5.0f), 4.0f);
    ExpectNear(Step(&pid, 1, 0.0f, -5.0f), -4.0f);

    config.Improve = PID_OutputFilter;
    config.Output_LPF_RC = 0.5f;
    PIDInit(&pid, &config);
    ExpectNear(Step(&pid, 500, 0.0f, 10.0f), 4.0f);
    ExpectNear(Step(&pid, 500, 0.0f, -10.0f), -4.0f);
}

static void TestIntegralAntiWindup(void)
{
    PIDInstance pid;
    PID_Init_Config_s config = {
        .Kp = 2.0f, .Ki = 4.0f, .MaxOut = 3.0f,
        .Improve = PID_Integral_Limit, .IntegralLimit = 2.5f,
    };
    PIDInit(&pid, &config);

    // P alone saturates. The integrator may not wind up on the first step.
    ExpectNear(Step(&pid, 1000, 0.0f, 2.0f), 3.0f);
    ExpectNear(pid.Iout, 0.0f);
    ExpectNear(Step(&pid, 500, 0.0f, 0.5f), 2.0f);
    ExpectNear(Step(&pid, 1000, 0.0f, 0.5f), 3.0f);
    ExpectNear(pid.Iout, 2.0f);
    ExpectNear(pid.Last_ITerm, 1.0f);
    ExpectNear(Step(&pid, 1000, 0.0f, 1.0f), 3.0f);
    ExpectNear(pid.Iout, 2.0f);
    ExpectNear(Step(&pid, 500, 0.0f, -0.125f), 1.5f);
    ExpectNear(pid.Iout, 1.75f);

    // The integral limit also applies when the overall output is unsaturated.
    config.Kp = 0.0f;
    config.MaxOut = 10.0f;
    config.IntegralLimit = 1.25f;
    PIDInit(&pid, &config);
    ExpectNear(Step(&pid, 1000, 0.0f, 1.0f), 1.25f);
    ExpectNear(Step(&pid, 1000, 0.0f, -1.0f), -1.25f);

    config.Improve = PID_ChangingIntegrationRate;
    config.CoefA = 0.5f;
    config.CoefB = 0.25f;
    PIDInit(&pid, &config);
    ExpectNear(Step(&pid, 1000, 0.0f, 0.25f), 1.0f);
    ExpectNear(Step(&pid, 500, 0.0f, 0.5f), 1.5f);
}

static void TestTimingAndReset(void)
{
    PIDInstance pid;
    PID_Init_Config_s config = {.Kp = 1.0f, .Ki = 2.0f, .Kd = 0.5f, .MaxOut = 100.0f};
    PIDInit(&pid, &config);

    ExpectNear(Step(&pid, 100, 0.0f, 1.0f), 1.2f);
    ExpectNear(Step(&pid, 0, 0.0f, 2.0f), 2.2f);
    const float invalid_elapsed[] = {-0.001f, NAN, INFINITY};
    for (size_t i = 0; i < sizeof(invalid_elapsed) / sizeof(invalid_elapsed[0]); ++i)
    {
        override_elapsed = 1;
        elapsed_override = invalid_elapsed[i];
        ExpectNear(Step(&pid, 100, 0.0f, 2.5f), 2.7f);
        ExpectNear(pid.dt, 0.0f);
        ExpectNear(pid.Iout, 0.2f);
        ExpectNear(pid.Dout, 0.0f);
        override_elapsed = 0;
    }
    ExpectNear(Step(&pid, 100, 0.0f, 3.0f), 6.3f);

    tick_ms += 5000;
    pid.ERRORHandler.ERRORCount = 12U;
    pid.ERRORHandler.ERRORType = PID_MOTOR_BLOCKED_ERROR;
    PIDReset(&pid);
    assert(pid.DWT_CNT == tick_ms && !pid.HasHistory);
    assert(pid.ERRORHandler.ERRORCount == 0U && pid.ERRORHandler.ERRORType == PID_ERROR_NONE);
    assert(pid.Kp == config.Kp && pid.Ki == config.Ki && pid.Kd == config.Kd && pid.MaxOut == config.MaxOut);
    ExpectNear(pid.Iout, 0.0f);
    ExpectNear(pid.Output, 0.0f);
    ExpectNear(Step(&pid, 100, 0.0f, 3.0f), 3.6f);

    ExpectNear(Step(&pid, 100, NAN, 3.0f), 0.0f);
    assert(!pid.HasHistory);
    ExpectNear(Step(&pid, 100, 0.0f, 3.0f), 3.6f);
}

static void TestDerivativeOnMeasurement(void)
{
    PIDInstance pid;
    PID_Init_Config_s config = {
        .Kd = 1.0f, .MaxOut = 100.0f, .Derivative_LPF_RC = 0.25f,
        .Improve = PID_Derivative_On_Measurement | PID_DerivativeFilter,
    };
    PIDInit(&pid, &config);
    ExpectNear(Step(&pid, 250, 2.0f, 10.0f), 0.0f);
    ExpectNear(Step(&pid, 250, 3.0f, 10.0f), -2.0f);
    ExpectNear(Step(&pid, 250, 3.0f, 20.0f), -1.0f);
}

int main(void)
{
    TestFractionalErrorAndOutputSaturation();
    TestIntegralAntiWindup();
    TestTimingAndReset();
    TestDerivativeOnMeasurement();
    puts("PID controller fractional error, anti-windup, timing and reset passed");
    return 0;
}
