/**
 * @file test_services.c
 * @brief 静态电机表、安全联锁与任务统计的离线回归。
 * @details
 * 由tests/run_offline_tests.py选择编译执行，合成物理参数只在fixtures/；通过不代表实车已验收。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "motor_manager.h"
#include "safety.h"
#include "diagnostics.h"

int main(void)
{
    // A recovered wheel cannot resume until a neutral stop clears the latch.
    assert(!SafetyUpdateChassis(0, false, false, true));
    assert(!SafetyUpdateChassis(15, false, false, true));
    assert(!SafetyUpdateChassis(15, false, true, false));
    assert(SafetyUpdateChassis(15, false, false, true));
    assert(!SafetyUpdateChassis(15, true, false, true));
    assert(!SafetyUpdateChassis(15, false, false, true));
    assert(!SafetyUpdateChassis(15, false, true, false));
    assert(SafetyUpdateChassis(15, false, false, true));
    SafetyLatchCritical(SAFETY_FAULT_TASK_CREATION);
    assert(!SafetyUpdateChassis(15, false, true, true));

    assert(MotorManagerConfigValid());
    assert(mc02_motors[MOTOR_LOADER].bus == 3 && mc02_motors[MOTOR_YAW].bus == 3 &&
           mc02_motors[MOTOR_PITCH].bus == 2);
    assert(mc02_motors[MOTOR_YAW].device_id == 0x02 && mc02_motors[MOTOR_PITCH].device_id == 0x01);
    assert(mc02_motors[MOTOR_YAW].feedback_id == 0 && mc02_motors[MOTOR_PITCH].feedback_id == 0);
    assert(!mc02_motors[MOTOR_YAW].configured && mc02_motors[MOTOR_YAW].isolated);
    assert(!mc02_motors[MOTOR_PITCH].configured && !mc02_motors[MOTOR_LOADER].configured);
    mc02_motors[MOTOR_WHEEL_LF].configured = true;
    mc02_motors[MOTOR_WHEEL_LF].device_id = 1;
    mc02_motors[MOTOR_WHEEL_LF].feedback_id = 0x201;
    MotorFeedback input = {.timestamp_ms = UINT32_MAX - 5,
        .valid = MOTOR_VALID_VELOCITY | MOTOR_VALID_FAULT, .velocity_rad_s = 2};
    MotorManagerPublish(1, 0x201, &input);
    MotorDeviceStatus result = MotorManagerRead(MOTOR_WHEEL_LF, 3, 20);
    assert(result.online && result.feedback.velocity_rad_s == 2);
    assert(!(result.feedback.valid & MOTOR_VALID_POSITION));
    assert(!MotorManagerRead(MOTOR_WHEEL_LF, 30, 20).feedback.valid);
    mc02_motors[MOTOR_WHEEL_RF] = mc02_motors[MOTOR_WHEEL_LF];
    assert(!MotorManagerConfigValid());

    DiagnosticsTaskBegin(TASK_MOTOR, UINT32_MAX - 100, 1000);
    DiagnosticsTaskEnd(TASK_MOTOR, 99, 1, 1000);
    assert(mc02_task_diagnostics[TASK_MOTOR].execution_us == 200);
    DiagnosticsTaskBegin(TASK_MOTOR, 1099, 1000);
    DiagnosticsTaskEnd(TASK_MOTOR, 2599, 2, 1000);
    assert(mc02_task_diagnostics[TASK_MOTOR].max_jitter_us == 200);
    assert(mc02_task_diagnostics[TASK_MOTOR].overruns == 1);
    puts("Safety rearm, critical faults, device freshness/ID conflicts and task timing passed");
    return 0;
}
