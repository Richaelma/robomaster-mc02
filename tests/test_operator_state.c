/**
 * @file test_operator_state.c
 * @brief 人工停止回中、模式/来源变化与运动限幅回归。
 * @details
 * 由tests/run_offline_tests.py选择编译执行，合成物理参数只在fixtures/；通过不代表实车已验收。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include <assert.h>
#include "operator_state.h"

int main(void)
{
    OperatorState_s state = {0};
    OperatorInput_s input = {.mode = 1, .online = true, .run_selected = true, .neutral = true};

    // Power-on and held-run input cannot enable driving.
    assert(!OperatorUpdate(&state, &input, true));
    assert(!OperatorUpdate(&state, &input, true));

    input.run_selected = false;
    input.stop_selected = true;
    assert(OperatorNeutralStop(&input));
    assert(!OperatorUpdate(&state, &input, true));
    input.stop_selected = false; // the physical switch may pass through its middle position
    assert(!OperatorUpdate(&state, &input, true));
    input.run_selected = true;
    assert(OperatorUpdate(&state, &input, true));

    input.neutral = false;
    assert(OperatorUpdate(&state, &input, true)); // movement is allowed after arming
    input.online = false;
    assert(!OperatorUpdate(&state, &input, true));
    assert(!OperatorNeutralStop(&input));
    input.online = true;
    input.neutral = true;
    assert(!OperatorUpdate(&state, &input, true)); // a recovered link cannot rearm

    input.run_selected = false;
    input.stop_selected = true;
    assert(!OperatorUpdate(&state, &input, true));
    input.run_selected = true;
    input.stop_selected = false;
    input.neutral = false;
    assert(!OperatorUpdate(&state, &input, true)); // attempted arm away from neutral
    input.neutral = true;
    assert(!OperatorUpdate(&state, &input, true)); // return to neutral is not a fresh arm

    input.run_selected = false;
    input.stop_selected = true;
    assert(!OperatorUpdate(&state, &input, true));
    input.run_selected = true;
    input.stop_selected = false;
    assert(OperatorUpdate(&state, &input, true));
    ++input.epoch; // a transient loss occurred between two task polls
    assert(!OperatorUpdate(&state, &input, true));

    input.run_selected = false;
    input.stop_selected = true;
    assert(!OperatorUpdate(&state, &input, false)); // fault still latched downstream
    assert(OperatorNeutralStop(&input)); // explicit operator stop can clear the wheel latch
    assert(!OperatorUpdate(&state, &input, true));
    input.run_selected = true;
    input.stop_selected = false;
    assert(OperatorUpdate(&state, &input, true));
    assert(!OperatorUpdate(&state, &input, false)); // wheel feedback is lost again
    assert(!OperatorUpdate(&state, &input, true));

    input.run_selected = false;
    input.stop_selected = true;
    assert(!OperatorUpdate(&state, &input, true));
    ++input.mode; // switching between joystick and keyboard does not inherit arm permission
    input.run_selected = true;
    input.stop_selected = false;
    assert(!OperatorUpdate(&state, &input, true));

    OperatorMotion_s motion = OperatorKeyboard(OPERATOR_KEY_W | OPERATOR_KEY_A | OPERATOR_KEY_Q);
    assert(motion.forward == 1.0f && motion.left == 1.0f && motion.yaw == 1.0f);
    motion = OperatorLimitMotion(motion, 100.0f, 1.25f);
    assert(fabsf(hypotf(motion.forward, motion.left) - 100.0f) < 1e-4f);
    assert(motion.yaw == 1.25f);
    motion = OperatorKeyboard(OPERATOR_KEY_S | OPERATOR_KEY_D | OPERATOR_KEY_E);
    assert(motion.forward == -1.0f && motion.left == -1.0f && motion.yaw == -1.0f);
    motion = OperatorKeyboard(OPERATOR_MOTION_KEYS);
    assert(motion.forward == 0.0f && motion.left == 0.0f && motion.yaw == 0.0f);
    motion = OperatorLimitMotion((OperatorMotion_s){.yaw = -2.0f}, 100.0f, 1.25f);
    assert(motion.yaw == -1.25f);
    return 0;
}
