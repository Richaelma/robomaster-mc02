/**
 * @file operator_state.h
 * @brief 人工输入的停止回中、来源代次与运动归一化。
 * @details
 * 纯计算接口由RobotCMD调用，输入是已解析的人工样本；不访问串口或直接驱动电机。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#ifndef MC02_OPERATOR_STATE_H
#define MC02_OPERATOR_STATE_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

enum
{
    OPERATOR_KEY_W = 1u << 0,
    OPERATOR_KEY_S = 1u << 1,
    OPERATOR_KEY_A = 1u << 2,
    OPERATOR_KEY_D = 1u << 3,
    OPERATOR_KEY_Q = 1u << 6,
    OPERATOR_KEY_E = 1u << 7,
    OPERATOR_MOTION_KEYS = OPERATOR_KEY_W | OPERATOR_KEY_S | OPERATOR_KEY_A |
                           OPERATOR_KEY_D | OPERATOR_KEY_Q | OPERATOR_KEY_E,
};

typedef struct
{
    uint32_t epoch;
    uint8_t mode;
    bool online;
    bool stop_selected;
    bool run_selected;
    bool neutral;
} OperatorInput_s;

typedef struct
{
    uint32_t epoch;
    uint8_t mode;
    bool stop_seen;
    bool running;
} OperatorState_s;

typedef struct
{
    float forward;
    float left;
    float yaw;
} OperatorMotion_s;

static inline bool OperatorNeutralStop(const OperatorInput_s *input)
{
    return input->online && input->mode != 0 && input->stop_selected && input->neutral;
}

static inline bool OperatorUpdate(OperatorState_s *state, const OperatorInput_s *input,
                                  bool drive_ready)
{
    const bool ready = input->online && input->mode != 0 && drive_ready;
    // 链路重建或模式切换后，需要重新回中使能。
    if (!ready || state->epoch != input->epoch || state->mode != input->mode)
        *state = (OperatorState_s){.epoch = input->epoch, .mode = input->mode};
    if (!ready)
        return false;

    if (input->stop_selected)
    {
        state->stop_seen = input->neutral;
        state->running = false;
    }
    else if (!input->run_selected)
    {
        state->running = false;
    }
    else if (!state->running)
    {
        state->running = state->stop_seen && input->neutral;
        // 带输入尝试使能后，必须重新执行停止挡回中。
        state->stop_seen = false;
    }
    return state->running;
}

static inline OperatorMotion_s OperatorKeyboard(uint8_t keys)
{
    return (OperatorMotion_s){
        (float)((keys & OPERATOR_KEY_W) != 0) - (float)((keys & OPERATOR_KEY_S) != 0),
        (float)((keys & OPERATOR_KEY_A) != 0) - (float)((keys & OPERATOR_KEY_D) != 0),
        (float)((keys & OPERATOR_KEY_Q) != 0) - (float)((keys & OPERATOR_KEY_E) != 0),
    };
}

// 调用方在使能前确认两个限值有效。输入来自已解析的有限幅摇杆或按键。
static inline OperatorMotion_s OperatorLimitMotion(OperatorMotion_s axis, float linear_limit, float yaw_limit)
{
    const float magnitude_sq = axis.forward * axis.forward + axis.left * axis.left;
    const float gain = magnitude_sq > 1.0f ? linear_limit / sqrtf(magnitude_sq) : linear_limit;
    const float yaw = fmaxf(-1.0f, fminf(1.0f, axis.yaw));
    return (OperatorMotion_s){axis.forward * gain, axis.left * gain, yaw * yaw_limit};
}

#endif
