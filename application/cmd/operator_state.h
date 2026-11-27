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
    OPERATOR_WASD_MASK = OPERATOR_KEY_W | OPERATOR_KEY_S | OPERATOR_KEY_A | OPERATOR_KEY_D,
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
} OperatorPlanar_s;

static inline bool OperatorNeutralStop(const OperatorInput_s *input)
{
    return input->online && input->mode != 0 && input->stop_selected && input->neutral;
}

static inline bool OperatorUpdate(OperatorState_s *state, const OperatorInput_s *input,
                                  bool drive_ready)
{
    // A new link or a change of input mode cannot inherit previous permission.
    if (state->epoch != input->epoch || state->mode != input->mode || !input->online ||
        input->mode == 0 || !drive_ready)
    {
        *state = (OperatorState_s){.epoch = input->epoch, .mode = input->mode};
    }
    if (input->online && input->mode != 0 && drive_ready)
    {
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
            // An attempted arm with non-neutral inputs requires a new stop gesture.
            state->stop_seen = false;
        }
    }
    return state->running;
}

static inline OperatorPlanar_s OperatorWASD(uint8_t keys)
{
    return (OperatorPlanar_s){
        (float)((keys & OPERATOR_KEY_W) != 0) - (float)((keys & OPERATOR_KEY_S) != 0),
        (float)((keys & OPERATOR_KEY_A) != 0) - (float)((keys & OPERATOR_KEY_D) != 0),
    };
}

static inline OperatorPlanar_s OperatorLimitPlanar(OperatorPlanar_s axis, float limit)
{
    if (!(limit > 0.0f) || !isfinite(limit) || !isfinite(axis.forward) || !isfinite(axis.left))
        return (OperatorPlanar_s){0};
    const float magnitude_sq = axis.forward * axis.forward + axis.left * axis.left;
    const float gain = magnitude_sq > 1.0f ? limit / sqrtf(magnitude_sq) : limit;
    return (OperatorPlanar_s){axis.forward * gain, axis.left * gain};
}

#endif
