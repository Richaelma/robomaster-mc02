#include "control_math.h"
#include <math.h>

float ControlClamp(float value, float minimum, float maximum)
{
    if (!isfinite(value))
        return 0.0f;
    return fminf(fmaxf(value, minimum), maximum);
}

float ControlLowPass(float state, float input, float rc_s, float dt_s)
{
    if (!isfinite(input) || !isfinite(rc_s) || rc_s < 0.0f || !isfinite(dt_s) || dt_s <= 0.0f)
        return state;
    return state + (input - state) * dt_s / (rc_s + dt_s);
}

float ControlRamp(float state, float target, float rate_per_s, float dt_s)
{
    if (!isfinite(target) || !isfinite(rate_per_s) || rate_per_s < 0.0f || !isfinite(dt_s) || dt_s <= 0.0f)
        return state;
    const float step = rate_per_s * dt_s;
    return state + ControlClamp(target - state, -step, step);
}

float ControlWrap(float angle, float period)
{
    if (!isfinite(angle) || !isfinite(period) || period <= 0.0f)
        return NAN;
    const float result = fmodf(angle, period);
    return result < 0.0f ? result + period : result;
}

float ControlWrapPi(float angle_rad)
{
    return ControlWrap(angle_rad + CONTROL_PI, 2.0f * CONTROL_PI) - CONTROL_PI;
}

float EncoderUnwrapUpdate(EncoderUnwrap *encoder, uint32_t count, uint32_t counts_per_turn)
{
    if (counts_per_turn < 2u || count >= counts_per_turn)
        return NAN;
    if (!encoder->initialized)
    {
        encoder->total_counts = count;
        encoder->initialized = true;
    }
    else
    {
        int64_t delta = (int64_t)count - encoder->last_count;
        if (delta > (int64_t)counts_per_turn / 2)
            delta -= counts_per_turn;
        else if (delta < -(int64_t)counts_per_turn / 2)
            delta += counts_per_turn;
        encoder->total_counts += delta;
    }
    encoder->last_count = count;
    return (float)encoder->total_counts * (2.0f * CONTROL_PI / (float)counts_per_turn);
}

bool QuaternionNormalize(float q[4])
{
    const float norm_squared = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    if (!isfinite(norm_squared) || norm_squared < 1e-12f)
        return false;
    const float inverse = 1.0f / sqrtf(norm_squared);
    for (unsigned i = 0; i < 4; ++i)
        q[i] *= inverse;
    return true;
}

bool QuaternionFromGravity(const float accel[3], float q[4])
{
    const float norm = sqrtf(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]);
    if (!isfinite(norm) || norm < 1e-6f)
        return false;
    /* Shortest rotation from measured gravity to +Z. The inverted case uses +X. */
    q[0] = norm + accel[2];
    q[1] = accel[1];
    q[2] = -accel[0];
    q[3] = 0.0f;
    if (q[0] < norm * 1e-6f)
    {
        q[0] = 0.0f;
        q[1] = 1.0f;
        q[2] = 0.0f;
    }
    return QuaternionNormalize(q);
}

void QuaternionRotate(const float q[4], const float input[3], float output[3])
{
    const float x = input[0], y = input[1], z = input[2];
    output[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * x +
                       (q[1] * q[2] - q[0] * q[3]) * y + (q[1] * q[3] + q[0] * q[2]) * z);
    output[1] = 2.0f * ((q[1] * q[2] + q[0] * q[3]) * x +
                       (0.5f - q[1] * q[1] - q[3] * q[3]) * y + (q[2] * q[3] - q[0] * q[1]) * z);
    output[2] = 2.0f * ((q[1] * q[3] - q[0] * q[2]) * x +
                       (q[2] * q[3] + q[0] * q[1]) * y + (0.5f - q[1] * q[1] - q[2] * q[2]) * z);
}

void QuaternionInverseRotate(const float q[4], const float input[3], float output[3])
{
    const float inverse[4] = {q[0], -q[1], -q[2], -q[3]};
    QuaternionRotate(inverse, input, output);
}

void QuaternionFromEuler(float yaw, float pitch, float roll, float q[4])
{
    const float cy = cosf(yaw * 0.5f), sy = sinf(yaw * 0.5f);
    const float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
    const float cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f);
    q[0] = cy * cp * cr + sy * sp * sr;
    q[1] = cy * cp * sr - sy * sp * cr;
    q[2] = cy * sp * cr + sy * cp * sr;
    q[3] = sy * cp * cr - cy * sp * sr;
}

void QuaternionToEuler(const float q[4], float *yaw, float *pitch, float *roll)
{
    *yaw = atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]), 1.0f - 2.0f * (q[2] * q[2] + q[3] * q[3]));
    *pitch = asinf(ControlClamp(2.0f * (q[0] * q[2] - q[3] * q[1]), -1.0f, 1.0f));
    *roll = atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]), 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2]));
}
