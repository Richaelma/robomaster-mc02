#ifndef CONTROL_MATH_H
#define CONTROL_MATH_H

#include <stdbool.h>
#include <stdint.h>

#define CONTROL_PI 3.14159265358979323846f

float ControlClamp(float value, float minimum, float maximum);
float ControlLowPass(float state, float input, float rc_s, float dt_s);
float ControlRamp(float state, float target, float rate_per_s, float dt_s);
float ControlWrap(float angle, float period);
float ControlWrapPi(float angle_rad);

typedef struct
{
    int64_t total_counts;
    uint32_t last_count;
    bool initialized;
} EncoderUnwrap;

/* First sample establishes position. Sample displacement must stay below half a turn. */
float EncoderUnwrapUpdate(EncoderUnwrap *encoder, uint32_t count, uint32_t counts_per_turn);

bool QuaternionNormalize(float q[4]);
bool QuaternionFromGravity(const float accel[3], float q[4]);
void QuaternionRotate(const float q[4], const float input[3], float output[3]);
void QuaternionInverseRotate(const float q[4], const float input[3], float output[3]);
/* ZYX angles in radians, q is scalar-first. */
void QuaternionFromEuler(float yaw, float pitch, float roll, float q[4]);
void QuaternionToEuler(const float q[4], float *yaw, float *pitch, float *roll);

#endif
