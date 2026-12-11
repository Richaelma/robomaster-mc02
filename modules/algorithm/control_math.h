/**
 * @file control_math.h
 * @brief 显式单位/采样周期的便携控制数学接口。
 * @details
 * RC与dt单位s，角度默认rad；向量旋转保持输入物理单位，允许输入输出同一存储。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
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

/* 首样本建立计数位置，采样间真实位移须小于半圈，输出连续rad。 */
float EncoderUnwrapUpdate(EncoderUnwrap *encoder, uint32_t count, uint32_t counts_per_turn);

bool QuaternionNormalize(float q[4]);
bool QuaternionFromGravity(const float accel[3], float q[4]);
void QuaternionRotate(const float q[4], const float input[3], float output[3]);
void QuaternionInverseRotate(const float q[4], const float input[3], float output[3]);
/* 标准ZYX角为rad，q为{w,x,y,z}；与旧SeaSky的度制字段不同。 */
void QuaternionFromEuler(float yaw, float pitch, float roll, float q[4]);
void QuaternionToEuler(const float q[4], float *yaw, float *pitch, float *roll);

#endif
