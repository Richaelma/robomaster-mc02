/**
 * @file control_math.c
 * @brief 控制用滤波、变化率、编码器展开与标准四元数运算。
 * @details
 * 独立于硬件；四元数{w,x,y,z}、标准ZYX弧度。正向旋转按q定义把源坐标向量转到目标坐标。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include "control_math.h"
#include <math.h>

float ControlClamp(float value, float minimum, float maximum)
{
    if (!isfinite(value))
        return 0.0f;
    return fminf(fmaxf(value, minimum), maximum);
}

/**
 * @brief 以dt/(RC+dt)对输入执行一阶低通。
 * @note RC和dt为秒，输入/状态单位相同；本接口可用不等于所有配置宏均已接入。
 */
float ControlLowPass(float state, float input, float rc_s, float dt_s)
{
    if (!isfinite(input) || !isfinite(rc_s) || rc_s < 0.0f || !isfinite(dt_s) || dt_s <= 0.0f)
        return state;
    return state + (input - state) * dt_s / (rc_s + dt_s);
}

/**
 * @brief 按每秒最大变化率限制单步参考变化。
 * @note rate_per_s为信号单位/秒，dt为秒，不是自动S曲线或轨迹规划。
 */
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

/**
 * @brief 以半圈判据展开单圈计数并返回连续rad。
 * @note 首样本建立位置；真实采样间位移须小于半圈，不能靠展开恢复掉电绝对多圈。
 */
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

/**
 * @brief 求测量重力方向到参考+Z的最短旋转。
 * @note 只确定倾斜初态，没有绝对Yaw观测；倒置时选+X为180°轴。
 */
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

/**
 * @brief 按单位q正向旋转源坐标向量到目标坐标。
 * @note 向量单位不变；q若代表云台刚体→INS参考，此函数即把刚体向量转到参考系。
 */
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

/**
 * @brief 按单位q共轭把目标坐标向量逆向转回源坐标。
 * @note 必须与QuaternionRotate使用相同q定义，不通过改轴名隐式转换。
 */
void QuaternionInverseRotate(const float q[4], const float input[3], float output[3])
{
    const float inverse[4] = {q[0], -q[1], -q[2], -q[3]};
    QuaternionRotate(inverse, input, output);
}

/**
 * @brief 标准ZYX弧度构造标量在前的旋转四元数。
 * @note Yaw绕Z、Pitch绕Y、Roll绕X；不同于保留的SeaSky历史度制Pitch=X/Roll=Y。
 */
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

/**
 * @brief 把单位四元数转换为标准ZYX弧度角。
 * @note 输入源/目标定义与构造一致，欧拉角存在奇异姿态，控制内部保留四元数误差。
 */
void QuaternionToEuler(const float q[4], float *yaw, float *pitch, float *roll)
{
    *yaw = atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]), 1.0f - 2.0f * (q[2] * q[2] + q[3] * q[3]));
    *pitch = asinf(ControlClamp(2.0f * (q[0] * q[2] - q[3] * q[1]), -1.0f, 1.0f));
    *roll = atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]), 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2]));
}
