/**
 * @file controller.c
 * @author wanghongxi
 * @author modified by neozng
 * @brief  保留原作者的PID控制器及本工程周期/数值适配。
 * @version beta
 * @date 2022-11-01
 *
 * @copyrightCopyright (c) 2022 HNU YueLu EC all rights reserved
 * @details
 * PID实例由控制任务拥有；Measure/Ref同单位，输出与MaxOut/IntegralLimit同单位，dt为秒。
 * P630速度环输出电流计数、云台外环输出rad/s、内环输出输出轴N·m、温控输出compare。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include "controller.h"
#include <stddef.h>
#include "bsp_dwt.h"

_Static_assert(offsetof(PIDInstance, Measure) == sizeof(PID_Init_Config_s),
               "PID configuration must match the instance prefix");

/* ----------------------------下面是pid优化环节的实现---------------------------- */

// 梯形积分
static void f_Trapezoid_Intergral(PIDInstance *pid)
{
    // 计算梯形的面积,(上底+下底)*高/2
    pid->ITerm = pid->Ki * ((pid->Err + pid->Last_Err) / 2) * pid->dt;
}

// 变速积分(误差小时积分作用更强)
static void f_Changing_Integration_Rate(PIDInstance *pid)
{
    if (pid->Err * pid->Iout > 0)
    {
        // 积分呈累积趋势
        const float magnitude = fabsf(pid->Err);
        if (magnitude <= pid->CoefB)
            return; // Full integral
        if (magnitude <= (pid->CoefA + pid->CoefB))
            pid->ITerm *= (pid->CoefA - magnitude + pid->CoefB) / pid->CoefA;
        else // 最大阈值,不使用积分
            pid->ITerm = 0;
    }
}

static void f_Integral_Limit(PIDInstance *pid)
{
    const float limit = isfinite(pid->IntegralLimit) ? fmaxf(0.0f, pid->IntegralLimit) : 0.0f;
    const float integral = fminf(fmaxf(pid->Iout, -limit), limit);
    float next_integral = fminf(fmaxf(integral + pid->ITerm, -limit), limit);
    const float pd = pid->Pout + pid->Dout;

    // 积分可以到达饱和边界或向内退回；饱和时不再向外累积。
    if (next_integral > integral)
        next_integral = fminf(next_integral, fmaxf(integral, pid->MaxOut - pd));
    else if (next_integral < integral)
        next_integral = fmaxf(next_integral, fminf(integral, -pid->MaxOut - pd));
    pid->Iout = integral;
    pid->ITerm = next_integral - integral;
}

// 微分先行(仅使用反馈值而不计参考输入的微分)
static void f_Derivative_On_Measurement(PIDInstance *pid)
{
    pid->Dout = pid->Kd * (pid->Last_Measure - pid->Measure) / pid->dt;
}

// 微分滤波(采集微分时,滤除高频噪声)
static void f_Derivative_Filter(PIDInstance *pid)
{
    const float alpha = pid->dt / (pid->Derivative_LPF_RC + pid->dt);
    pid->Dout = alpha * pid->Dout + (1.0f - alpha) * pid->Last_Dout;
}

// 输出滤波
static void f_Output_Filter(PIDInstance *pid)
{
    const float alpha = pid->dt / (pid->Output_LPF_RC + pid->dt);
    pid->Output = alpha * pid->Output + (1.0f - alpha) * pid->Last_Output;
}

// 输出限幅
static void f_Output_Limit(PIDInstance *pid)
{
    if (pid->Output > pid->MaxOut)
    {
        pid->Output = pid->MaxOut;
    }
    if (pid->Output < -(pid->MaxOut))
    {
        pid->Output = -(pid->MaxOut);
    }
}

// 电机堵转检测
static void f_PID_ErrorHandle(PIDInstance *pid)
{
    /*Motor Blocked Handle*/
    if (fabsf(pid->Output) < pid->MaxOut * 0.001f || fabsf(pid->Ref) < 0.0001f)
        return;

    if ((fabsf(pid->Ref - pid->Measure) / fabsf(pid->Ref)) > 0.95f)
    {
        // Motor blocked counting
        pid->ERRORHandler.ERRORCount++;
    }
    else
    {
        pid->ERRORHandler.ERRORCount = 0;
    }

    if (pid->ERRORHandler.ERRORCount > 500)
    {
        // Motor blocked over 1000times
        pid->ERRORHandler.ERRORType = PID_MOTOR_BLOCKED_ERROR;
    }
}

/* ---------------------------下面是PID的外部算法接口--------------------------- */

/**
 * @brief 初始化PID,设置参数和启用的优化环节,将其他数据置零
 *
 * @param pid    PID实例
 * @param config PID初始化设置
 */
bool PIDConfigurationValid(const PID_Init_Config_s *config)
{
    return isfinite(config->Kp) && isfinite(config->Ki) && isfinite(config->Kd) &&
        isfinite(config->MaxOut) && config->MaxOut >= 0.0f &&
        isfinite(config->DeadBand) && config->DeadBand >= 0.0f &&
        isfinite(config->IntegralLimit) && config->IntegralLimit >= 0.0f &&
        isfinite(config->CoefA) && isfinite(config->CoefB) && config->CoefB >= 0.0f &&
        (!(config->Improve & PID_ChangingIntegrationRate) || config->CoefA > 0.0f) &&
        isfinite(config->Output_LPF_RC) && config->Output_LPF_RC >= 0.0f &&
        isfinite(config->Derivative_LPF_RC) && config->Derivative_LPF_RC >= 0.0f;
}

/**
 * @brief 校验并复制PID参数，清动态历史和计时起点。
 * @note 由所属设备初始化调用；不分配实例，不设置任何机械参数。
 */
void PIDInit(PIDInstance *pid, const PID_Init_Config_s *config)
{
    if (PIDConfigurationValid(config))
        memcpy(pid, config, sizeof(PID_Init_Config_s));
    else
        memset(pid, 0, sizeof(PID_Init_Config_s));
    PIDReset(pid);
}

/**
 * @brief 保留增益，清积分/微分历史和DWT起点。
 * @note 控制任务在停止或模式切换时调用，避免重启沿用旧积分；不改变输出授权。
 */
void PIDReset(PIDInstance *pid)
{
    const size_t offset = offsetof(PIDInstance, Measure);
    memset((unsigned char *)pid + offset, 0, sizeof(*pid) - offset);
    (void)DWT_GetDeltaT(&pid->DWT_CNT);
}

/**
 * @brief          用DWT实测秒间隔计算一次PID输出。
 * @param[in]      PID结构体
 * @param[in]      测量值
 * @param[in]      期望值
 * @retval         控制输出，单位由所属闭环定义
 * @note P630速度环等使用；Measure/Ref同单位，返回值单位由增益、MaxOut所定义。
 */
float PIDCalculate(PIDInstance *pid, float measure, float ref)
{
    return PIDCalculateWithDt(pid, measure, ref, DWT_GetDeltaT(&pid->DWT_CNT));
}

/**
 * @brief 以显式dt秒执行位置式PID与已选择的改进分支。
 * @note Ki累加误差×dt，Kd按秒求变化率；零dt跳过积分增加/微分，非法数值清历史返回0。
 * 实例由单个控制任务拥有；MaxOut与IntegralLimit都为输出单位，不能直接复制其他物理环的增益。
 */
float PIDCalculateWithDt(PIDInstance *pid, float measure, float ref, float elapsed)
{
    // 堵转检测
    if (pid->Improve & PID_ErrorHandle)
        f_PID_ErrorHandle(pid);

    pid->dt = isfinite(elapsed) && elapsed > 0.0f ? elapsed : 0.0f;

    pid->Measure = measure;
    pid->Ref = ref;
    pid->Err = pid->Ref - pid->Measure;
    if (!isfinite(pid->Err) || !isfinite(pid->MaxOut) || pid->MaxOut < 0.0f)
    {
        PIDReset(pid);
        return 0.0f;
    }

    pid->ITerm = 0.0f;
    pid->Dout = 0.0f;
    if (fabsf(pid->Err) > pid->DeadBand)
    {
        pid->Pout = pid->Kp * pid->Err;
        // 没有经过有效时间时只使用 P 和已累积的 I。
        if (pid->dt > 0.0f)
        {
            pid->ITerm = pid->Ki * pid->Err * pid->dt;
            if ((pid->Improve & PID_Trapezoid_Intergral) && pid->HasHistory)
                f_Trapezoid_Intergral(pid);
            if (pid->Improve & PID_ChangingIntegrationRate)
                f_Changing_Integration_Rate(pid);

            // 首个有效样本建立历史，重启时不从零测量值求微分。
            if (pid->HasHistory && pid->Kd != 0.0f)
            {
                if (pid->Improve & PID_Derivative_On_Measurement)
                    f_Derivative_On_Measurement(pid);
                else
                    pid->Dout = pid->Kd * (pid->Err - pid->Last_Err) / pid->dt;
                if ((pid->Improve & PID_DerivativeFilter) &&
                    isfinite(pid->Derivative_LPF_RC) && pid->Derivative_LPF_RC > 0.0f)
                    f_Derivative_Filter(pid);
            }
        }

        if (!isfinite(pid->Pout) || !isfinite(pid->ITerm) || !isfinite(pid->Dout))
        {
            PIDReset(pid);
            return 0.0f;
        }
        if (pid->Improve & PID_Integral_Limit)
            f_Integral_Limit(pid);

        pid->Iout += pid->ITerm;
        pid->Output = pid->Pout + pid->Iout + pid->Dout;
        if (!isfinite(pid->Iout) || !isfinite(pid->Output))
        {
            PIDReset(pid);
            return 0.0f;
        }

        if ((pid->Improve & PID_OutputFilter) && pid->dt > 0.0f &&
            isfinite(pid->Output_LPF_RC) && pid->Output_LPF_RC > 0.0f)
            f_Output_Filter(pid);
        f_Output_Limit(pid);
    }
    else // 死区抑制本次输出，保留积分累计值。
    {
        pid->Pout = 0.0f;
        pid->Output = 0.0f;
    }

    // 保存当前数据,用于下次计算
    pid->Last_Measure = pid->Measure;
    pid->Last_Output = pid->Output;
    pid->Last_Dout = pid->Dout;
    pid->Last_Err = pid->Err;
    pid->Last_ITerm = pid->ITerm;
    pid->HasHistory = 1U;

    return pid->Output;
}
/**
 * @brief 外环位置误差生成速度参考，再由内环生成控制量。
 * @note 显式dt秒；外环输出单位必须与内环测量单位一致，各环独立限幅。
 */
float PIDCascadeCalculateWithDt(PIDInstance *outer, PIDInstance *inner,
                                float position, float velocity, float reference, float dt_s)
{
    const float velocity_reference = PIDCalculateWithDt(outer, position, reference, dt_s);
    if (!outer->HasHistory)
    {
        PIDReset(inner);
        return 0.0f;
    }
    return PIDCalculateWithDt(inner, velocity, velocity_reference, dt_s);
}
