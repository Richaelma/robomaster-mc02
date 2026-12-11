/**
 ******************************************************************************
 * @file	 controller.h
 * @author  Wang Hongxi
 * @version V1.1.3
 * @date    2021/7/3
 * @brief PID增益、可选改进项、动态状态与串级接口。
 ******************************************************************************
 * @attention
 *
 ******************************************************************************
 * @details
 * Kp乘误差，Ki乘误差和秒，Kd乘误差变化率；不能跨不同单位的环直接复制增益。
 * Improve保留上游位定义，是否执行以PIDCalculateWithDt实际分支为准。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#ifndef _CONTROLLER_H
#define _CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

// PID 优化环节使能标志位,通过位与可以判断启用的优化环节;也可以改成位域的形式
typedef enum
{
    PID_IMPROVE_NONE = 0b00000000,                // 0000 0000
    PID_Integral_Limit = 0b00000001,              // 0000 0001
    PID_Derivative_On_Measurement = 0b00000010,   // 0000 0010
    PID_Trapezoid_Intergral = 0b00000100,         // 0000 0100
    PID_Proportional_On_Measurement = 0b00001000, // 0000 1000
    PID_OutputFilter = 0b00010000,                // 0001 0000
    PID_ChangingIntegrationRate = 0b00100000,     // 0010 0000
    PID_DerivativeFilter = 0b01000000,            // 0100 0000
    PID_ErrorHandle = 0b10000000,                 // 1000 0000
} PID_Improvement_e;

/* PID 报错类型枚举*/
typedef enum errorType_e
{
    PID_ERROR_NONE = 0x00U,
    PID_MOTOR_BLOCKED_ERROR = 0x01U
} ErrorType_e;

typedef struct
{
    uint64_t ERRORCount;
    ErrorType_e ERRORType;
} PID_ErrorHandler_t;

/* PID结构体 */
typedef struct
{
    //---------------------------------- init config block
    // config parameter
    float Kp; // 比例增益，输出单位/误差单位。
    float Ki; // 积分增益，输出单位/(误差单位·s)。
    float Kd; // 微分增益，输出单位·s/误差单位。
    float MaxOut; // 输出绝对上限，单位依所属控制环定义。
    float DeadBand;

    // improve parameter
    PID_Improvement_e Improve;
    float IntegralLimit;     // 积分限幅
    float CoefA;             // 变速积分 For Changing Integral
    float CoefB;             // 变速积分 ITerm = Err*((A-abs(err)+B)/A)  when B<|err|<A+B
    float Output_LPF_RC; // 输出低通RC秒，只有对应Improve位启用才使用。
    float Derivative_LPF_RC; // 微分低通RC秒，不是截止频率Hz。

    //-----------------------------------
    // for calculating
    float Measure;
    float Last_Measure;
    float Err;
    float Last_Err;
    float Last_ITerm;

    float Pout;
    float Iout;
    float Dout;
    float ITerm;

    float Output;
    float Last_Output;
    float Last_Dout;

    float Ref;

    uint32_t DWT_CNT;
    float dt;                 // 上次计算间隔，单位 s
    uint8_t HasHistory;       // 上次有效输入可用于微分

    PID_ErrorHandler_t ERRORHandler;
} PIDInstance;

/* 用于PID初始化的结构体*/
typedef struct // config parameter
{
    // basic parameter
    float Kp; // 比例增益，输出单位/误差单位。
    float Ki; // 积分增益，输出单位/(误差单位·s)。
    float Kd; // 微分增益，输出单位·s/误差单位。
    float MaxOut; // 输出绝对上限，单位依所属控制环定义。
    float DeadBand; // 死区

    // improve parameter
    PID_Improvement_e Improve;
    float IntegralLimit; // 积分限幅
    float CoefA;         // AB为变速积分参数,变速积分实际上就引入了积分分离
    float CoefB;         // ITerm = Err*((A-abs(err)+B)/A)  when B<|err|<A+B
    float Output_LPF_RC; // 输出低通RC秒，只有对应Improve位启用才使用。
    float Derivative_LPF_RC; // 微分低通RC秒，不是截止频率Hz。
} PID_Init_Config_s;

/**
 * @brief 初始化PID实例
 * @note 控制器由所属设备保存，初始化复制参数，不分配动态实例。
 * @param pid    PID实例指针
 * @param config PID初始化配置
 */
void PIDInit(PIDInstance *pid, const PID_Init_Config_s *config);
bool PIDConfigurationValid(const PID_Init_Config_s *config);

/** 保留参数，清空动态状态并重设计时起点。由所属控制任务调用。 */
void PIDReset(PIDInstance *pid);

/**
 * @brief 计算PID输出
 *
 * @param pid     PID实例指针
 * @param measure 反馈值
 * @param ref     设定值
 * @return float  PID计算输出
 */
float PIDCalculate(PIDInstance *pid, float measure, float ref);
/* 显式dt秒，适用于云台/温控等控制及主机模型；测量和参考须同单位。 */
float PIDCalculateWithDt(PIDInstance *pid, float measure, float ref, float dt_s);
float PIDCascadeCalculateWithDt(PIDInstance *outer, PIDInstance *inner,
                                float position, float velocity, float reference, float dt_s);

#endif