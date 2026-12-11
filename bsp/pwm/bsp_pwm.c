#include "bsp_pwm.h"
#include "stdlib.h"
#include "memory.h"
#include <math.h>

// 配合中断以及初始化
static uint8_t idx;
static PWMInstance pool[PWM_DEVICE_CNT];
static PWMInstance *pwm_instance[PWM_DEVICE_CNT] = {NULL}; // 所有的pwm instance保存于此,用于callback时判断中断来源
static uint32_t PWMSelectTclk(TIM_HandleTypeDef *htim );
/**
 * @brief pwm dma传输完成回调函数
 *
 * @param htim 发生中断的定时器句柄
 */
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
    for (uint8_t i = 0; i < idx; i++)
    { // 来自同一个定时器的中断且通道相同
        if (pwm_instance[i]->htim == htim && htim->Channel == (1u << (pwm_instance[i]->channel / 4u)))
        {
            if (pwm_instance[i]->callback) // 如果有回调函数
                pwm_instance[i]->callback(pwm_instance[i]);
            return; // 一次只能有一个通道的中断,所以直接返回
        }
    }
}

PWMInstance *PWMRegister(PWM_Init_Config_s *config)
{
    if (idx >= PWM_DEVICE_CNT)
        return NULL;
    for (unsigned i = 0; i < idx; ++i)
        if (pwm_instance[i]->htim == config->htim && pwm_instance[i]->channel == config->channel)
            return NULL;
    __HAL_TIM_SetCompare(config->htim, config->channel, 0);
    if (!isfinite(config->period) || config->period <= 0.0f ||
        !isfinite(config->dutyratio) || config->dutyratio < 0.0f || config->dutyratio > 1.0f)
        return NULL;
    PWMInstance *pwm = &pool[idx];
    memset(pwm, 0, sizeof(*pwm));
    pwm->htim = config->htim;
    pwm->channel = config->channel;
    pwm->period = config->period;
    pwm->dutyratio = config->dutyratio;
    pwm->callback = config->callback;
    pwm->id = config->id;
    pwm->tclk = PWMSelectTclk(pwm->htim);
    // 启动PWM
    PWMSetPeriod(pwm, pwm->period);
    if (pwm->error_count)
        return NULL;
    PWMSetDutyRatio(pwm, pwm->dutyratio);
    if (HAL_TIM_PWM_Start(pwm->htim, pwm->channel) != HAL_OK)
    {
        __HAL_TIM_SetCompare(pwm->htim, pwm->channel, 0);
        return NULL;
    }
    pwm_instance[idx++] = pwm;
    return pwm;
}

/* 只是对HAL的函数进行了形式上的封装 */
void PWMStart(PWMInstance *pwm)
{
    if (HAL_TIM_PWM_Start(pwm->htim, pwm->channel) != HAL_OK)
        ++pwm->error_count;
}

/* 只是对HAL的函数进行了形式上的封装 */
void PWMStop(PWMInstance *pwm)
{
    if (HAL_TIM_PWM_Stop(pwm->htim, pwm->channel) != HAL_OK)
        ++pwm->error_count;
}

/*
 * @brief 设置pwm周期
 *
 * @param pwm pwm实例
 * @param period 周期 单位 s
 */
void PWMSetPeriod(PWMInstance *pwm, float period)
{
    float ticks = period * (pwm->tclk / (pwm->htim->Init.Prescaler + 1u));
    uint32_t max_count = IS_TIM_32B_COUNTER_INSTANCE(pwm->htim->Instance) ? UINT32_MAX : UINT16_MAX;
    if (!isfinite(ticks) || ticks < 1.0f || (double)ticks > (double)max_count)
    {
        ++pwm->error_count;
        return;
    }
    pwm->period = period;
    __HAL_TIM_SetAutoreload(pwm->htim, (uint32_t)ticks - 1u);
    PWMSetDutyRatio(pwm, pwm->dutyratio);
}
/*
    * @brief 设置pwm占空比
    *
    * @param pwm pwm实例
    * @param dutyratio 占空比 0~1
*/
void PWMSetDutyRatio(PWMInstance *pwm, float dutyratio)
{
    if (!isfinite(dutyratio) || dutyratio < 0.0f || dutyratio > 1.0f)
    {
        ++pwm->error_count;
        return;
    }
    pwm->dutyratio = dutyratio;
    __HAL_TIM_SetCompare(pwm->htim, pwm->channel, dutyratio * (pwm->htim->Instance->ARR + 1u));
}

/* 只是对HAL的函数进行了形式上的封装 */
void PWMStartDMA(PWMInstance *pwm, uint32_t *pData, uint32_t Size)
{
    if (HAL_TIM_PWM_Start_DMA(pwm->htim, pwm->channel, pData, Size) != HAL_OK)
        ++pwm->error_count;
}

// 设置pwm对应定时器时钟源频率
static uint32_t PWMSelectTclk(TIM_HandleTypeDef *htim)
{
    uintptr_t tclk_temp = ((uintptr_t)((htim)->Instance));

    // 判断是否为 APB1 定时器 (TIM2~TIM7, TIM12~TIM14)
    if ((tclk_temp >= (APB1PERIPH_BASE + 0x0000UL)) &&
        (tclk_temp <= (APB1PERIPH_BASE + 0x83FFUL))) // 根据芯片参考手册调整范围
    {
        return (HAL_RCC_GetPCLK1Freq() * ((RCC->D2CFGR & RCC_D2CFGR_D2PPRE1) == 0 ? 1 : 2));
    }
    // 判断是否为 APB2 定时器 (TIM1, TIM8)
    else if ((tclk_temp >= (APB2PERIPH_BASE + 0x0000UL)) &&
             (tclk_temp <= (APB2PERIPH_BASE + 0x03FFUL))) // 根据芯片参考手册调整范围
    {
        return (HAL_RCC_GetPCLK2Freq() * ((RCC->D2CFGR & RCC_D2CFGR_D2PPRE2) == 0 ? 1 : 2));
    }
    return 0;
}
