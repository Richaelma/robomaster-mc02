/**
 * @file test_bsp_pwm.c
 * @brief PWM参数及HAL启动失败处理的主机回归。
 * @details
 * 由tests/run_offline_tests.py选择编译执行，合成物理参数只在fixtures/；通过不代表实车已验收。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include <assert.h>
#include <stdio.h>
#include "bsp_pwm.h"

TIM_TypeDef test_timer;
RCC_TypeDef test_rcc = {.D2CFGR = RCC_D2CFGR_D2PPRE1};
static unsigned starts;
static uint8_t fail_start;
uint32_t HAL_RCC_GetPCLK1Freq(void) { return 120000000; }
uint32_t HAL_RCC_GetPCLK2Freq(void) { return 120000000; }
int HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{ (void)timer; (void)channel; ++starts; return fail_start ? HAL_ERROR : HAL_OK; }
int HAL_TIM_PWM_Stop(TIM_HandleTypeDef *timer, uint32_t channel)
{ (void)timer; (void)channel; return HAL_OK; }
int HAL_TIM_PWM_Start_DMA(TIM_HandleTypeDef *timer, uint32_t channel, uint32_t *data, uint32_t size)
{ (void)timer; (void)channel; (void)data; (void)size; return HAL_OK; }

int main(void)
{
    TIM_HandleTypeDef timer = {.Instance = &test_timer, .Init.Prescaler = 239};
    PWM_Init_Config_s config = {.htim = &timer, .channel = 0, .period = 0.5f, .dutyratio = 0.25f};
    test_timer.CCR[0] = 900;
    assert(!PWMRegister(&config) && starts == 0 && test_timer.CCR[0] == 0);
    config.period = 0.001f;
    PWMInstance *pwm = PWMRegister(&config);
    assert(pwm && starts == 1 && test_timer.ARR == 999 && test_timer.CCR[0] == 250);
    PWMSetPeriod(pwm, 0.002f);
    assert(test_timer.ARR == 1999 && test_timer.CCR[0] == 500);
    assert(!PWMRegister(&config) && test_timer.CCR[0] == 500);
    config.channel = 4;
    fail_start = 1;
    assert(!PWMRegister(&config) && test_timer.CCR[1] == 0);
    puts("PWM rejects out-of-range startup and HAL failure, preserves duty during period changes");
    return 0;
}
