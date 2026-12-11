/**
 ******************************************************************************
 * @file	bsp_dwt.c
 * @author  Wang Hongxi
 * @author modified by Neo with annotation
 * @version V1.1.0
 * @date    2022/3/8
 * @brief
 */

#include "bsp_dwt.h"
#include "cmsis_os.h"

static DWT_Time_t SysTime;
static uint32_t CPU_FREQ_Hz, CPU_FREQ_Hz_ms, CPU_FREQ_Hz_us;
static uint32_t last_count;
static uint64_t elapsed_cycles;

/* Call at least once per CYCCNT wrap (about 8.95 s at 480 MHz). */
static uint64_t ReadCycles(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t now = DWT->CYCCNT;
    elapsed_cycles += (uint32_t)(now - last_count);
    last_count = now;
    uint64_t result = elapsed_cycles;
    __set_PRIMASK(mask);
    return result;
}

void DWT_Init(uint32_t CPU_Freq_mHz)
{
    /* 使能DWT外设 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    /* DWT CYCCNT寄存器计数清0 */
    DWT->CYCCNT = (uint32_t)0u;

    /* 使能Cortex-M DWT CYCCNT寄存器 */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    CPU_FREQ_Hz = CPU_Freq_mHz * 1000000;
    CPU_FREQ_Hz_ms = CPU_FREQ_Hz / 1000;
    CPU_FREQ_Hz_us = CPU_FREQ_Hz / 1000000;
    last_count = 0;
    elapsed_cycles = 0;
}

float DWT_GetDeltaT(uint32_t *cnt_last)
{
    volatile uint32_t cnt_now = DWT->CYCCNT;
    float dt = ((uint32_t)(cnt_now - *cnt_last)) / ((float)(CPU_FREQ_Hz));
    *cnt_last = cnt_now;

    (void)ReadCycles();

    return dt;
}

double DWT_GetDeltaT64(uint32_t *cnt_last)
{
    volatile uint32_t cnt_now = DWT->CYCCNT;
    double dt = ((uint32_t)(cnt_now - *cnt_last)) / ((double)(CPU_FREQ_Hz));
    *cnt_last = cnt_now;

    (void)ReadCycles();

    return dt;
}

void DWT_SysTimeUpdate(void)
{
    uint64_t microseconds = DWT_GetTimeline_us();
    SysTime.s = microseconds / 1000000u;
    SysTime.ms = (microseconds / 1000u) % 1000u;
    SysTime.us = microseconds % 1000u;
}

float DWT_GetTimeline_s(void)
{
    return (float)((double)ReadCycles() / CPU_FREQ_Hz);
}

float DWT_GetTimeline_ms(void)
{
    return (float)((double)ReadCycles() / CPU_FREQ_Hz_ms);
}

uint64_t DWT_GetTimeline_us(void)
{
    return ReadCycles() / CPU_FREQ_Hz_us;
}

void DWT_Delay(float Delay)
{
    uint32_t tickstart = DWT->CYCCNT;
    float wait = Delay;

    while ((DWT->CYCCNT - tickstart) < wait * (float)CPU_FREQ_Hz)
        ;
}
