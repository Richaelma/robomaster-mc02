#include "bsp_adc.h"
#include "adc.h"

/* Two halves keep the CPU away from the half currently written by DMA. */
static uint16_t dma_samples[128] __attribute__((aligned(32)));
static volatile BSPADCSnapshot snapshot;

uint8_t BSPADCStart(void)
{
    snapshot.valid = 0;
    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) != HAL_OK ||
        HAL_ADC_Start_DMA(&hadc1, (uint32_t *)dma_samples, 128) != HAL_OK)
    {
        ++snapshot.error_count;
        return 0;
    }
    return 1;
}

void BSPADCStop(void)
{
    HAL_ADC_Stop_DMA(&hadc1);
    snapshot.valid = 0;
}

static void Update(unsigned offset)
{
    uint32_t channel4 = 0, channel19 = 0;
    for (unsigned i = offset; i < offset + 64u; i += 2u)
    {
        channel4 += dma_samples[i];
        channel19 += dma_samples[i + 1u];
    }
    snapshot.channel4_raw = channel4 / 32u;
    snapshot.channel19_raw = channel19 / 32u;
    snapshot.updated_ms = HAL_GetTick();
    snapshot.valid = 1;
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *adc)
{
    if (adc == &hadc1)
        Update(0);
}
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *adc)
{
    if (adc == &hadc1)
        Update(64);
}
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *adc)
{
    if (adc == &hadc1)
    {
        ++snapshot.error_count;
        snapshot.valid = 0;
    }
}
BSPADCSnapshot BSPADCRead(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    BSPADCSnapshot result = snapshot;
    __set_PRIMASK(mask);
    if ((uint32_t)(HAL_GetTick() - result.updated_ms) > 100u)
        result.valid = 0;
    return result;
}
