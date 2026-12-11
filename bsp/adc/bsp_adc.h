#ifndef BSP_ADC_H
#define BSP_ADC_H
#include <stdint.h>

typedef struct
{
    uint16_t channel4_raw;
    uint16_t channel19_raw;
    uint32_t updated_ms;
    uint32_t error_count;
    uint8_t valid;
} BSPADCSnapshot;

/* Board ADC raw counts. Physical scaling belongs in the calibrated power profile. */
uint8_t BSPADCStart(void);
void BSPADCStop(void);
BSPADCSnapshot BSPADCRead(void);
#endif
