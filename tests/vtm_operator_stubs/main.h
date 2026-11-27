#ifndef TEST_VTM_MAIN_H
#define TEST_VTM_MAIN_H

#include <stdint.h>

#define UNUSED(value) ((void)(value))

typedef struct
{
    uint8_t placeholder;
} UART_HandleTypeDef;

uint32_t HAL_GetTick(void);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t mask);

#endif
