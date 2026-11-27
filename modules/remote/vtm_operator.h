#ifndef VTM_OPERATOR_H
#define VTM_OPERATOR_H

#include <stdbool.h>
#include <stdint.h>
#include "main.h"

typedef enum
{
    VTM_OPERATOR_MODE_C = 0,
    VTM_OPERATOR_MODE_N = 1,
    VTM_OPERATOR_MODE_S = 2,
} VtmOperatorMode_e;

enum
{
    VTM_OPERATOR_KEY_W = 1u << 0,
    VTM_OPERATOR_KEY_S = 1u << 1,
    VTM_OPERATOR_KEY_A = 1u << 2,
    VTM_OPERATOR_KEY_D = 1u << 3,
    VTM_OPERATOR_KEY_Q = 1u << 6,
    VTM_OPERATOR_KEY_E = 1u << 7,
};

typedef struct
{
    VtmOperatorMode_e mode;
    bool paused;
    bool sticks_neutral;
    uint8_t motion_keys;
    uint32_t epoch;
} VtmOperatorSample_s;

/* Reserve one UART for VT03/VT13 operator input. The MC02 profile uses USART10. */
bool VtmOperatorInit(UART_HandleTypeDef *handle);

/* Read the latest valid sample atomically. An unavailable sample has only epoch set.
 * A changed epoch invalidates any previously observed arming transition. */
bool VtmOperatorRead(VtmOperatorSample_s *sample);

#endif
