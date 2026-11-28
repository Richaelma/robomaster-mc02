#pragma once

#include <stdint.h>

#define USBD_STATE_CONFIGURED 3u
#define USBD_OK 0u

typedef struct
{
    void *pClassData;
    uint8_t dev_state;
} USBD_HandleTypeDef;

typedef struct
{
    uint32_t TxState;
} USBD_CDC_HandleTypeDef;

uint8_t CDC_Transmit_HS(uint8_t *buffer, uint16_t length);
