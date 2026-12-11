/* YueLu SPI service, MC02 adaptation. Transfers never wait for another client. */
#include "bsp_spi.h"
#include <stddef.h>

static SPIInstance instances[SPI_DEVICE_CNT * MX_SPI_BUS_SLAVE_CNT];
static uint8_t instance_count;
static SPIInstance *active[SPI_DEVICE_CNT];
uint8_t SPIDeviceOnGoing[SPI_DEVICE_CNT] = {1, 1};

static unsigned BusIndex(SPI_HandleTypeDef *spi)
{
    return spi->Instance == SPI1 ? 0u : 1u;
}

static uint8_t ModeAvailable(SPI_HandleTypeDef *spi, SPI_TXRX_MODE_e mode)
{
    if (mode == SPI_BLOCK_MODE)
        return 1;
    if (mode > SPI_DMA_MODE || !NVIC_GetEnableIRQ(spi->Instance == SPI1 ? SPI1_IRQn : SPI2_IRQn))
        return 0;
    return mode == SPI_IT_MODE || (spi->hdmarx && spi->hdmatx);
}

SPIInstance *SPIRegister(SPI_Init_Config_s *conf)
{
    if (instance_count >= SPI_DEVICE_CNT * MX_SPI_BUS_SLAVE_CNT ||
        (conf->spi_handle->Instance != SPI1 && conf->spi_handle->Instance != SPI2) ||
        !ModeAvailable(conf->spi_handle, conf->spi_work_mode))
        return NULL;
    for (unsigned i = 0; i < instance_count; ++i)
        if (instances[i].GPIOx == conf->GPIOx && instances[i].cs_pin == conf->cs_pin)
            return NULL;
    SPIInstance *instance = &instances[instance_count++];
    instance->spi_handle = conf->spi_handle;
    instance->GPIOx = conf->GPIOx;
    instance->cs_pin = conf->cs_pin;
    instance->spi_work_mode = conf->spi_work_mode;
    instance->callback = conf->callback;
    instance->id = conf->id;
    instance->cs_pin_state = &SPIDeviceOnGoing[BusIndex(instance->spi_handle)];
    instance->CS_State = GPIO_PIN_SET;
    HAL_GPIO_WritePin(instance->GPIOx, instance->cs_pin, GPIO_PIN_SET);
    return instance;
}

static void Finish(SPIInstance *instance)
{
    HAL_GPIO_WritePin(instance->GPIOx, instance->cs_pin, GPIO_PIN_SET);
    instance->CS_State = GPIO_PIN_SET;
    *instance->cs_pin_state = 1;
    active[BusIndex(instance->spi_handle)] = NULL;
}

static uint8_t Begin(SPIInstance *instance)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    unsigned bus = BusIndex(instance->spi_handle);
    if (active[bus] || HAL_SPI_GetState(instance->spi_handle) != HAL_SPI_STATE_READY)
    {
        __set_PRIMASK(mask);
        instance->last_status = HAL_BUSY;
        ++instance->error_count;
        return 0;
    }
    active[bus] = instance;
    instance->CS_State = GPIO_PIN_RESET;
    *instance->cs_pin_state = 0;
    HAL_GPIO_WritePin(instance->GPIOx, instance->cs_pin, GPIO_PIN_RESET);
    __set_PRIMASK(mask);
    return 1;
}

static void Submitted(SPIInstance *instance, HAL_StatusTypeDef status)
{
    instance->last_status = status;
    if (status != HAL_OK)
        ++instance->error_count;
    if (status != HAL_OK || instance->spi_work_mode == SPI_BLOCK_MODE)
        Finish(instance);
}

void SPITransmit(SPIInstance *instance, uint8_t *data, uint8_t len)
{
    if (!Begin(instance))
        return;
    HAL_StatusTypeDef status = HAL_ERROR;
    switch (instance->spi_work_mode)
    {
    case SPI_DMA_MODE: status = HAL_SPI_Transmit_DMA(instance->spi_handle, data, len); break;
    case SPI_IT_MODE: status = HAL_SPI_Transmit_IT(instance->spi_handle, data, len); break;
    case SPI_BLOCK_MODE: status = HAL_SPI_Transmit(instance->spi_handle, data, len, 10); break;
    }
    Submitted(instance, status);
}

void SPIRecv(SPIInstance *instance, uint8_t *data, uint8_t len)
{
    if (!Begin(instance))
        return;
    instance->rx_buffer = data;
    instance->rx_size = len;
    HAL_StatusTypeDef status = HAL_ERROR;
    switch (instance->spi_work_mode)
    {
    case SPI_DMA_MODE: status = HAL_SPI_Receive_DMA(instance->spi_handle, data, len); break;
    case SPI_IT_MODE: status = HAL_SPI_Receive_IT(instance->spi_handle, data, len); break;
    case SPI_BLOCK_MODE: status = HAL_SPI_Receive(instance->spi_handle, data, len, 10); break;
    }
    Submitted(instance, status);
}

void SPITransRecv(SPIInstance *instance, uint8_t *rx, uint8_t *tx, uint8_t len)
{
    if (!Begin(instance))
        return;
    instance->rx_buffer = rx;
    instance->rx_size = len;
    HAL_StatusTypeDef status = HAL_ERROR;
    switch (instance->spi_work_mode)
    {
    case SPI_DMA_MODE: status = HAL_SPI_TransmitReceive_DMA(instance->spi_handle, tx, rx, len); break;
    case SPI_IT_MODE: status = HAL_SPI_TransmitReceive_IT(instance->spi_handle, tx, rx, len); break;
    case SPI_BLOCK_MODE: status = HAL_SPI_TransmitReceive(instance->spi_handle, tx, rx, len, 10); break;
    }
    Submitted(instance, status);
}

void SPISetMode(SPIInstance *instance, SPI_TXRX_MODE_e mode)
{
    if (ModeAvailable(instance->spi_handle, mode) && active[BusIndex(instance->spi_handle)] != instance)
        instance->spi_work_mode = mode;
    else
    {
        instance->last_status = HAL_ERROR;
        ++instance->error_count;
    }
}

void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef *spi)
{
    SPIInstance *instance = active[BusIndex(spi)];
    if (instance)
    {
        Finish(instance);
        if (instance->callback)
            instance->callback(instance);
    }
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *spi) { HAL_SPI_RxCpltCallback(spi); }
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *spi) { HAL_SPI_RxCpltCallback(spi); }
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *spi)
{
    SPIInstance *instance = active[BusIndex(spi)];
    if (instance)
    {
        instance->last_status = HAL_ERROR;
        ++instance->error_count;
        Finish(instance);
    }
}
