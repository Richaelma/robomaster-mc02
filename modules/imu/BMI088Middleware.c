#include "BMI088Middleware.h"
#include "main.h"
#include "../../config/imu_config.h"
#include <stdbool.h>

SPI_HandleTypeDef *BMI088_SPI;
volatile uint32_t BMI088_SPI_ErrorCount;
volatile HAL_StatusTypeDef BMI088_SPI_LastStatus;
static bool transaction_failed;

void BMI088_BeginTransaction(void)
{
    transaction_failed = false;
}

void BMI088_ACCEL_NS_L(void)
{
    HAL_GPIO_WritePin(CS2_ACCEL_GPIO_Port, CS2_ACCEL_Pin, GPIO_PIN_RESET);
}
void BMI088_ACCEL_NS_H(void)
{
    HAL_GPIO_WritePin(CS2_ACCEL_GPIO_Port, CS2_ACCEL_Pin, GPIO_PIN_SET);
}

void BMI088_GYRO_NS_L(void)
{
    HAL_GPIO_WritePin(CS2_GYRO_GPIO_Port, CS2_GYRO_Pin, GPIO_PIN_RESET);
}
void BMI088_GYRO_NS_H(void)
{
    HAL_GPIO_WritePin(CS2_GYRO_GPIO_Port, CS2_GYRO_Pin, GPIO_PIN_SET);
}

uint8_t BMI088_read_write_byte(uint8_t txdata)
{
    uint8_t rx_data = 0;
    if (transaction_failed)
        return 0;
    BMI088_SPI_LastStatus = HAL_SPI_TransmitReceive(BMI088_SPI, &txdata, &rx_data, 1, MC02_IMU_SPI_TIMEOUT_MS);
    if (BMI088_SPI_LastStatus != HAL_OK)
    {
        ++BMI088_SPI_ErrorCount;
        transaction_failed = true;
    }
    return rx_data;
}
