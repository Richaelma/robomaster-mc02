/**
 * @file BMI088Middleware.c
 * @brief BMI088 SPI片选、字节事务和HAL错误传播。
 * @details
 * 由BMI088寄存器驱动调用；HAL超时来自imu_config.h，错误累计供INS拒绝当前样本。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include "BMI088Middleware.h"
#include "main.h"
#include "../../config/imu_config.h"
#include <stdbool.h>

SPI_HandleTypeDef *BMI088_SPI;
volatile uint32_t BMI088_SPI_ErrorCount;
volatile HAL_StatusTypeDef BMI088_SPI_LastStatus;
static bool transaction_failed;

/**
 * @brief 开启一组寄存器访问的状态记录。
 * @note 由寄存器驱动调用；全局SPI错误计数保留累计值供INS诊断。
 */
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

/**
 * @brief 在当前片选下传输一个SPI字节并记录HAL失败。
 * @note 寄存器访问上下文调用，超时为MC02_IMU_SPI_TIMEOUT_MS；失败不伪造有效样本。
 */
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
