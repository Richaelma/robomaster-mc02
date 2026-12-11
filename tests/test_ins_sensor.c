/**
 * @file test_ins_sensor.c
 * @brief BMI088/INS采样失败、初始化有界和有效性回归。
 * @details
 * 由tests/run_offline_tests.py选择编译执行，合成物理参数只在fixtures/；通过不代表实车已验收。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include "ins_task.h"
#include "BMI088driver.h"
#include "BMI088Middleware.h"
#include "BMI088reg.h"
#include "QuaternionEKF.h"
#include "main.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

SPI_HandleTypeDef hspi2;
TIM_HandleTypeDef htim3 = {.Init = {.Period = 999u}};
static uint8_t registers[2][256];
static unsigned sensor, stage;
static uint8_t address;
static uint32_t time_us, interrupt_mask, heater_compare, spi_calls;
static bool reading, inject_spi_timeout, block_register_write, telemetry_valid;

uint32_t HAL_GetTick(void) { return time_us / 1000u; }
uint32_t __get_PRIMASK(void) { return interrupt_mask; }
void __disable_irq(void) { interrupt_mask = 1u; }
void __set_PRIMASK(uint32_t value) { interrupt_mask = value; }
void DWT_Delay(float seconds) { time_us += (uint32_t)(seconds * 1000000.0f); }
float DWT_GetDeltaT(uint32_t *counter)
{
    const uint32_t elapsed = time_us - *counter;
    *counter = time_us;
    return (float)elapsed / 1000000.0f;
}
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
    (void)timer;
    (void)channel;
    return HAL_OK;
}
void TestSetCompare(TIM_HandleTypeDef *timer, uint32_t channel, uint32_t compare)
{
    (void)timer;
    (void)channel;
    heater_compare = compare;
}
void VisionSetAltitude(float yaw, float pitch, float roll)
{
    telemetry_valid = isfinite(yaw) && isfinite(pitch) && isfinite(roll);
}
void HAL_GPIO_WritePin(void *port, uint16_t pin, uint32_t state)
{
    (void)pin;
    if (state == GPIO_PIN_RESET)
    {
        sensor = port == CS2_ACCEL_GPIO_Port ? 0u : 1u;
        stage = 0u;
    }
}
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *spi, uint8_t *tx, uint8_t *rx,
                                        uint16_t size, uint32_t timeout)
{
    (void)spi;
    assert(size == 1u && timeout == 2u);
    ++spi_calls;
    if (inject_spi_timeout)
        return HAL_TIMEOUT;
    *rx = 0u;
    if (stage == 0u)
    {
        reading = (*tx & 0x80u) != 0u;
        address = *tx & 0x7fu;
    }
    else if (reading)
    {
        if (sensor != 0u || stage > 1u)
            *rx = registers[sensor][address++];
    }
    else if (!block_register_write)
        registers[sensor][address++] = *tx;
    ++stage;
    return HAL_OK;
}

int main(void)
{
    registers[0][BMI088_ACC_CHIP_ID] = BMI088_ACC_CHIP_ID_VALUE;
    registers[1][BMI088_GYRO_CHIP_ID] = BMI088_GYRO_CHIP_ID_VALUE;
    const int16_t stationary_z = 5467;
    registers[0][BMI088_ACCEL_XOUT_L + 4u] = (uint8_t)stationary_z;
    registers[0][BMI088_ACCEL_XOUT_L + 5u] = (uint8_t)((uint16_t)stationary_z >> 8);
    assert(INS_Init() != NULL);
    INS_Snapshot snapshot;
    assert(!INSReadSnapshot(&snapshot, HAL_GetTick()));
    assert(snapshot.sensor_ready && !snapshot.init_error);
    time_us += 1000u;
    INS_Task();
    assert(INSReadSnapshot(&snapshot, HAL_GetTick()));
    assert(snapshot.sample_count == 1u && telemetry_valid);
    assert(!snapshot.installation_confirmed && !snapshot.bias_confirmed);
    assert(heater_compare == 0u && interrupt_mask == 0u);
    assert(fabsf(snapshot.quaternion[0] - 1.0f) < 0.001f);
    assert(!INSReadSnapshot(&snapshot, HAL_GetTick() + 11u));

    inject_spi_timeout = true;
    const uint32_t before = spi_calls;
    time_us += 1000u;
    INS_Task();
    assert(!INSReadSnapshot(&snapshot, HAL_GetTick()));
    assert(snapshot.sample_count == 1u && snapshot.rejected_samples == 1u);
    assert(snapshot.spi_errors == 1u && spi_calls == before + 1u);
    assert(!telemetry_valid && heater_compare == 0u && !BMI088.sample_valid);
    inject_spi_timeout = false;
    time_us += 1000u;
    INS_Task();
    assert(INSReadSnapshot(&snapshot, HAL_GetTick()) && snapshot.sample_count == 2u);

    memset(registers[0] + BMI088_ACCEL_XOUT_L, 0, 6u);
    time_us += 1000u;
    INS_Task();
    assert(!INSReadSnapshot(&snapshot, HAL_GetTick()));
    assert(snapshot.sample_count == 2u && !telemetry_valid);

    registers[0][BMI088_ACC_CHIP_ID] = 0u;
    assert(BMI088Init(&hspi2, 0u) == BMI088_NO_SENSOR);
    registers[0][BMI088_ACC_CHIP_ID] = BMI088_ACC_CHIP_ID_VALUE;
    block_register_write = true;
    registers[0][BMI088_ACC_CONF] = 0u;
    assert(BMI088Init(&hspi2, 0u) == BMI088_ACC_CONF_ERROR);
    free(QEKF_INS.IMU_QuaternionEKF.Storage);
    puts("INS SPI failure, bounded initialization, freshness and disabled heater passed");
    return 0;
}
