/**
 * @file BMI088driver.c
 * @brief 保留的BMI088寄存器驱动，输出SI样本与采样状态。
 * @details
 * SPI2由INS初始化绑定；加速度m/s²、角速度rad/s，配置零偏先在传感器坐标扣除。
 * 启动有界检查寄存器，不自动在线标定；静态标定必须显式调用，量程/寄存器依据Bosch手册。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include "BMI088driver.h"
#include "BMI088reg.h"
#include "BMI088Middleware.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include <math.h>
#include <string.h>
#include "../../config/imu_config.h"



float BMI088_ACCEL_SEN = BMI088_ACCEL_6G_SEN;
float BMI088_GYRO_SEN = BMI088_GYRO_2000_SEN;

static uint8_t res = 0;
static uint8_t write_reg_num = 0;
static uint8_t error = BMI088_NO_ERROR;


IMU_Data_t BMI088;

#if defined(BMI088_USE_SPI)

#define BMI088_accel_write_single_reg(reg, data) \
    {                                            \
        BMI088_ACCEL_NS_L();                     \
        BMI088_write_single_reg((reg), (data));  \
        BMI088_ACCEL_NS_H();                     \
    }
#define BMI088_accel_read_single_reg(reg, data) \
    {                                           \
        BMI088_ACCEL_NS_L();                    \
        BMI088_read_write_byte((reg) | 0x80);   \
        BMI088_read_write_byte(0x55);           \
        (data) = BMI088_read_write_byte(0x55);  \
        BMI088_ACCEL_NS_H();                    \
    }
#define BMI088_accel_read_muli_reg(reg, data, len) \
    {                                              \
        BMI088_ACCEL_NS_L();                       \
        BMI088_read_write_byte((reg) | 0x80);      \
        BMI088_read_muli_reg(reg, data, len);      \
        BMI088_ACCEL_NS_H();                       \
    }

#define BMI088_gyro_write_single_reg(reg, data) \
    {                                           \
        BMI088_GYRO_NS_L();                     \
        BMI088_write_single_reg((reg), (data)); \
        BMI088_GYRO_NS_H();                     \
    }
#define BMI088_gyro_read_single_reg(reg, data)  \
    {                                           \
        BMI088_GYRO_NS_L();                     \
        BMI088_read_single_reg((reg), &(data)); \
        BMI088_GYRO_NS_H();                     \
    }
#define BMI088_gyro_read_muli_reg(reg, data, len)   \
    {                                               \
        BMI088_GYRO_NS_L();                         \
        BMI088_read_muli_reg((reg), (data), (len)); \
        BMI088_GYRO_NS_H();                         \
    }

static void BMI088_write_single_reg(uint8_t reg, uint8_t data);
static void BMI088_read_single_reg(uint8_t reg, uint8_t *return_data);
static void BMI088_read_muli_reg(uint8_t reg, uint8_t *buf, uint8_t len);

#elif defined(BMI088_USE_IIC)
#endif

static uint8_t BMI088_Accel_Init_Table[BMI088_WRITE_ACCEL_REG_NUM][3] =
    {
        {BMI088_ACC_PWR_CTRL, BMI088_ACC_ENABLE_ACC_ON, BMI088_ACC_PWR_CTRL_ERROR},
        {BMI088_ACC_PWR_CONF, BMI088_ACC_PWR_ACTIVE_MODE, BMI088_ACC_PWR_CONF_ERROR},
        {BMI088_ACC_CONF, BMI088_ACC_NORMAL | BMI088_ACC_800_HZ | BMI088_ACC_CONF_MUST_Set, BMI088_ACC_CONF_ERROR},
        {BMI088_ACC_RANGE, BMI088_ACC_RANGE_6G, BMI088_ACC_RANGE_ERROR},
        {BMI088_INT1_IO_CTRL, BMI088_ACC_INT1_IO_ENABLE | BMI088_ACC_INT1_GPIO_PP | BMI088_ACC_INT1_GPIO_LOW, BMI088_INT1_IO_CTRL_ERROR},
        {BMI088_INT_MAP_DATA, BMI088_ACC_INT1_DRDY_INTERRUPT, BMI088_INT_MAP_DATA_ERROR}

};

static uint8_t BMI088_Gyro_Init_Table[BMI088_WRITE_GYRO_REG_NUM][3] =
    {
        {BMI088_GYRO_RANGE, BMI088_GYRO_2000, BMI088_GYRO_RANGE_ERROR},
        {BMI088_GYRO_BANDWIDTH, BMI088_GYRO_2000_230_HZ | BMI088_GYRO_BANDWIDTH_MUST_Set, BMI088_GYRO_BANDWIDTH_ERROR},
        {BMI088_GYRO_LPM1, BMI088_GYRO_NORMAL_MODE, BMI088_GYRO_LPM1_ERROR},
        {BMI088_GYRO_CTRL, BMI088_DRDY_ON, BMI088_GYRO_CTRL_ERROR},
        {BMI088_GYRO_INT3_INT4_IO_CONF, BMI088_GYRO_INT3_GPIO_PP | BMI088_GYRO_INT3_GPIO_LOW, BMI088_GYRO_INT3_INT4_IO_CONF_ERROR},
        {BMI088_GYRO_INT3_INT4_IO_MAP, BMI088_GYRO_DRDY_IO_INT3, BMI088_GYRO_INT3_INT4_IO_MAP_ERROR}

};

/**
 * @brief 绑定SPI2、载入本车离线校正并检查加速度计/陀螺仪配置。
 * @note INS启动期一次调用；calibrate=0不自动采零偏，寄存器依据Bosch BMI088手册。
 */
uint8_t BMI088Init(SPI_HandleTypeDef *bmi088_SPI, uint8_t calibrate)
{
    BMI088_SPI = bmi088_SPI;
    BMI088_BeginTransaction();
    const uint32_t spi_errors = BMI088_SPI_ErrorCount;
    memset(&BMI088, 0, sizeof(BMI088));
    const float bias[3] = MC02_IMU_GYRO_BIAS_RAD_S;
    memcpy(BMI088.GyroOffset, bias, sizeof(bias));
    BMI088.bias_valid = MC02_IMU_BIAS_CONFIRMED;
    BMI088.AccelScale = MC02_IMU_ACCEL_SCALE;
    BMI088.gNorm = 9.81f;

    error = bmi088_accel_init();
    if (error == BMI088_NO_ERROR)
        error = bmi088_gyro_init();
    if (BMI088_SPI_ErrorCount != spi_errors)
        return BMI088_SPI_ERROR;
    if (error == BMI088_NO_ERROR && calibrate)
        return BMI088CalibrateGyro(1000u);
    return error;
}

/**
 * @brief 显式静止采样零偏，并验证重力和角速度稳定性。
 * @note 由现场标定流程调用，不在常规INS启动自动执行；成功结果需记录温度并人工写回配置。
 */
uint8_t BMI088CalibrateGyro(uint16_t samples)
{
    if (samples < 100u || samples > 6000u)
        return BMI088_CALIBRATION_ERROR;
    float sum[3] = {0};
    float minimum[3] = {INFINITY, INFINITY, INFINITY};
    float maximum[3] = {-INFINITY, -INFINITY, -INFINITY};
    for (uint16_t sample = 0; sample < samples; ++sample)
    {
        if (!BMI088_Read(&BMI088))
            return BMI088_SPI_ERROR;
        const float norm = sqrtf(BMI088.Accel[0] * BMI088.Accel[0] +
                                 BMI088.Accel[1] * BMI088.Accel[1] + BMI088.Accel[2] * BMI088.Accel[2]);
        if (fabsf(norm - 9.81f) > 0.5f)
            return BMI088_CALIBRATION_ERROR;
        for (uint8_t axis = 0; axis < 3; ++axis)
        {
            const float raw = BMI088.Gyro[axis] + (BMI088.bias_valid ? BMI088.GyroOffset[axis] : 0.0f);
            sum[axis] += raw;
            minimum[axis] = fminf(minimum[axis], raw);
            maximum[axis] = fmaxf(maximum[axis], raw);
            if (maximum[axis] - minimum[axis] > 0.02f || fabsf(raw) > 0.1f)
                return BMI088_CALIBRATION_ERROR;
        }
        DWT_Delay(0.001f);
    }
    for (uint8_t axis = 0; axis < 3; ++axis)
        BMI088.GyroOffset[axis] = sum[axis] / samples;
    BMI088.TempWhenCali = BMI088.Temperature;
    BMI088.bias_valid = 1u;
    return BMI088_NO_ERROR;
}

uint8_t bmi088_accel_init(void)
{
    // check commiunication
    BMI088_accel_read_single_reg(BMI088_ACC_CHIP_ID, res);
    DWT_Delay(0.001);
    BMI088_accel_read_single_reg(BMI088_ACC_CHIP_ID, res);
    DWT_Delay(0.001);
    // accel software reset
    BMI088_accel_write_single_reg(BMI088_ACC_SOFTRESET, BMI088_ACC_SOFTRESET_VALUE);
    // HAL_Delay(BMI088_LONG_DELAY_TIME);
    DWT_Delay(0.08);
    // check commiunication is normal after reset
    BMI088_accel_read_single_reg(BMI088_ACC_CHIP_ID, res);
    DWT_Delay(0.001);
    BMI088_accel_read_single_reg(BMI088_ACC_CHIP_ID, res);
    DWT_Delay(0.001);

    // check the "who am I"
    if (res != BMI088_ACC_CHIP_ID_VALUE)
    {
        LOGERROR("[bmi088] Can not read bmi088 acc chip id");
        return BMI088_NO_SENSOR;
    }

    // set accel sonsor config and check
    for (write_reg_num = 0; write_reg_num < BMI088_WRITE_ACCEL_REG_NUM; write_reg_num++)
    {

        BMI088_accel_write_single_reg(BMI088_Accel_Init_Table[write_reg_num][0], BMI088_Accel_Init_Table[write_reg_num][1]);
        DWT_Delay(0.001);

        BMI088_accel_read_single_reg(BMI088_Accel_Init_Table[write_reg_num][0], res);
        DWT_Delay(0.001);

        if (res != BMI088_Accel_Init_Table[write_reg_num][1])
        {
            return BMI088_Accel_Init_Table[write_reg_num][2];
        }
    }
    return BMI088_NO_ERROR;
}

uint8_t bmi088_gyro_init(void)
{
    // check commiunication
    BMI088_gyro_read_single_reg(BMI088_GYRO_CHIP_ID, res);
    DWT_Delay(0.001);
    BMI088_gyro_read_single_reg(BMI088_GYRO_CHIP_ID, res);
    DWT_Delay(0.001);

    // reset the gyro sensor
    BMI088_gyro_write_single_reg(BMI088_GYRO_SOFTRESET, BMI088_GYRO_SOFTRESET_VALUE);
    // HAL_Delay(BMI088_LONG_DELAY_TIME);
    DWT_Delay(0.08);
    // check commiunication is normal after reset
    BMI088_gyro_read_single_reg(BMI088_GYRO_CHIP_ID, res);
    DWT_Delay(0.001);
    BMI088_gyro_read_single_reg(BMI088_GYRO_CHIP_ID, res);
    DWT_Delay(0.001);

    // check the "who am I"
    if (res != BMI088_GYRO_CHIP_ID_VALUE)
    {
        LOGERROR("[bmi088] Can not read bmi088 gyro chip id");
        return BMI088_NO_SENSOR;
    }

    // set gyro sonsor config and check
    for (write_reg_num = 0; write_reg_num < BMI088_WRITE_GYRO_REG_NUM; write_reg_num++)
    {

        BMI088_gyro_write_single_reg(BMI088_Gyro_Init_Table[write_reg_num][0], BMI088_Gyro_Init_Table[write_reg_num][1]);
        DWT_Delay(0.001);

        BMI088_gyro_read_single_reg(BMI088_Gyro_Init_Table[write_reg_num][0], res);
        DWT_Delay(0.001);

        if (res != BMI088_Gyro_Init_Table[write_reg_num][1])
        {
            return BMI088_Gyro_Init_Table[write_reg_num][2];
        }
    }

    return BMI088_NO_ERROR;
}

/**
 * @brief 读取SPI样本并转换加速度m/s²、角速度rad/s、温度°C。
 * @note INS周期调用；比例/有效零偏来自imu_config.h，采样成功才更新时间和有效状态。
 */
uint8_t BMI088_Read(IMU_Data_t *bmi088)
{
    uint8_t buf[8] = {0};
    IMU_Data_t sample = *bmi088;
    bmi088->sample_valid = 0u;
    BMI088_BeginTransaction();
    const uint32_t spi_errors = BMI088_SPI_ErrorCount;

    BMI088_accel_read_muli_reg(BMI088_ACCEL_XOUT_L, buf, 6);
    for (uint8_t axis = 0; axis < 3; ++axis)
    {
        const int16_t raw = (int16_t)((uint16_t)buf[axis * 2u + 1u] << 8 | buf[axis * 2u]);
        sample.Accel[axis] = raw * BMI088_ACCEL_SEN * sample.AccelScale;
    }

    BMI088_gyro_read_muli_reg(BMI088_GYRO_CHIP_ID, buf, 8);
    if (buf[0] != BMI088_GYRO_CHIP_ID_VALUE)
        return 0u;
    for (uint8_t axis = 0; axis < 3; ++axis)
    {
        const int16_t raw = (int16_t)((uint16_t)buf[axis * 2u + 3u] << 8 | buf[axis * 2u + 2u]);
        sample.Gyro[axis] = raw * BMI088_GYRO_SEN - (sample.bias_valid ? sample.GyroOffset[axis] : 0.0f);
        if (!isfinite(sample.Gyro[axis]))
            return 0u;
    }

    BMI088_accel_read_muli_reg(BMI088_TEMP_M, buf, 2);
    int16_t temperature = (int16_t)((buf[0] << 3) | (buf[1] >> 5));
    if (temperature > 1023)
        temperature -= 2048;
    sample.Temperature = temperature * BMI088_TEMP_FACTOR + BMI088_TEMP_OFFSET;
    const float accel_norm_squared = sample.Accel[0] * sample.Accel[0] +
                                     sample.Accel[1] * sample.Accel[1] + sample.Accel[2] * sample.Accel[2];
    if (BMI088_SPI_ErrorCount != spi_errors || !isfinite(accel_norm_squared) ||
        accel_norm_squared < 1e-6f || sample.Temperature < -40.0f || sample.Temperature > 85.0f)
        return 0u;
    sample.sample_time_ms = HAL_GetTick();
    ++sample.sample_count;
    sample.sample_valid = 1u;
    *bmi088 = sample;
    return 1u;
}

#if defined(BMI088_USE_SPI)

static void BMI088_write_single_reg(uint8_t reg, uint8_t data)
{
    BMI088_read_write_byte(reg);
    BMI088_read_write_byte(data);
}

static void BMI088_read_single_reg(uint8_t reg, uint8_t *return_data)
{
    BMI088_read_write_byte(reg | 0x80);
    *return_data = BMI088_read_write_byte(0x55);
}

static void BMI088_read_muli_reg(uint8_t reg, uint8_t *buf, uint8_t len)
{
    BMI088_read_write_byte(reg | 0x80);

    while (len != 0)
    {
        *buf = BMI088_read_write_byte(0x55);
        buf++;
        len--;
    }
}
#elif defined(BMI088_USE_IIC)

#endif
