/**
 ******************************************************************************
 * @file    ins_task.c
 * @author  Wang Hongxi
 * @author  annotation and modificaiton by neozng
 * @version V2.0.0
 * @date    2022/2/23
 * @brief BMI088采样、安装校正、四元数EKF及一致快照发布。
 ******************************************************************************
 * @attention
 *
 ******************************************************************************
 * @details
 * StartINS首次调用INS_Init，随后以1 ms目标调用INS_Task；传入EKF的dt为DWT实测秒。
 * 安装未确认时保持传感器诊断，确认后Gyro/Accel转到云台刚体坐标；q表示测量坐标→重力参考。
 * Gimbal取标准ZYX rad，旧SeaSky使用历史Pitch=X/Roll=Y的度制，二者不可混用。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include "ins_task.h"
#include "BMI088driver.h"
#include "BMI088Middleware.h"
#include "QuaternionEKF.h"
#include "control_math.h"
#include "controller.h"
#include "spi.h"
#include "tim.h"
#include "bsp_dwt.h"
#include "master_process.h"
#include "../../config/imu_config.h"
#include <math.h>
#include <string.h>

static INS_Snapshot published;
static INS_Snapshot current;
static PIDInstance temperature_pid;
static uint32_t last_cycle;
static bool initialization_attempted;
static bool heater_ready;
static const float sensor_to_gimbal[4] = MC02_IMU_SENSOR_TO_GIMBAL_Q;

static void Publish(void)
{
    current.spi_errors = BMI088_SPI_ErrorCount;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    published = current;
    __set_PRIMASK(mask);
}

/**
 * @brief 原子复制最近INS结果，并检查调用时间下的样本年龄。
 * @note Gimbal等使用方同步锁住now与快照，避免跨tick发布的新样本被无符号年龄误判；还要检查安装/零偏确认。
 */
bool INSReadSnapshot(INS_Snapshot *snapshot, uint32_t now_ms)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *snapshot = published;
    __set_PRIMASK(mask);
    snapshot->valid = snapshot->valid &&
        (uint32_t)(now_ms - snapshot->sample_time_ms) <= MC02_IMU_STALE_MS;
    return snapshot->valid != 0u;
}

/**
 * @brief 安装确认后，将传感器gyro/accel旋转到云台刚体坐标。
 * @note sensor_to_gimbal是源→目标的单位四元数，未确认时保持原传感器坐标诊断。
 */
static void CorrectInstallation(float gyro[3], float accel[3])
{
    if (current.installation_confirmed)
    {
        QuaternionRotate(sensor_to_gimbal, gyro, gyro);
        QuaternionRotate(sensor_to_gimbal, accel, accel);
    }
}

static void StopHeater(void)
{
    __HAL_TIM_SetCompare(&htim3, TIM_CHANNEL_4, 0u);
}

static void RejectSample(void)
{
    current.valid = 0u;
    ++current.rejected_samples;
    StopHeater();
    VisionSetAltitude(NAN, NAN, NAN);
    Publish();
}

/**
 * @brief 执行一次BMI088寄存器检查、重力初始化、EKF和可选温控准备。
 * @note StartINS在调度开始后首次调用；使用已有离线配置，不自动静态零偏标定或重复无限重试。
 */
attitude_t *INS_Init(void)
{
    if (initialization_attempted)
        return &published.attitude;
    initialization_attempted = true;
    StopHeater();
    current.init_error = BMI088Init(&hspi2, 0u);
    if (current.init_error != BMI088_NO_ERROR)
    {
        Publish();
        return &published.attitude;
    }
    current.sensor_ready = 1u;
    current.bias_confirmed = BMI088.bias_valid;
    float mounting[4];
    memcpy(mounting, sensor_to_gimbal, sizeof(mounting));
    current.installation_confirmed = MC02_IMU_INSTALLATION_CONFIRMED &&
        QuaternionNormalize(mounting) && fabsf(mounting[0] - sensor_to_gimbal[0]) < 0.001f &&
        fabsf(mounting[1] - sensor_to_gimbal[1]) < 0.001f &&
        fabsf(mounting[2] - sensor_to_gimbal[2]) < 0.001f &&
        fabsf(mounting[3] - sensor_to_gimbal[3]) < 0.001f;

    float gravity[3] = {0};
    for (uint8_t sample = 0; sample < 16u; ++sample)
    {
        if (!BMI088_Read(&BMI088))
        {
            RejectSample();
            return &published.attitude;
        }
        for (uint8_t axis = 0; axis < 3; ++axis)
            gravity[axis] += BMI088.Accel[axis];
        DWT_Delay(0.002f);
    }
    float unused_gyro[3] = {0};
    CorrectInstallation(unused_gyro, gravity);
    if (!QuaternionFromGravity(gravity, current.quaternion))
    {
        RejectSample();
        return &published.attitude;
    }
    IMU_QuaternionEKF_Init(current.quaternion, 10.0f, 0.001f, 1000000.0f, 1.0f, 0.0f);
    if (!QEKF_INS.Initialized)
    {
        current.init_error = BMI088_NO_SENSOR;
        Publish();
        return &published.attitude;
    }

    const PID_Init_Config_s config = {
        .MaxOut = MC02_IMU_HEATER_MAX_COMPARE,
        .IntegralLimit = MC02_IMU_HEATER_INTEGRAL_LIMIT,
        .Kp = MC02_IMU_HEATER_KP,
        .Ki = MC02_IMU_HEATER_KI,
        .Improve = PID_Integral_Limit,
    };
    PIDInit(&temperature_pid, &config);
    heater_ready = MC02_IMU_HEATER_CONFIRMED && PIDConfigurationValid(&config) &&
        MC02_IMU_HEATER_TARGET_C > 0.0f && MC02_IMU_HEATER_TARGET_C < 60.0f &&
        config.MaxOut > 0.0f && config.MaxOut <= (float)htim3.Init.Period;
    if (heater_ready)
        heater_ready = HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4) == HAL_OK;
    (void)DWT_GetDeltaT(&last_cycle);
    Publish();
    return &published.attitude;
}

/**
 * @brief 采样、坐标校正、EKF更新及有效快照/遥测姿态发布。
 * @note INS任务目标1 ms，dt为秒；SPI/数值/dt异常拒绝样本并停止加热，不刷新有效姿态。
 */
void INS_Task(void)
{
    if (!QEKF_INS.Initialized)
        return;
    const float dt = DWT_GetDeltaT(&last_cycle);
    if (!BMI088_Read(&BMI088) || !isfinite(dt) || dt <= 0.0f || dt > MC02_IMU_MAX_DT_S)
    {
        RejectSample();
        return;
    }
    memcpy(current.attitude.Gyro, BMI088.Gyro, sizeof(BMI088.Gyro));
    memcpy(current.attitude.Accel, BMI088.Accel, sizeof(BMI088.Accel));
    CorrectInstallation(current.attitude.Gyro, current.attitude.Accel);
    IMU_QuaternionEKF_Update(current.attitude.Gyro[0], current.attitude.Gyro[1], current.attitude.Gyro[2],
                             current.attitude.Accel[0], current.attitude.Accel[1], current.attitude.Accel[2], dt);
    if (!QEKF_INS.Valid)
    {
        RejectSample();
        return;
    }
    memcpy(current.quaternion, QEKF_INS.q, sizeof(current.quaternion));
    current.attitude.Yaw = QEKF_INS.Yaw;
    current.attitude.Pitch = QEKF_INS.Pitch;
    current.attitude.Roll = QEKF_INS.Roll;
    current.attitude.YawTotalAngle = QEKF_INS.YawTotalAngle;
    current.sample_time_ms = BMI088.sample_time_ms;
    current.temperature_c = BMI088.Temperature;
    current.sample_count++;
    current.bias_confirmed = BMI088.bias_valid;
    current.valid = 1u;
    if (heater_ready)
    {
        const float output = PIDCalculateWithDt(&temperature_pid, BMI088.Temperature, MC02_IMU_HEATER_TARGET_C, dt);
        __HAL_TIM_SetCompare(&htim3, TIM_CHANNEL_4, (uint32_t)ControlClamp(output, 0.0f, MC02_IMU_HEATER_MAX_COMPARE));
    }
    Publish();
    VisionSetAltitude(current.attitude.Yaw, current.attitude.Pitch, current.attitude.Roll);
}

/**
 * @brief 按q将测量刚体坐标向量正向旋转到参考坐标。
 * @note q为{w,x,y,z}；安装确认后刚体是云台，不能默认当成底盘。
 */
void BodyFrameToEarthFrame(const float *vecBF, float *vecEF, float *q)
{
    QuaternionRotate(q, vecBF, vecEF);
}

/**
 * @brief 按q共轭将参考坐标向量逆向旋转到测量刚体坐标。
 * @note 向量物理单位保持不变，q必须与正向变换使用同一源/目标约定。
 */
void EarthFrameToBodyFrame(const float *vecEF, float *vecBF, float *q)
{
    QuaternionInverseRotate(q, vecEF, vecBF);
}

void QuaternionUpdate(float *q, float gx, float gy, float gz, float dt)
{
    const float previous[4] = {q[0], q[1], q[2], q[3]};
    gx *= 0.5f * dt;
    gy *= 0.5f * dt;
    gz *= 0.5f * dt;
    q[0] += -previous[1] * gx - previous[2] * gy - previous[3] * gz;
    q[1] += previous[0] * gx + previous[2] * gz - previous[3] * gy;
    q[2] += previous[0] * gy - previous[1] * gz + previous[3] * gx;
    q[3] += previous[0] * gz + previous[1] * gy - previous[2] * gx;
    if (!QuaternionNormalize(q))
        memcpy(q, previous, sizeof(previous));
}

void QuaternionToEularAngle(float *q, float *Yaw, float *Pitch, float *Roll)
{
    float yaw, pitch, roll;
    QuaternionToEuler(q, &yaw, &pitch, &roll);
    *Yaw = yaw * (180.0f / CONTROL_PI);
    *Pitch = roll * (180.0f / CONTROL_PI);
    *Roll = pitch * (180.0f / CONTROL_PI);
}

void EularAngleToQuaternion(float Yaw, float Pitch, float Roll, float *q)
{
    QuaternionFromEuler(Yaw * (CONTROL_PI / 180.0f), Roll * (CONTROL_PI / 180.0f), Pitch * (CONTROL_PI / 180.0f), q);
}
