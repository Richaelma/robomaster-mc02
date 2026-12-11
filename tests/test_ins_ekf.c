#include "QuaternionEKF.h"
#include "control_math.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
    float initial[4] = {1, 0, 0, 0};
    IMU_QuaternionEKF_Init(initial, 10.0f, 0.001f, 1000000.0f, 1.0f, 0.0f);
    assert(QEKF_INS.Initialized);
    assert(QEKF_INS.IMU_QuaternionEKF.StorageBytes == 1604u);
    void *storage = QEKF_INS.IMU_QuaternionEKF.Storage;
    for (unsigned sample = 0; sample < 1000u; ++sample)
    {
        IMU_QuaternionEKF_Update(0, 0, 0, 0, 0, 9.81f, 0.001f);
        assert(QEKF_INS.Valid);
        assert(QEKF_INS.StableFlag && QEKF_INS.gyro_norm == 0.0f);
        assert(fabsf(QEKF_INS.q[0] - 1.0f) < 0.001f);
    }
    const uint64_t updates = QEKF_INS.UpdateCount;
    IMU_QuaternionEKF_Update(0, 0, 0, 0, 0, 0, 0.001f);
    assert(!QEKF_INS.Valid && QEKF_INS.UpdateCount == updates);
    IMU_QuaternionEKF_Update(NAN, 0, 0, 0, 0, 9.81f, 0.001f);
    assert(!QEKF_INS.Valid && QEKF_INS.UpdateCount == updates);
    IMU_QuaternionEKF_Update(0, 0, 0, 0, 0, 9.81f, 0.0f);
    assert(!QEKF_INS.Valid && QEKF_INS.UpdateCount == updates);
    for (unsigned sample = 0; sample < 1000u; ++sample)
        IMU_QuaternionEKF_Update(0, 0, CONTROL_PI / 2.0f, 0, 0, 9.81f, 0.001f);
    assert(QEKF_INS.Valid && fabsf(QEKF_INS.Yaw - 90.0f) < 0.2f);
    IMU_QuaternionEKF_Init(initial, 10.0f, 0.001f, 1000000.0f, 1.0f, 0.0f);
    assert(QEKF_INS.Initialized && QEKF_INS.IMU_QuaternionEKF.Storage == storage);
    IMU_QuaternionEKF_Init(initial, 10.0f, 0.001f, 1000000.0f, 1.0f, 0.001f);
    IMU_QuaternionEKF_Update(0, 0, 0, 0, 0, 9.81f, 0.001f);
    IMU_QuaternionEKF_Update(0, 0, 0, 0, 0, -9.81f, 0.001f);
    assert(!QEKF_INS.Valid && QEKF_INS.UpdateCount == 1u);
    free(QEKF_INS.IMU_QuaternionEKF.Storage);
    puts("Quaternion EKF stationary, synthetic yaw, rejected samples and reset passed");
    return 0;
}
