#pragma once

#include <math.h>

typedef struct {
    float Kp;
    float MaxOut;
} PID_Init_Config_s;

typedef struct {
    float kp;
} PIDInstance;

void PIDInit(PIDInstance *pid, PID_Init_Config_s *config);
float PIDCalculate(PIDInstance *pid, float measure, float reference);
