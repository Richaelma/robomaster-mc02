#ifndef DMMOTOR_H
#define DMMOTOR_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_can.h"
#include "dm_feedback.h"

enum { DM_MOTOR_CNT = 2 };

typedef struct
{
    FDCAN_HandleTypeDef *can_handle;
    uint16_t device_id;
    uint16_t master_id;
    float position_limit_rad;    // Motor PMAX readback, symmetric MIT protocol range.
    float velocity_limit_rad_s;  // Motor VMAX readback.
    float torque_scale_nm;       // Motor TMAX readback; not the allowed output torque.
    float torque_limit_nm;       // Feedforward command limit; internal MIT PD also produces torque.
    uint32_t feedback_timeout_ms;
    uint32_t command_timeout_ms;
    uint32_t control_period_ms;
    // Confirms this motor's firmware, MIT mode, ranges and internal current/torque limits.
    bool protocol_confirmed;
} DMMotorConfig;

typedef struct
{
    float position_rad;
    float velocity_rad_s;
    float kp;
    float kd;
    float torque_nm;
} DMMITCommand;

typedef enum { DM_MOTOR_STOPPED, DM_MOTOR_STARTING, DM_MOTOR_RUNNING } DMMotorState;

enum
{
    DM_FAULT_FEEDBACK_TIMEOUT = 1u << 0,
    DM_FAULT_COMMAND_TIMEOUT = 1u << 1,
    DM_FAULT_CAN_TX = 1u << 2,
    DM_FAULT_BUS_OFF = 1u << 3,
    DM_FAULT_DEVICE = 1u << 4,
    DM_FAULT_SAFETY = 1u << 5,
    DM_FAULT_COMMAND = 1u << 6,
};

typedef struct
{
    DmFeedback feedback;
    DMMotorState state;
    uint32_t faults;
    uint32_t timestamp_ms;
    uint32_t frames;
    uint32_t rx_ambiguous;
    uint32_t tx_failures;
    uint8_t raw[8];
    bool online;
} DMMotorStatus;

typedef struct DMMotorInstance DMMotorInstance;

// Registration never sends a frame. Unconfirmed/invalid physical configuration returns NULL.
DMMotorInstance *DMMotorInit(const DMMotorConfig *config);
// Explicit start/update request. Faults require Stop + ClearFault + a new command.
bool DMMotorSetMITCommand(DMMotorInstance *motor, const DMMITCommand *command);
void DMMotorStop(DMMotorInstance *motor);
// Clears only the local latch while stopped; never sends the motor's clear-error command.
bool DMMotorClearFault(DMMotorInstance *motor);
DMMotorStatus DMMotorReadStatus(const DMMotorInstance *motor);
// Called from the existing 1 ms Motor task, with per-motor configured transmit periods.
void DMMotorControl(void);
void DMMotorEmergencyStop(void);

#endif
