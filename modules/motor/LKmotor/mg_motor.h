#ifndef MG_MOTOR_H
#define MG_MOTOR_H

#include "lk_feedback.h"
#include "motor_manager.h"

typedef struct
{
    FDCAN_HandleTypeDef *can_handle;
    uint16_t device_id;
    uint16_t feedback_id;
    uint16_t protocol_version; // 0=UNCONFIGURED, 236 or 240; never infer from a reply.
    bool output_enabled;
    int8_t direction; // +1/-1, 0=UNCONFIGURED.
    float reduction_ratio;
    float current_a_per_lsb;
    float current_limit_a;
    float max_output_speed_rad_s;
    float output_zero_rad;
    bool position_limits_confirmed;
    bool position_control_confirmed; // Includes the drive's internal current limit for 0xA4.
    float min_output_position_rad;
    float max_output_position_rad;
    uint32_t control_period_ms;
    uint32_t feedback_timeout_ms;
    uint32_t command_timeout_ms;
} MGConfig;

typedef enum { MG_STOPPED, MG_SPEED, MG_POSITION, MG_DISABLED } MGControlMode;

enum
{
    MG_FAULT_FEEDBACK = 1u << 0,
    MG_FAULT_MOTOR = 1u << 1,
    MG_FAULT_BUS = 1u << 2,
    MG_FAULT_COMMAND = 1u << 3,
    MG_FAULT_SAFETY = 1u << 4,
};

typedef struct
{
    uint32_t frames;
    uint32_t timestamp_ms;
    uint16_t id;
    uint8_t type;
    uint8_t status;
    uint32_t raw_value; // F32 is an IEEE754 bit pattern, not an integer conversion.
} MGParameterReply;

typedef struct
{
    bool configured;
    bool online;
    bool enabled;
    bool stop_pending;
    MGControlMode mode;
    uint32_t faults; // Local faults, cleared only by MGClearFault().
    uint32_t tx_frames;
    uint32_t tx_errors;
    uint32_t parameter_timeouts;
    MotorFeedback feedback; // Output-shaft rad/rad/s; derived 0x92 angle, not two raw encoders.
    LKMGFeedback raw;
    MGParameterReply parameter;
} MGStatus;

// Single CAN2 MG instance. Initialization registers reception and transmits nothing.
bool MGInit(const MGConfig *config);
bool MGSetSpeed(float output_rad_s, uint32_t now_ms);
bool MGSetPosition(float output_rad, uint32_t now_ms);
void MGStop(void); // 0x81, preserves the device's angle reference.
void MGDisable(void); // Explicit 0x80; old firmware also clears turn count.
bool MGClearFault(void); // Local latch only; never sends 0x9B or modifies motor parameters.
void MGTask(uint32_t now_ms, bool output_allowed);
MGStatus MGReadStatus(uint32_t now_ms);

// V2.40 read requests only, while stopped; never writes parameters.
// Supports 008C (maxTorque), A0/A2/A4, BE/BF/C0, C4..CA/CC/D9..DB and product fields.
bool MGReadParameter(uint16_t parameter_id);

#endif
