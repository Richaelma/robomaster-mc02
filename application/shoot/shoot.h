#ifndef SHOOT_H
#define SHOOT_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { SHOOT_OFF = 0, SHOOT_ON } shoot_mode_e;
typedef enum { FRICTION_OFF = 0, FRICTION_ON } friction_mode_e;
typedef enum { LID_OPEN = 0, LID_CLOSE } lid_mode_e; // Retained for the reference referee UI.
typedef enum { LOAD_STOP = 0, LOAD_SPEED, LOAD_POSITION } loader_mode_e;

typedef struct
{
    shoot_mode_e shoot_mode;
    uint8_t friction_enable_mask; // Bit 0 left, bit 1 right; each stops independently.
    float friction_rpm[2]; // M3508 rotor RPM, in the configured mechanism direction.
    loader_mode_e loader_mode;
    float loader_speed_rad_s; // MG output shaft, signed rad/s.
    float loader_position_rad; // MG output shaft relative to the configured zero, rad.
    bool clear_fault; // Accepted only with SHOOT_OFF; clears local latches, no register writes.
} Shoot_Ctrl_Cmd_s;

enum
{
    SHOOT_FAULT_LEFT = 1u << 0,
    SHOOT_FAULT_RIGHT = 1u << 1,
    SHOOT_FAULT_LOADER = 1u << 2,
    SHOOT_FAULT_COMMAND = 1u << 3,
    SHOOT_FAULT_SYSTEM = 1u << 4,
};

typedef struct
{
    uint8_t isolated;
    uint8_t configured_mask; // Left, right, loader.
    uint8_t motors_online_mask;
    uint8_t enabled_mask;
    uint32_t faults;
    uint32_t timestamp_ms;
    float friction_rpm[2];
    float loader_position_rad;
    float loader_speed_rad_s;
    bool loader_position_valid;
    bool loader_enabled;
    loader_mode_e loader_mode;
} Shoot_Upload_Data_s;

void ShootInit(void);
void ShootSetCommand(const Shoot_Ctrl_Cmd_s *command);
void ShootStop(void);
void ShootTask(void);
const Shoot_Upload_Data_s *ShootReadFeedback(void);

#endif
