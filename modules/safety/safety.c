#include "safety.h"

volatile SafetyStatus mc02_safety = {.wheel_fault_latched = true};

void SafetyLatchCritical(uint32_t faults)
{
    mc02_safety.critical_faults |= faults;
    mc02_safety.chassis_enabled = false;
}

bool SafetySystemReady(void)
{
    return mc02_safety.critical_faults == 0;
}

bool SafetyUpdateChassis(uint8_t online_mask, bool drive_fault, bool clear_requested,
                         bool drive_requested)
{
    mc02_safety.wheel_online_mask = online_mask;
    if (online_mask != 0x0fu || drive_fault)
        mc02_safety.wheel_fault_latched = true;
    else if (clear_requested)
        mc02_safety.wheel_fault_latched = false;
    mc02_safety.chassis_enabled = drive_requested && !mc02_safety.wheel_fault_latched &&
                                  SafetySystemReady();
    return mc02_safety.chassis_enabled;
}
