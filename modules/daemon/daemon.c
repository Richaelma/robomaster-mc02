/* YueLu Daemon API. Counts are 10 ms service ticks on this board. */
#include "daemon.h"
#include "main.h"

static DaemonInstance instances[DAEMON_MX_CNT];
static uint8_t instance_count;
volatile uint32_t mc02_daemon_registration_errors;

DaemonInstance *DaemonRegister(Daemon_Init_Config_s *config)
{
    if (instance_count == DAEMON_MX_CNT)
    {
        ++mc02_daemon_registration_errors;
        return NULL;
    }
    DaemonInstance *instance = &instances[instance_count++];
    instance->owner_id = config->owner_id;
    instance->callback = config->callback;
    instance->reload_count = config->reload_count ? config->reload_count : 100;
    instance->temp_count = config->init_count ? config->init_count : instance->reload_count;
    return instance;
}

void DaemonReload(DaemonInstance *instance)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    instance->temp_count = instance->reload_count;
    __set_PRIMASK(mask);
}

uint8_t DaemonIsOnline(DaemonInstance *instance)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint8_t online = instance->temp_count > 0;
    __set_PRIMASK(mask);
    return online;
}

void DaemonTask(void)
{
    for (unsigned i = 0; i < instance_count; ++i)
    {
        DaemonInstance *instance = &instances[i];
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        uint8_t timed_out = instance->temp_count == 0;
        if (!timed_out)
            --instance->temp_count;
        __set_PRIMASK(mask);
        /* Preserve periodic offline callbacks. They run outside the critical section. */
        if (timed_out && instance->callback)
            instance->callback(instance->owner_id);
    }
}
