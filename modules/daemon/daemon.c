/**
 * @file daemon.c
 * @brief 保留跃鹿Daemon API的静态超时计数服务。
 * @details
 * Safety目标每10 ms调用一次，reload_count单位是服务tick，不是直接的毫秒。
 * 接收路径Reload，超时回调在服务任务执行，不能假定在接收ISR中调用。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
/* YueLu Daemon API. Counts are 10 ms service ticks on this board. */
#include "daemon.h"
#include "main.h"

static DaemonInstance instances[DAEMON_MX_CNT];
static uint8_t instance_count;
volatile uint32_t mc02_daemon_registration_errors;

/**
 * @brief 从静态池登记设备计数和离线回调。
 * @note 启动期调用，reload/init_count单位是Daemon服务tick，当前目标10 ms一次。
 */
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

/**
 * @brief 接收路径在短临界区重装生命计数。
 * @note 被接收ISR或设备调用，避免与Safety的递减更新交错。
 */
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

/**
 * @brief 递减已注册设备计数并在离线时执行周期回调。
 * @note Safety任务10 ms；回调在锁外执行，不得加入影响安全任务周期的长阻塞。
 */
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
