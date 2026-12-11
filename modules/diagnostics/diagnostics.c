/**
 * @file diagnostics.c
 * @brief 业务任务执行时长、抖动、心跳与固件来源统计。
 * @details
 * 各任务Begin/End更新自身槽位，Safety每1 s采集堆和最低栈余量，Telemetry发送汇总。
 * 统计值是观测数据，不改变控制参考；周期目标与实测时间分开。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include "diagnostics.h"

#ifndef MC02_GIT_REVISION
#define MC02_GIT_REVISION "unknown"
#endif
const char mc02_firmware_version[] = "GHOST-MANTA V1.0";
const char mc02_git_revision[] = MC02_GIT_REVISION;
volatile TaskDiagnostics mc02_task_diagnostics[TASK_COUNT];
volatile uint32_t mc02_heap_free_bytes, mc02_heap_min_free_bytes;

/**
 * @brief 记录任务开始时间并累计最大开始间隔抖动。
 * @note 各业务任务调用，now_us/period_us单位us，首次无间隔基准不计算抖动。
 */
void DiagnosticsTaskBegin(MC02Task task, uint32_t now_us, uint32_t period_us)
{
    volatile TaskDiagnostics *stats = &mc02_task_diagnostics[task];
    if (stats->cycles != 0)
    {
        const uint32_t interval = now_us - stats->last_start_us;
        const uint32_t jitter = interval > period_us ? interval - period_us : period_us - interval;
        if (jitter > stats->max_jitter_us)
            stats->max_jitter_us = jitter;
    }
    stats->last_start_us = now_us;
}

/**
 * @brief 记录耗时、最大耗时、超期次数、周期数和毫秒心跳。
 * @note 延时前由所属任务调用；不包含等待时间，心跳供Safety监督Motor/Robot。
 */
void DiagnosticsTaskEnd(MC02Task task, uint32_t now_us, uint32_t now_ms, uint32_t period_us)
{
    volatile TaskDiagnostics *stats = &mc02_task_diagnostics[task];
    stats->execution_us = now_us - stats->last_start_us;
    if (stats->execution_us > stats->max_execution_us)
        stats->max_execution_us = stats->execution_us;
    if (stats->execution_us > period_us)
        ++stats->overruns;
    stats->heartbeat_ms = now_ms;
    ++stats->cycles;
}
