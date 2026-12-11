#include "diagnostics.h"

#ifndef MC02_GIT_REVISION
#define MC02_GIT_REVISION "unknown"
#endif
const char mc02_firmware_version[] = "GHOST-MANTA V1.0";
const char mc02_git_revision[] = MC02_GIT_REVISION;
volatile TaskDiagnostics mc02_task_diagnostics[TASK_COUNT];
volatile uint32_t mc02_heap_free_bytes, mc02_heap_min_free_bytes;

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
