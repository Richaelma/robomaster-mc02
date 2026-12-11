#pragma once

#include <stdint.h>

typedef enum { TASK_INS, TASK_MOTOR, TASK_ROBOT, TASK_SAFETY, TASK_TELEMETRY, TASK_COUNT } MC02Task;

typedef struct
{
    uint32_t cycles;
    uint32_t last_start_us;
    uint32_t execution_us;
    uint32_t max_execution_us;
    uint32_t max_jitter_us;
    uint32_t overruns;
    uint32_t heartbeat_ms;
    uint32_t stack_margin_words;
} TaskDiagnostics;

extern volatile TaskDiagnostics mc02_task_diagnostics[TASK_COUNT];
extern volatile uint32_t mc02_heap_free_bytes, mc02_heap_min_free_bytes;
extern const char mc02_firmware_version[], mc02_git_revision[];

void DiagnosticsTaskBegin(MC02Task task, uint32_t now_us, uint32_t period_us);
void DiagnosticsTaskEnd(MC02Task task, uint32_t now_us, uint32_t now_ms, uint32_t period_us);
