/**
 * @file diagnostics.h
 * @brief 五任务诊断结构、堆余量和固件来源声明。
 * @details
 * 时间分别为us/ms，栈余量为32位字；与链接布局占用不是同一个口径。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#pragma once

#include <stdint.h>

typedef enum { TASK_INS, TASK_MOTOR, TASK_ROBOT, TASK_SAFETY, TASK_TELEMETRY, TASK_COUNT } MC02Task;

typedef struct
{
    uint32_t cycles;
    uint32_t last_start_us;
    uint32_t execution_us; // 最近周期从Begin到End的执行耗时us，不含等待。
    uint32_t max_execution_us;
    uint32_t max_jitter_us; // 开始间隔相对目标周期的最大绝对偏差us。
    uint32_t overruns;
    uint32_t heartbeat_ms; // 最近完成周期的HAL毫秒时间，供看门狗检查。
    uint32_t stack_margin_words; // 历史最低剩余栈，单位32位字，不是字节。
} TaskDiagnostics;

extern volatile TaskDiagnostics mc02_task_diagnostics[TASK_COUNT];
extern volatile uint32_t mc02_heap_free_bytes, mc02_heap_min_free_bytes;
extern const char mc02_firmware_version[], mc02_git_revision[];

void DiagnosticsTaskBegin(MC02Task task, uint32_t now_us, uint32_t period_us);
void DiagnosticsTaskEnd(MC02Task task, uint32_t now_us, uint32_t now_ms, uint32_t period_us);
