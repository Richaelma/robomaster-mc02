/**
 * @file rm_referee.h
 * @brief 裁判链路初始化和业务/诊断读取接口。
 * @details
 * 运行路径使用referee_data.h的显式赛季布局，旧referee_task/UI仅在reference-check中编译。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#ifndef RM_REFEREE_H
#define RM_REFEREE_H

#include "usart.h"
#include "referee_data.h"

void RefereeInit(UART_HandleTypeDef *referee_usart_handle);

typedef struct
{
    uint32_t valid_frames;
    uint32_t invalid_frames;
    uint32_t last_frame_ms;
    uint32_t protocol_version;
    uint32_t layout_errors;
    uint32_t uart_errors;
    uint16_t command;
    uint16_t payload_size;
    uint8_t online;
} RefereeDiagnostics;

// 串口收发与应用数据版本独立。可从任务或调试代码读取一致快照。
RefereeDiagnostics RefereeReadDiagnostics(void);
RefereeData RefereeReadData(void);

#endif // RM_REFEREE_H
