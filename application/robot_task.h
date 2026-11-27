/* 注意该文件应只用于任务初始化,只能被robot.c包含*/
#pragma once

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

#include "robot.h"
#include "robot_def.h"
#include "ins_task.h"
#include "motor_task.h"
#include "referee_task.h"
#include "rm_referee.h"
#include "master_process.h"
#include "daemon.h"
#include "HT04.h"
#include "buzzer.h"

#include "bsp_log.h"

osThreadId insTaskHandle;
osThreadId robotTaskHandle;
osThreadId motorTaskHandle;
osThreadId daemonTaskHandle;
#ifndef ONE_BOARD
osThreadId uiTaskHandle;
#else
volatile RefereeDiagnostics mc02_referee_diagnostics;
#if MC02_DEBUG_RTT
volatile UBaseType_t mc02_ins_stack_margin_words;
volatile UBaseType_t mc02_motor_stack_margin_words;
volatile UBaseType_t mc02_robot_stack_margin_words;
volatile UBaseType_t mc02_daemon_stack_margin_words;
#endif
#endif

void StartINSTASK(void const *argument);
void StartMOTORTASK(void const *argument);
void StartDAEMONTASK(void const *argument);
void StartROBOTTASK(void const *argument);
#ifndef ONE_BOARD
void StartUITASK(void const *argument);
#endif

/**
 * @brief 初始化机器人任务,所有持续运行的任务都在这里初始化
 *
 */
void OSTaskInit()
{
    osThreadDef(instask, StartINSTASK, osPriorityAboveNormal, 0, 1024);
    insTaskHandle = osThreadCreate(osThread(instask), NULL); // 由于是阻塞读取传感器,为姿态解算设置较高优先级,确保以1khz的频率执行
    // // 后续修改为读取传感器数据准备好的中断处理,

    osThreadDef(motortask, StartMOTORTASK, osPriorityNormal, 0, 256);
    motorTaskHandle = osThreadCreate(osThread(motortask), NULL);

    osThreadDef(daemontask, StartDAEMONTASK, osPriorityNormal, 0, 128);
    daemonTaskHandle = osThreadCreate(osThread(daemontask), NULL);

    osThreadDef(robottask, StartROBOTTASK, osPriorityNormal, 0, 1024);
    robotTaskHandle = osThreadCreate(osThread(robottask), NULL);

#ifndef ONE_BOARD
    osThreadDef(uitask, StartUITASK, osPriorityNormal, 0, 512);
    uiTaskHandle = osThreadCreate(osThread(uitask), NULL);

    HTMotorControlInit(); // 没有注册HT电机则不会执行
#endif
}

__attribute__((noreturn)) void StartINSTASK(void const *argument)
{
    static float ins_start;
    static float ins_dt;
    INS_Init(); // 确保BMI088被正确初始化.
    LOGINFO("[freeRTOS] INS Task Start");
    for (;;)
    {
        // 1kHz
        ins_start = DWT_GetTimeline_ms();
        INS_Task();
        ins_dt = DWT_GetTimeline_ms() - ins_start;
        if (ins_dt > MC02_INS_TASK_DELAY_MS)
            LOGERROR("[freeRTOS] INS task time %u us", (unsigned)(ins_dt * 1000.0f));
        VisionSend(); // 解算完成后发送视觉数据,但是当前的实现不太优雅,后续若添加硬件触发需要重新考虑结构的组织
        osDelay(MC02_INS_TASK_DELAY_MS);
    }
}

__attribute__((noreturn)) void StartMOTORTASK(void const *argument)
{
    static float motor_dt;
    static float motor_start;
    LOGINFO("[freeRTOS] MOTOR Task Start");
    for (;;)
    {
        motor_start = DWT_GetTimeline_ms();
        MotorControlTask();
        motor_dt = DWT_GetTimeline_ms() - motor_start;
        if (motor_dt > MC02_MOTOR_TASK_DELAY_MS)
            LOGERROR("[freeRTOS] Motor task time %u us", (unsigned)(motor_dt * 1000.0f));
        osDelay(MC02_MOTOR_TASK_DELAY_MS);
    }
}

__attribute__((noreturn)) void StartDAEMONTASK(void const *argument)
{
    static float daemon_dt;
    static float daemon_start;
#ifdef ONE_BOARD
    uint32_t diagnostics_at = HAL_GetTick();
#endif
    BuzzerInit();
    LOGINFO("[freeRTOS] Daemon Task Start");
    for (;;)
    {
        // 100Hz
        daemon_start = DWT_GetTimeline_ms();
        DaemonTask();
        BuzzerTask();
#ifdef ONE_BOARD
        uint32_t now = HAL_GetTick();
        if ((uint32_t)(now - diagnostics_at) >= 1000u)
        {
            diagnostics_at = now;
            RefereeDiagnostics status = RefereeReadDiagnostics();
            mc02_referee_diagnostics = status;
#if MC02_DEBUG_RTT
            if (insTaskHandle)
                mc02_ins_stack_margin_words = uxTaskGetStackHighWaterMark(insTaskHandle);
            if (motorTaskHandle)
                mc02_motor_stack_margin_words = uxTaskGetStackHighWaterMark(motorTaskHandle);
            if (robotTaskHandle)
                mc02_robot_stack_margin_words = uxTaskGetStackHighWaterMark(robotTaskHandle);
            mc02_daemon_stack_margin_words = uxTaskGetStackHighWaterMark(NULL);
            LOGINFO("[referee] online=%u valid=%u invalid=%u cmd=0x%04x length=%u",
                    (unsigned)status.online, (unsigned)status.valid_frames,
                    (unsigned)status.invalid_frames, (unsigned)status.command,
                    (unsigned)status.payload_size);
#endif
        }
#endif
        daemon_dt = DWT_GetTimeline_ms() - daemon_start;
        if (daemon_dt > MC02_DAEMON_TASK_DELAY_MS)
            LOGERROR("[freeRTOS] Daemon task time %u us", (unsigned)(daemon_dt * 1000.0f));
        osDelay(MC02_DAEMON_TASK_DELAY_MS);
    }
}

__attribute__((noreturn)) void StartROBOTTASK(void const *argument)
{
    static float robot_dt;
    static float robot_start;
    LOGINFO("[freeRTOS] ROBOT core Task Start");
    // 200Hz-500Hz,若有额外的控制任务如平衡步兵可能需要提升至1kHz
    for (;;)
    {
        robot_start = DWT_GetTimeline_ms();
        RobotTask();
        robot_dt = DWT_GetTimeline_ms() - robot_start;
        if (robot_dt > MC02_ROBOT_TASK_DELAY_MS)
            LOGERROR("[freeRTOS] Robot task time %u us", (unsigned)(robot_dt * 1000.0f));
        osDelay(MC02_ROBOT_TASK_DELAY_MS);
    }
}

#ifndef ONE_BOARD
__attribute__((noreturn)) void StartUITASK(void const *argument)
{
    LOGINFO("[freeRTOS] UI Task Start");
    MyUIInit();
    LOGINFO("[freeRTOS] UI Init Done, communication with ref has established");
    for (;;)
    {
        // 每给裁判系统发送一包数据会挂起一次,详见UITask函数的refereeSend()
        UITask();
        osDelay(1); // 即使没有任何UI需要刷新,也挂起一次,防止卡在UITask中无法切换
    }
}
#endif
