#include "robot_task.h"
#include "robot.h"
#include "robot_def.h"
#include "cmsis_os.h"
#include "task.h"
#include "ins_task.h"
#include "motor_task.h"
#include "dji_motor.h"
#include "master_process.h"
#include "rm_referee.h"
#include "daemon.h"
#include "buzzer.h"
#include "bsp_dwt.h"
#include "bsp_can.h"
#include "bsp_usart.h"
#include "diagnostics.h"
#include "safety.h"
#include "chassis.h"
#include "robot_cmd.h"
#include "bsp_log.h"

static osThreadId task_handles[TASK_COUNT];
static IWDG_HandleTypeDef watchdog = {.Instance = IWDG1,
    .Init = {.Prescaler = IWDG_PRESCALER_64, .Reload = 4095, .Window = IWDG_WINDOW_DISABLE}};
volatile RefereeDiagnostics mc02_referee_diagnostics;
volatile uint8_t mc02_watchdog_started;

static uint32_t NowUs(void) { return (uint32_t)DWT_GetTimeline_us(); }

static void EndPeriod(MC02Task task, TickType_t *wake, uint32_t period_ms)
{
    DiagnosticsTaskEnd(task, NowUs(), HAL_GetTick(), period_ms * 1000u);
    // Skip missed releases to avoid a burst of obsolete work after a delay.
    if ((TickType_t)(xTaskGetTickCount() - *wake) > pdMS_TO_TICKS(period_ms))
        *wake = xTaskGetTickCount();
    vTaskDelayUntil(wake, pdMS_TO_TICKS(period_ms));
}

static void StartINS(void const *argument)
{
    (void)argument;
    INS_Init();
    TickType_t wake = xTaskGetTickCount();
    for (;;)
    {
        DiagnosticsTaskBegin(TASK_INS, NowUs(), MC02_INS_TASK_DELAY_MS * 1000u);
        INS_Task();
        EndPeriod(TASK_INS, &wake, MC02_INS_TASK_DELAY_MS);
    }
}

static void StartMotor(void const *argument)
{
    (void)argument;
    TickType_t wake = xTaskGetTickCount();
    for (;;)
    {
        DiagnosticsTaskBegin(TASK_MOTOR, NowUs(), MC02_MOTOR_TASK_DELAY_MS * 1000u);
        MotorControlTask();
        EndPeriod(TASK_MOTOR, &wake, MC02_MOTOR_TASK_DELAY_MS);
    }
}

static void StartRobot(void const *argument)
{
    (void)argument;
    TickType_t wake = xTaskGetTickCount();
    for (;;)
    {
        DiagnosticsTaskBegin(TASK_ROBOT, NowUs(), MC02_ROBOT_TASK_DELAY_MS * 1000u);
        RobotTask();
        EndPeriod(TASK_ROBOT, &wake, MC02_ROBOT_TASK_DELAY_MS);
    }
}

static void CheckWatchdog(uint32_t now)
{
    if (now < 2000u)
        return;
    const bool healthy = mc02_task_diagnostics[TASK_MOTOR].cycles != 0 &&
        mc02_task_diagnostics[TASK_ROBOT].cycles != 0 &&
        (uint32_t)(now - mc02_task_diagnostics[TASK_MOTOR].heartbeat_ms) < 100u &&
        (uint32_t)(now - mc02_task_diagnostics[TASK_ROBOT].heartbeat_ms) < 100u;
    if (!healthy && !(mc02_safety.critical_faults & SAFETY_FAULT_WATCHDOG))
    {
        SafetyLatchCritical(SAFETY_FAULT_WATCHDOG);
        DJIMotorEmergencyStop();
    }
    if (!mc02_watchdog_started)
    {
        mc02_watchdog_started = 1;
        if (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk)
            __HAL_DBGMCU_FREEZE_IWDG1();
        if (HAL_IWDG_Init(&watchdog) != HAL_OK)
            SafetyLatchCritical(SAFETY_FAULT_WATCHDOG);
    }
    if (healthy && SafetySystemReady())
        HAL_IWDG_Refresh(&watchdog);
}

static void StartSafety(void const *argument)
{
    (void)argument;
    BuzzerInit();
    TickType_t wake = xTaskGetTickCount();
    uint32_t diagnostics_at = 0;
    for (;;)
    {
        DiagnosticsTaskBegin(TASK_SAFETY, NowUs(), MC02_DAEMON_TASK_DELAY_MS * 1000u);
        CANServiceTask();
        DaemonTask();
        BuzzerTask();
        MotorFeedbackTask();
        const uint32_t now = HAL_GetTick();
        CheckWatchdog(now);
        if ((uint32_t)(now - diagnostics_at) >= 1000u)
        {
            diagnostics_at = now;
            mc02_referee_diagnostics = RefereeReadDiagnostics();
            mc02_heap_free_bytes = xPortGetFreeHeapSize();
            mc02_heap_min_free_bytes = xPortGetMinimumEverFreeHeapSize();
#if MC02_DEBUG_RTT
            LOGINFO("[MC02] faults=%lu wheels=%u heap=%lu min=%lu",
                (unsigned long)mc02_safety.critical_faults, mc02_safety.wheel_online_mask,
                (unsigned long)mc02_heap_free_bytes, (unsigned long)mc02_heap_min_free_bytes);
#endif
            for (unsigned i = 0; i < TASK_COUNT; ++i)
                if (task_handles[i])
                    mc02_task_diagnostics[i].stack_margin_words = uxTaskGetStackHighWaterMark(task_handles[i]);
        }
        EndPeriod(TASK_SAFETY, &wake, MC02_DAEMON_TASK_DELAY_MS);
    }
}

static void StartTelemetry(void const *argument)
{
    (void)argument;
    TickType_t wake = xTaskGetTickCount();
    uint32_t diagnostics_at = 0, sequence = 0;
    for (;;)
    {
        DiagnosticsTaskBegin(TASK_TELEMETRY, NowUs(), MC02_TELEMETRY_TASK_DELAY_MS * 1000u);
        const uint32_t now = HAL_GetTick();
        if ((uint32_t)(now - diagnostics_at) >= MC02_DIAGNOSTIC_USB_INTERVAL_MS)
        {
            diagnostics_at = now;
            INS_Snapshot ins;
            const bool ins_valid = INSReadSnapshot(&ins, now);
            const UsbDiagnostics usb = MasterMachineReadUsbDiagnostics();
            MC02DiagnosticData data = {
                .timestamp_ms = now, .sequence = sequence++,
                .validity = (ins_valid ? MC02_DIAGNOSTIC_INS_VALID : 0) |
                    (ChassisConfigurationValid() ? MC02_DIAGNOSTIC_CHASSIS_CONFIGURED : 0) |
                    (RobotCMDOnline() ? MC02_DIAGNOSTIC_OPERATOR_ONLINE : 0) |
                    (ins.installation_confirmed ? MC02_DIAGNOSTIC_IMU_MOUNT_CONFIRMED : 0) |
                    (mc02_referee_diagnostics.online ? MC02_DIAGNOSTIC_REFEREE_ONLINE : 0),
                .faults = mc02_safety.critical_faults | (mc02_safety.wheel_fault_latched ? 0x80000000u : 0),
                .imu_errors = ins.spi_errors + ins.rejected_samples,
                .usb_dropped = usb.busy_skips + usb.disconnected_skips + usb.tx_errors,
                .uart_errors = USARTReadErrorCount(),
            };
            for (unsigned i = 0; i < DEVICE_CAN_CNT; ++i)
                data.can_errors += mc02_can_diagnostics[i].tx_errors + mc02_can_diagnostics[i].rx_errors +
                                   mc02_can_diagnostics[i].bus_off_events;
            MasterMachineTrySendDiagnostics(&data);
        }
        else
            VisionSend();
        EndPeriod(TASK_TELEMETRY, &wake, MC02_TELEMETRY_TASK_DELAY_MS);
    }
}

void OSTaskInit(void)
{
    osThreadDef(instask, StartINS, osPriorityAboveNormal, 0, 1024);
    osThreadDef(motortask, StartMotor, osPriorityNormal, 0, 384);
    osThreadDef(robottask, StartRobot, osPriorityNormal, 0, 512);
    osThreadDef(safetytask, StartSafety, osPriorityNormal, 0, 384);
    osThreadDef(telemetrytask, StartTelemetry, osPriorityBelowNormal, 0, 384);
    task_handles[TASK_INS] = osThreadCreate(osThread(instask), NULL);
    task_handles[TASK_MOTOR] = osThreadCreate(osThread(motortask), NULL);
    task_handles[TASK_ROBOT] = osThreadCreate(osThread(robottask), NULL);
    task_handles[TASK_SAFETY] = osThreadCreate(osThread(safetytask), NULL);
    task_handles[TASK_TELEMETRY] = osThreadCreate(osThread(telemetrytask), NULL);
    for (unsigned i = 0; i < TASK_COUNT; ++i)
        if (task_handles[i] == NULL)
            SafetyLatchCritical(SAFETY_FAULT_TASK_CREATION);
}

void MC02RtosFatal(uint32_t fault)
{
    taskDISABLE_INTERRUPTS();
    SafetyLatchCritical(fault);
    DJIMotorEmergencyStop();
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13 | GPIO_PIN_14, GPIO_PIN_RESET);
    if (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk)
        __BKPT(0);
    for (;;)
        __NOP();
}

void vApplicationMallocFailedHook(void) { MC02RtosFatal(SAFETY_FAULT_ALLOCATION); }
void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    (void)name;
    MC02RtosFatal(SAFETY_FAULT_STACK);
}
