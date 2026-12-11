/**
 * @file test_chassis_drive.c
 * @brief 真实底盘、P630与CAN BSP链路的主机联锁回归。
 * @details
 * 由tests/run_offline_tests.py选择编译执行，合成物理参数只在fixtures/；通过不代表实车已验收。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "chassis.h"
#include "dji_motor.h"
#include "message_center.h"
#include "robot_def.h"

FDCAN_HandleTypeDef hfdcan1 = {.Init.StdFiltersNbr = 14};
FDCAN_HandleTypeDef hfdcan2 = {.Init.StdFiltersNbr = 14};
FDCAN_HandleTypeDef hfdcan3 = {.Init.StdFiltersNbr = 14};

static uint32_t time_ms, irq_mask;
static unsigned daemon_count, filter_count, published, sent, fifo_checks, clock_reads;
static bool fifo_free = true, enqueue_fails, command_ready, rx_ready, rx_read_fails, protected_tx;
static unsigned stop_during_pack;
static DaemonInstance daemons[4];
static Subscriber_t command_sub;
static Publisher_t feedback_pub;
static Chassis_Ctrl_Cmd_s command;
static Chassis_Upload_Data_s feedback;
static FDCAN_RxHeaderTypeDef rx_header;
static uint8_t rx_data[8];
static uint32_t feedback_ids[8];
static int16_t wheel_tx[4];

static void RequestWithSpeed(bool drive, bool clear_fault, float vx)
{
    command = (Chassis_Ctrl_Cmd_s){
        .drive_enabled = drive,
        .wheel_fault_clear = clear_fault,
        .chassis_mode = drive ? CHASSIS_NO_FOLLOW : CHASSIS_ZERO_FORCE,
        .vx = vx,
    };
    command_ready = true;
    ChassisTask();
}

static void Request(bool drive, bool clear_fault)
{
    RequestWithSpeed(drive, clear_fault, drive ? 80.0f : 0.0f);
}

uint32_t HAL_GetTick(void) { return time_ms; }
uint32_t __get_PRIMASK(void) { return irq_mask; }
void __disable_irq(void) { irq_mask = 1U; }
void __set_PRIMASK(uint32_t mask) { irq_mask = mask; }
void StubLog(const char *format, ...) { (void)format; }
float DWT_GetDeltaT(uint32_t *count)
{
    (void)count;
    if (stop_during_pack && --stop_during_pack == 0)
        Request(false, false);
    return 0.001f;
}
float DWT_GetTimeline_ms(void)
{
    ++clock_reads;
    return (float)time_ms;
}

DaemonInstance *DaemonRegister(Daemon_Init_Config_s *config)
{
    assert(daemon_count < sizeof(daemons) / sizeof(daemons[0]));
    DaemonInstance *daemon = &daemons[daemon_count++];
    daemon->reload_count = config->reload_count;
    daemon->temp_count = config->reload_count;
    return daemon;
}

void DaemonReload(DaemonInstance *daemon) { daemon->temp_count = daemon->reload_count; }

Subscriber_t *SubRegister(char *name, uint8_t size)
{
    assert(strcmp(name, "chassis_cmd") == 0 && size == sizeof(command));
    return &command_sub;
}

Publisher_t *PubRegister(char *name, uint8_t size)
{
    assert(strcmp(name, "chassis_feed") == 0 && size == sizeof(feedback));
    return &feedback_pub;
}

uint8_t SubGetMessage(Subscriber_t *subscriber, void *data)
{
    assert(subscriber == &command_sub);
    if (!command_ready)
        return 0;
    memcpy(data, &command, sizeof(command));
    command_ready = false;
    return 1;
}

uint8_t PubPushMessage(Publisher_t *publisher, void *data)
{
    assert(publisher == &feedback_pub && irq_mask == 0);
    memcpy(&feedback, data, sizeof(feedback));
    ++published;
    return 1;
}

int HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *can, const FDCAN_FilterTypeDef *filter)
{
    assert(can == &hfdcan1 && filter_count < sizeof(feedback_ids) / sizeof(feedback_ids[0]));
    assert(filter->FilterType == FDCAN_FILTER_DUAL && filter->IdType == FDCAN_STANDARD_ID);
    assert(filter->FilterID1 == filter->FilterID2);
    assert(filter->FilterConfig ==
           ((filter->FilterID1 & 1U) ? FDCAN_FILTER_TO_RXFIFO0 : FDCAN_FILTER_TO_RXFIFO1));
    feedback_ids[filter_count++] = filter->FilterID1;
    return HAL_OK;
}

int HAL_FDCAN_ConfigRxFifoOverwrite(FDCAN_HandleTypeDef *can, uint32_t fifo, uint32_t mode)
{
    (void)can;
    (void)fifo;
    (void)mode;
    return HAL_OK;
}

int HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *can, uint32_t non_matching_std,
                                  uint32_t non_matching_ext, uint32_t remote_std, uint32_t remote_ext)
{
    (void)can;
    assert(non_matching_std == FDCAN_REJECT && non_matching_ext == FDCAN_REJECT);
    assert(remote_std == FDCAN_REJECT_REMOTE && remote_ext == FDCAN_REJECT_REMOTE);
    return HAL_OK;
}

int HAL_FDCAN_Start(FDCAN_HandleTypeDef *can) { (void)can;     return HAL_OK;
}
int HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *can, uint32_t interrupts, uint32_t buffer)
{
    (void)can;
    (void)interrupts;
    (void)buffer;
    return HAL_OK;
}

uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *can)
{
    assert(can == &hfdcan1 && irq_mask == (uint32_t)protected_tx);
    ++fifo_checks;
    return fifo_free;
}

int HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *can, FDCAN_TxHeaderTypeDef *header, uint8_t *data)
{
    assert(can == &hfdcan1 && irq_mask == (uint32_t)protected_tx && fifo_free);
    assert(header->Identifier == 0x200 && header->IdType == FDCAN_STANDARD_ID);
    assert(header->TxFrameType == FDCAN_DATA_FRAME && header->DataLength == FDCAN_DLC_BYTES_8);
    assert(header->FDFormat == FDCAN_CLASSIC_CAN && header->BitRateSwitch == FDCAN_BRS_OFF);
    if (enqueue_fails)
        return HAL_ERROR;
    for (unsigned i = 0; i < 4; ++i)
        wheel_tx[i] = (int16_t)((data[i * 2] << 8) | data[i * 2 + 1]);
    ++sent;
    return HAL_OK;
}

uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *can, uint32_t fifo)
{
    assert(can == &hfdcan1);
    assert(fifo == ((rx_header.Identifier & 1U) ? FDCAN_RX_FIFO0 : FDCAN_RX_FIFO1));
    return rx_ready;
}

int HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *can, uint32_t fifo, FDCAN_RxHeaderTypeDef *header,
                           uint8_t *data)
{
    assert(HAL_FDCAN_GetRxFifoFillLevel(can, fifo) == 1);
    rx_ready = false;
    if (rx_read_fails)
        return HAL_ERROR;
    *header = rx_header;
    if ((header->DataLength >> 16) == 15u)
        memset(data, 0, 64u); // 模拟 HAL 在应用层校验前按 DLC 完整复制。
    memcpy(data, rx_data, sizeof(rx_data));
    return HAL_OK;
}

#if !MC02_CHASSIS_PROFILE_CONFIRMED || MC02_CHASSIS_MAX_CURRENT_COMMAND != 0
static void Receive(unsigned index, uint32_t dlc, const uint8_t data[8])
{
    assert(index < filter_count && irq_mask == 0 && !rx_ready);
    rx_header = (FDCAN_RxHeaderTypeDef){
        .Identifier = feedback_ids[index],
        .IdType = FDCAN_STANDARD_ID,
        .RxFrameType = FDCAN_DATA_FRAME,
        .DataLength = dlc,
    };
    memcpy(rx_data, data, sizeof(rx_data));
    rx_ready = true;
    if (rx_header.Identifier & 1U)
        HAL_FDCAN_RxFifo0Callback(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    else
        HAL_FDCAN_RxFifo1Callback(&hfdcan1, FDCAN_IT_RX_FIFO1_NEW_MESSAGE);
    assert(!rx_ready);
}

#if !MC02_CHASSIS_FEEDBACK_ONLY
static void ExpectOutput(int16_t v1, int16_t v2, int16_t v3, int16_t v4)
{
    const unsigned sent_before = sent;
    DJIMotorControl();
    assert(sent == sent_before + 1 && irq_mask == 0);
    assert(wheel_tx[0] == v1 && wheel_tx[1] == v2 && wheel_tx[2] == v3 && wheel_tx[3] == v4);
}
#endif
#endif

#if MC02_CHASSIS_PROFILE_CONFIRMED && MC02_CHASSIS_MAX_CURRENT_COMMAND == 0
static void TestUnconfiguredProfile(void)
{
    // 误开确认开关时，未填写的实车参数仍必须阻止电机注册和发送。
    DJIMotorControl();
    assert(filter_count == 0 && sent == 0 && fifo_checks == 0);
}
#elif MC02_CHASSIS_PROFILE_CONFIRMED
static const uint8_t healthy_frame[8] = {0};

static void ReceiveHealthyWheels(unsigned first, unsigned last)
{
    for (unsigned i = first; i < last; ++i)
        Receive(i, FDCAN_DLC_BYTES_8, healthy_frame);
}

static void Rearm(void)
{
    Request(false, true);
    assert(!feedback.wheel_fault_latched);
    ExpectOutput(0, 0, 0, 0);
    Request(true, false);
    ExpectOutput(-80, -80, -80, -80);
}

static void AccumulateWheelIntegral(void)
{
    for (unsigned i = 0; i < 6; ++i)
    {
        ++time_ms;
        DJIMotorControl();
    }
    assert(wheel_tx[0] < -7);
}

static void CheckFaultRearmRestartsIntegral(float speed_mm_s)
{
    ExpectOutput(0, 0, 0, 0);
    ReceiveHealthyWheels(0, 4);
    RequestWithSpeed(true, false, speed_mm_s);
    assert(feedback.wheel_fault_latched);
    ExpectOutput(0, 0, 0, 0);
    Request(false, true);
    RequestWithSpeed(true, false, speed_mm_s);
    ExpectOutput(-7, -7, -7, -7);
}

static void TestWheelIntegralReset(void)
{
    // 小指令避开输出饱和，实际运行速度环并积累积分。
    const float debug_speed_mm_s = 4.0f;
    ReceiveHealthyWheels(0, 4);
    Request(false, true);
    ExpectOutput(0, 0, 0, 0);
    RequestWithSpeed(true, false, debug_speed_mm_s);
    ExpectOutput(-7, -7, -7, -7);
    AccumulateWheelIntegral();

    // 停止及再次运行可能落在同一个电机控制周期内。
    Request(false, false);
    RequestWithSpeed(true, false, debug_speed_mm_s);
    ExpectOutput(-7, -7, -7, -7);
    AccumulateWheelIntegral();

    const uint8_t fault_frame[8] = {[7] = 7};
    Receive(0, FDCAN_DLC_BYTES_8, fault_frame);
    CheckFaultRearmRestartsIntegral(debug_speed_mm_s);

    AccumulateWheelIntegral();
    // 只让第一只轮反馈过期，控制参考仍然有效。
    time_ms += MC02_CHASSIS_FEEDBACK_TIMEOUT_MS;
    ReceiveHealthyWheels(1, 4);
    CheckFaultRearmRestartsIntegral(debug_speed_mm_s);
}

static void TestConfirmedProfile(void)
{
    protected_tx = true;
    assert(filter_count == 4);
    assert(feedback_ids[0] == 0x201 && feedback_ids[1] == 0x202);
    assert(feedback_ids[2] == 0x204 && feedback_ids[3] == 0x203);
    ExpectOutput(0, 0, 0, 0);

    time_ms = 1;
    Receive(0, FDCAN_DLC_BYTES_7, healthy_frame);
    Receive(0, 15u << 16, healthy_frame);
    Receive(1, FDCAN_DLC_BYTES_8, (uint8_t[8]){0x20});
    ReceiveHealthyWheels(2, 4);
    Request(false, true);
    assert(feedback.wheel_online_mask == 0x0c && feedback.wheel_fault_latched);

    ReceiveHealthyWheels(0, 2);
    Request(true, false);
    assert(feedback.wheel_online_mask == 0x0f && feedback.wheel_fault_latched);
    ExpectOutput(0, 0, 0, 0);
    Rearm();

    /* Check an active ESC fault, then an ESC fault that clears before the chassis task observes it. */
    const uint8_t fault_frame[8] = {[7] = 7};
    Receive(2, FDCAN_DLC_BYTES_8, fault_frame);
    ExpectOutput(0, 0, 0, 0);
    Request(false, true);
    assert(feedback.wheel_online_mask == 0x0b && feedback.wheel_fault_latched);
    ReceiveHealthyWheels(2, 3);
    Request(true, false);
    assert(feedback.wheel_online_mask == 0x0f && feedback.wheel_fault_latched);
    Rearm();
    Receive(0, FDCAN_DLC_BYTES_8, fault_frame);
    ReceiveHealthyWheels(0, 1);
    ExpectOutput(0, 0, 0, 0);
    Request(true, false);
    assert(feedback.wheel_online_mask == 0x0f && feedback.wheel_fault_latched);
    Rearm();

    time_ms = 20;
    /* Wheel 0's previous frame is still in the BSP buffers when this HAL read fails. */
    rx_read_fails = true;
    Receive(0, FDCAN_DLC_BYTES_8, healthy_frame);
    rx_read_fails = false;
    ReceiveHealthyWheels(1, 4);
    time_ms = 21;
    ExpectOutput(0, 0, 0, 0);
    time_ms = 22;
    ReceiveHealthyWheels(0, 1);
    Request(true, false);
    assert(feedback.wheel_online_mask == 0x0f && feedback.wheel_fault_latched);
    ExpectOutput(0, 0, 0, 0);
    Rearm();

    for (time_ms = 27; time_ms < 52; time_ms += 5)
        ReceiveHealthyWheels(0, 4);
    ExpectOutput(0, 0, 0, 0);
    Request(true, false);
    assert(feedback.wheel_fault_latched);
    Rearm();

    ChassisTask();
    ExpectOutput(0, 0, 0, 0);
    Request(true, false);
    stop_during_pack = 2;
    ExpectOutput(0, 0, 0, 0);
    assert(stop_during_pack == 0);

    /* The real BSP checks the FIFO once without reading the busy-wait clock. */
    for (unsigned failure = 0; failure < 2; ++failure)
    {
        Request(true, false);
        ExpectOutput(-80, -80, -80, -80);
        const unsigned sent_before = sent;
        const unsigned checks_before = fifo_checks;
        fifo_free = failure != 0;
        enqueue_fails = failure != 0;
        DJIMotorControl();
        assert(sent == sent_before && fifo_checks == checks_before + 1 && irq_mask == 0);
        fifo_free = true;
        enqueue_fails = false;
        ExpectOutput(0, 0, 0, 0);
        Request(true, false);
        assert(feedback.wheel_fault_latched);
        Rearm();
    }
    assert(clock_reads == 0);
    // A brief bus-off that recovers before the feedback deadline still requires manual rearm.
    ++mc02_can_diagnostics[0].bus_off_events;
    ExpectOutput(0, 0, 0, 0);
    Request(true, false);
    assert(feedback.wheel_fault_latched);
    ReceiveHealthyWheels(0, 4);
    Rearm();
    TestWheelIntegralReset();
}
#elif MC02_CHASSIS_FEEDBACK_ONLY
extern DJIMotorInstance *mc02_p630_feedback_by_id[8];
extern volatile uint8_t mc02_p630_healthy_ids;

static void TestFeedbackOnly(void)
{
    const uint8_t healthy_frame[8] = {0x12, 0x34, 0xff, 0xfd, 0xff, 0x9c, 0xfd, 0};
    const uint8_t fault_frame[8] = {[7] = 7};
    assert(filter_count == 8 && daemon_count == 0);
    for (unsigned index = 0; index < filter_count; ++index)
        assert(feedback_ids[index] == 0x201 + index);

    Receive(0, FDCAN_DLC_BYTES_7, healthy_frame);
    Receive(1, FDCAN_DLC_BYTES_8, fault_frame);
    Receive(7, FDCAN_DLC_BYTES_8, healthy_frame);
    Request(false, true);
    DJIMotorControl();
    Request(true, false);
    DJIMotorControl();
    assert(mc02_p630_healthy_ids == 0x80);
    assert(mc02_p630_feedback_by_id[1]->esc_fault_code == 7);
    assert(mc02_p630_feedback_by_id[7]->measure.ecd == 0x1234);
    assert(mc02_p630_feedback_by_id[7]->measure.temperature == -3);
    assert(feedback.wheel_fault_latched && sent == 0 && fifo_checks == 0);

    time_ms += MC02_CHASSIS_FEEDBACK_TIMEOUT_MS;
    ChassisTask();
    assert(mc02_p630_healthy_ids == 0);
}
#else
static void TestDefaultAndFeedbackFormats(void)
{
    DJIMotorControl();
    assert(filter_count == 0 && sent == 0 && fifo_checks == 0);

    Motor_Init_Config_s config = {
        .motor_type = M3508,
        .can_init_config = {.can_handle = &hfdcan1, .tx_id = 1},
    };
    DJIMotorInstance *legacy = DJIMotorInit(&config);
    assert(legacy && legacy->stop_flag == MOTOR_STOP);
    DJIMotorEnable(legacy);
    assert(legacy != NULL);
    DJIMotorSetRef(legacy, 123.0f);
    ExpectOutput(123, 0, 0, 0);
    assert(clock_reads == 1 && fifo_checks == 1);

    config.can_init_config.tx_id = 2;
    DJIMotorInstance *c620 = DJIMotorInitWheel(&config, 80, 20, 30);
    config.can_init_config.tx_id = 3;
    DJIMotorInstance *p630 = DJIMotorInitP630Wheel(&config, 80, 20, 30);
    assert(c620 != NULL && p630 != NULL);
    assert(!DJIMotorFeedbackOnline(c620) && !DJIMotorFeedbackOnline(p630));

    const uint8_t frame[8] = {0x12, 0x34, 0xff, 0xfd, 0xff, 0x9c, 0xfd, 7};
    Receive(1, FDCAN_DLC_BYTES_8, frame);
    Receive(2, FDCAN_DLC_BYTES_8, frame);
    assert(c620->measure.temperature == 253 && DJIMotorFeedbackOnline(c620));
    assert(p630->measure.temperature == -3 && p630->esc_fault_code == 7);
    assert(p630->measure.ecd == 0x1234 && p630->measure.speed_aps < 0 && p630->measure.real_current < 0);
    assert(!DJIMotorFeedbackOnline(p630));
    __disable_irq();
    assert(!DJIMotorTakeDriveFault(c620));
    assert(DJIMotorTakeDriveFault(p630));
    __set_PRIMASK(0);
    Receive(2, FDCAN_DLC_BYTES_8, (uint8_t[8]){0});
    assert(DJIMotorFeedbackOnline(p630) && p630->esc_fault_code == 0);
}
#endif

int main(void)
{
    ChassisInit();
    Request(true, false);
    assert(published == 1 && feedback.wheel_online_mask == 0 && feedback.wheel_fault_latched);
#if MC02_CHASSIS_PROFILE_CONFIRMED && MC02_CHASSIS_MAX_CURRENT_COMMAND == 0
    TestUnconfiguredProfile();
    puts("Unconfigured chassis profile remained inhibited");
#elif MC02_CHASSIS_PROFILE_CONFIRMED
    TestConfirmedProfile();
    puts("Synthetic chassis profile, CAN group and P630 fault interlocks passed");
#elif MC02_CHASSIS_FEEDBACK_ONLY
    TestFeedbackOnly();
    puts("P630 feedback-only build received frames without CAN transmit requests");
#else
    TestDefaultAndFeedbackFormats();
    puts("Default chassis stayed passive and legacy/P630 feedback formats passed");
#endif
    return 0;
}

int HAL_FDCAN_Stop(FDCAN_HandleTypeDef *can) { (void)can; return HAL_OK; }
int HAL_FDCAN_GetErrorCounters(FDCAN_HandleTypeDef *can, FDCAN_ErrorCountersTypeDef *counters)
{
    (void)can;
    *counters = (FDCAN_ErrorCountersTypeDef){0};
    return HAL_OK;
}

int HAL_FDCAN_GetProtocolStatus(FDCAN_HandleTypeDef *can, FDCAN_ProtocolStatusTypeDef *status)
{ (void)can; status->BusOff = 0; return HAL_OK; }

int HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *can, uint32_t buffers)
{ (void)can; (void)buffers; return HAL_OK; }
