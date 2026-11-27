/**
 * @file rm_referee.c
 * @author kidneygood
 * @copyright Copyright (c) 2022
 */

#include "rm_referee.h"

#include <string.h>

#include "cmsis_os.h"
#include "referee_stream.h"

#define RE_RX_BUFFER_SIZE 255u

static USARTInstance *referee_usart_instance;
static RefereeStream stream;
static referee_info_t referee_info;
static uint32_t last_byte_ms;
static uint32_t last_frame_ms;
static uint16_t last_payload_size;
static uint8_t received_frame;

#ifndef ONE_BOARD
// Only the legacy split-board UI consumes these old application layouts.
static void StoreLegacyData(uint16_t command, const uint8_t *data, uint16_t size)
{
#define STORE_FRAME(id, field) \
    case id: \
        if (size == sizeof(referee_info.field)) \
            memcpy(&referee_info.field, data, size); \
        break

    switch (command)
    {
        STORE_FRAME(ID_game_state, GameState);
        STORE_FRAME(ID_game_result, GameResult);
        STORE_FRAME(ID_game_robot_survivors, GameRobotHP);
        STORE_FRAME(ID_event_data, EventData);
        STORE_FRAME(ID_supply_projectile_action, SupplyProjectileAction);
        STORE_FRAME(ID_game_robot_state, GameRobotState);
        STORE_FRAME(ID_power_heat_data, PowerHeatData);
        STORE_FRAME(ID_game_robot_pos, GameRobotPos);
        STORE_FRAME(ID_buff_musk, BuffMusk);
        STORE_FRAME(ID_aerial_robot_energy, AerialRobotEnergy);
        STORE_FRAME(ID_robot_hurt, RobotHurt);
        STORE_FRAME(ID_shoot_data, ShootData);
        STORE_FRAME(ID_student_interactive, ReceiveData);
    }
#undef STORE_FRAME
}
#endif

static void ConsumeFrame(const uint8_t *frame, uint16_t size)
{
    memcpy(&referee_info.FrameHeader, frame, REFEREE_FRAME_HEADER_SIZE);
    referee_info.CmdID = (uint16_t)(frame[5] | ((uint16_t)frame[6] << 8));
    last_frame_ms = HAL_GetTick();
    last_payload_size = size;
    received_frame = 1;
#ifndef ONE_BOARD
    StoreLegacyData(referee_info.CmdID, frame + REFEREE_FRAME_DATA_OFFSET, size);
#endif
}

static void RefereeRxCallback(void)
{
    if (!referee_usart_instance || !referee_usart_instance->recv_size)
        return;

    uint32_t now = HAL_GetTick();
    if (stream.size && (uint32_t)(now - last_byte_ms) > MC02_REFEREE_TIMEOUT_MS)
    {
        stream.size = 0;
        ++stream.invalid_frames;
    }
    last_byte_ms = now;
    RefereeStreamFeed(&stream, referee_usart_instance->recv_buff, referee_usart_instance->recv_size,
                      ConsumeFrame);
}

referee_info_t *RefereeInit(UART_HandleTypeDef *referee_usart_handle)
{
    USART_Init_Config_s conf = {
        .module_callback = RefereeRxCallback,
        .usart_handle = referee_usart_handle,
        .recv_buff_size = RE_RX_BUFFER_SIZE,
    };
    referee_usart_instance = USARTRegister(&conf);
    return &referee_info;
}

RefereeDiagnostics RefereeReadDiagnostics(void)
{
    uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();
    RefereeDiagnostics diagnostics = {
        .valid_frames = stream.valid_frames,
        .invalid_frames = stream.invalid_frames,
        .last_frame_ms = last_frame_ms,
        .command = referee_info.CmdID,
        .payload_size = last_payload_size,
        .online = received_frame && (uint32_t)(HAL_GetTick() - last_frame_ms) <= MC02_REFEREE_TIMEOUT_MS,
    };
    __set_PRIMASK(interrupt_mask);
    return diagnostics;
}

void RefereeSend(uint8_t *send, uint16_t tx_len)
{
#ifndef ONE_BOARD
    if (referee_usart_instance)
    {
        USARTSend(referee_usart_instance, send, tx_len, USART_TRANSFER_DMA);
        osDelay(115);
    }
#else
    (void)send;
    (void)tx_len;
#endif
}
