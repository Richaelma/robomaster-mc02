/**
 * @file test_vtm_operator.c
 * @brief 图传人工输入帧、CRC、模式和时效回归。
 * @details
 * 由tests/run_offline_tests.py选择编译执行，合成物理参数只在fixtures/；通过不代表实车已验收。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "bsp_usart.h"
#include "crc_ref.h"
#include "vtm_operator.h"

/* Synthetic payloads, with CRCs calculated from DJI's reflected UART wire format. */
static const uint8_t center_c[] = {
    0xA9, 0x53, 0x00, 0x04, 0x20, 0x00, 0x01, 0x08, 0x00, 0x08,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x8A, 0x99,
};
static const uint8_t normal_wa[] = {
    0xA9, 0x53, 0x00, 0x04, 0x20, 0x00, 0x01, 0x18, 0x00, 0x08,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x05, 0x80, 0xE2, 0x76,
};
static const uint8_t normal_d[] = {
    0xA9, 0x53, 0x00, 0x04, 0x20, 0x00, 0x01, 0x18, 0x00, 0x08,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0x00, 0x92, 0x42,
};
static const uint8_t normal_paused[] = {
    0xA9, 0x53, 0x00, 0x04, 0x20, 0x00, 0x01, 0x58, 0x00, 0x08,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x32, 0xDB,
};
static const uint8_t sport[] = {
    0xA9, 0x53, 0x00, 0x04, 0x20, 0x00, 0x01, 0x28, 0x00, 0x08,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3A, 0xB2,
};
static const uint8_t invalid_mode[] = {
    0xA9, 0x53, 0x00, 0x04, 0x20, 0x00, 0x01, 0x38, 0x00, 0x08,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xE2, 0xA7,
};
static const uint8_t invalid_stick[] = {
    0xA9, 0x53, 0x6B, 0x01, 0x20, 0x00, 0x01, 0x18, 0x00, 0x08,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0F, 0xA8,
};
static const uint8_t deflected[] = {
    0xA9, 0x53, 0x94, 0x06, 0x20, 0x00, 0x01, 0x18, 0x00, 0x08,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xB6, 0x97,
};

static USARTInstance uart;
static uint32_t tick_ms;
static uint32_t irq_mask;

USARTInstance *USARTRegister(USART_Init_Config_s *config)
{
    uart.usart_handle = config->usart_handle;
    uart.module_callback = config->module_callback;
    uart.recv_buff_size = config->recv_buff_size;
    return &uart;
}

uint32_t HAL_GetTick(void)
{
    return tick_ms;
}

uint32_t __get_PRIMASK(void)
{
    return irq_mask;
}

void __disable_irq(void)
{
    irq_mask = 1u;
}

void __set_PRIMASK(uint32_t mask)
{
    irq_mask = mask;
}

static void Receive(const uint8_t *bytes, uint16_t size)
{
    assert(size <= sizeof(uart.recv_buff));
    memcpy(uart.recv_buff, bytes, size);
    uart.recv_size = size;
    uart.module_callback();
}

static VtmOperatorSample_s ReadValidSample(void)
{
    VtmOperatorSample_s sample;
    assert(VtmOperatorRead(&sample));
    return sample;
}

static uint32_t ReadInvalidEpoch(void)
{
    VtmOperatorSample_s sample = {.paused = true, .sticks_neutral = true, .motion_keys = 0x0F};
    assert(!VtmOperatorRead(&sample));
    assert(!sample.paused && !sample.sticks_neutral && sample.motion_keys == 0u);
    return sample.epoch;
}

static void VerifyKeyboardFrames(const char *path)
{
    enum { KEYBOARD_FRAMES = 7 };
    uint8_t frames[KEYBOARD_FRAMES][sizeof(center_c)];
    FILE *file = fopen(path, "rb");
    assert(file != NULL);
    assert(fread(frames, sizeof(frames), 1u, file) == 1u);
    assert(fgetc(file) == EOF);
    fclose(file);

    Receive(frames[0], sizeof(frames[0]));
    VtmOperatorSample_s sample = ReadValidSample();
    assert(sample.mode == VTM_OPERATOR_MODE_C && sample.paused && sample.motion_keys == 0u);

    Receive(frames[1], sizeof(frames[1]));
    sample = ReadValidSample();
    assert(sample.mode == VTM_OPERATOR_MODE_C && !sample.paused && sample.sticks_neutral && sample.motion_keys == 0u);

    Receive(frames[2], sizeof(frames[2]));
    sample = ReadValidSample();
    assert(sample.mode == VTM_OPERATOR_MODE_C && sample.motion_keys == VTM_OPERATOR_KEY_W);

    Receive(frames[3], sizeof(frames[3]));
    sample = ReadValidSample();
    assert(sample.mode == VTM_OPERATOR_MODE_C && sample.motion_keys == 0u);

    Receive(frames[4], sizeof(frames[4]));
    sample = ReadValidSample();
    assert(sample.mode == VTM_OPERATOR_MODE_N && !sample.paused && sample.sticks_neutral && sample.motion_keys == 0u);
    uint32_t epoch = sample.epoch;

    Receive(frames[5], sizeof(frames[5]));
    sample = ReadValidSample();
    assert(sample.mode == VTM_OPERATOR_MODE_N && sample.epoch == epoch);
    assert(sample.motion_keys == (VTM_OPERATOR_KEY_W | VTM_OPERATOR_KEY_A | VTM_OPERATOR_KEY_Q | VTM_OPERATOR_KEY_E));

    Receive(frames[6], sizeof(frames[6]));
    sample = ReadValidSample();
    assert(sample.mode == VTM_OPERATOR_MODE_C && sample.paused && sample.motion_keys == 0u);
    assert(sample.epoch == epoch + 1u);
    puts("PC-generated VTM frames passed the MC02 parser");
}

int main(int argc, char **argv)
{
    UART_HandleTypeDef handle = {0};
    UART_HandleTypeDef other_handle = {0};
    assert(!VtmOperatorInit(NULL));
    assert(!VtmOperatorRead(NULL));
    assert(ReadInvalidEpoch() == 0u);
    assert(VtmOperatorInit(&handle));
    assert(VtmOperatorInit(&handle));
    assert(!VtmOperatorInit(&other_handle));
    assert(uart.recv_buff_size == 255u);

    Receive(center_c, 1u);
    assert(ReadInvalidEpoch() == 0u);
    Receive(center_c + 1u, 6u);
    tick_ms = 14u;
    Receive(center_c + 7u, sizeof(center_c) - 7u);
    VtmOperatorSample_s sample = ReadValidSample();
    assert(sample.mode == VTM_OPERATOR_MODE_C && sample.sticks_neutral && !sample.paused);

    uint8_t batch[sizeof(normal_wa) + sizeof(normal_d)];
    memcpy(batch, normal_wa, sizeof(normal_wa));
    memcpy(batch + sizeof(normal_wa), normal_d, sizeof(normal_d));
    Receive(batch, sizeof(batch));
    sample = ReadValidSample();
    assert(sample.mode == VTM_OPERATOR_MODE_N && sample.motion_keys == VTM_OPERATOR_KEY_D);

    uint8_t normal_qe[sizeof(normal_wa)];
    memcpy(normal_qe, normal_wa, sizeof(normal_qe));
    normal_qe[17] = VTM_OPERATOR_KEY_Q | VTM_OPERATOR_KEY_E;
    Append_CRC16_Check_Sum(normal_qe, sizeof(normal_qe));
    Receive(normal_qe, sizeof(normal_qe));
    assert(ReadValidSample().motion_keys == (VTM_OPERATOR_KEY_Q | VTM_OPERATOR_KEY_E));

    Receive(normal_wa, sizeof(normal_wa));
    sample = ReadValidSample();
    assert(sample.motion_keys == (VTM_OPERATOR_KEY_W | VTM_OPERATOR_KEY_A));
    uint32_t epoch = sample.epoch;
    memcpy(batch, normal_paused, sizeof(normal_paused));
    Receive(batch, sizeof(batch));
    sample = ReadValidSample();
    assert(!sample.paused && sample.motion_keys == VTM_OPERATOR_KEY_D && sample.epoch == ++epoch);
    Receive(normal_paused, sizeof(normal_paused));
    sample = ReadValidSample();
    assert(sample.paused && sample.epoch == ++epoch);
    Receive(sport, sizeof(sport));
    sample = ReadValidSample();
    assert(sample.mode == VTM_OPERATOR_MODE_S && sample.epoch == ++epoch);

    Receive(deflected, sizeof(deflected));
    assert(!ReadValidSample().sticks_neutral);
    Receive(invalid_stick, sizeof(invalid_stick));
    assert(ReadInvalidEpoch() == ++epoch);
    Receive(normal_d, sizeof(normal_d));
    Receive(invalid_mode, sizeof(invalid_mode));
    assert(ReadInvalidEpoch() == ++epoch);

    uint8_t bad_crc[sizeof(normal_d)];
    memcpy(bad_crc, normal_d, sizeof(bad_crc));
    bad_crc[19] = 0x9E;
    bad_crc[20] = 0xB1; /* Same payload with non-reflected CCITT-FALSE CRC. */
    Receive(normal_d, sizeof(normal_d));
    Receive(bad_crc, sizeof(bad_crc));
    assert(ReadInvalidEpoch() == ++epoch);
    Receive(normal_d, sizeof(normal_d));
    bad_crc[19] = normal_d[20];
    bad_crc[20] = normal_d[19];
    Receive(bad_crc, sizeof(bad_crc));
    assert(ReadInvalidEpoch() == ++epoch);

    Receive(normal_d, sizeof(normal_d));
    memcpy(batch, normal_d, sizeof(normal_d) - 1u);
    memcpy(batch + sizeof(normal_d) - 1u, normal_wa, sizeof(normal_wa));
    Receive(batch, sizeof(batch) - 1u);
    sample = ReadValidSample();
    assert(sample.motion_keys == (VTM_OPERATOR_KEY_W | VTM_OPERATOR_KEY_A) && sample.epoch == ++epoch);

    uint32_t before_wrap = UINT32_MAX - 50u;
    tick_ms = before_wrap;
    Receive(normal_d, sizeof(normal_d));
    epoch = ReadValidSample().epoch;
    tick_ms += 99u;
    assert(ReadValidSample().epoch == epoch);
    ++tick_ms;
    assert(ReadInvalidEpoch() == ++epoch);
    Receive(normal_d, sizeof(normal_d));
    assert(ReadValidSample().epoch == epoch);
    tick_ms += 100u;
    Receive(normal_d, sizeof(normal_d));
    assert(ReadValidSample().epoch == ++epoch);

    Receive(normal_d, 1u);
    tick_ms += 100u;
    Receive(normal_d + 1u, sizeof(normal_d) - 1u);
    assert(ReadInvalidEpoch() == ++epoch);
    Receive(normal_d, sizeof(normal_d));
    uart.recv_size = 0u;
    uart.module_callback();
    assert(ReadInvalidEpoch() == ++epoch);
    Receive(normal_d, sizeof(normal_d));
    uart.recv_size = 256u;
    uart.module_callback();
    assert(ReadInvalidEpoch() == ++epoch);

    irq_mask = 1u;
    assert(ReadInvalidEpoch() == epoch && irq_mask == 1u);
    irq_mask = 0u;
    assert(ReadInvalidEpoch() == epoch && irq_mask == 0u);

    // A UART error between task reads invalidates the old sample, even if a valid frame follows.
    Receive(normal_d, sizeof(normal_d));
    ++uart.error_count;
    Receive(normal_d, sizeof(normal_d));
    assert(ReadValidSample().epoch == ++epoch);

    Receive(normal_d, 3u);
    ++uart.error_count;
    assert(ReadInvalidEpoch() == ++epoch);
    Receive(normal_d + 3u, sizeof(normal_d) - 3u);
    assert(ReadInvalidEpoch() == epoch);

    if (argc == 2)
        VerifyKeyboardFrames(argv[1]);
    puts("VTM operator fixture tests passed");
    return 0;
}
