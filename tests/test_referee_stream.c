/**
 * @file test_referee_stream.c
 * @brief 裁判流分包、粘包、CRC和重同步回归。
 * @details
 * 由tests/run_offline_tests.py选择编译执行，合成物理参数只在fixtures/；通过不代表实车已验收。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "crc_ref.h"
#include "referee_stream.h"

static uint16_t sizes[8];
static uint16_t commands[8];
static size_t collected;

static void Collect(const uint8_t *frame, uint16_t payload)
{
    assert(collected < sizeof(sizes) / sizeof(sizes[0]));
    sizes[collected] = payload;
    commands[collected++] = (uint16_t)(frame[5] | ((uint16_t)frame[6] << 8));
}

static size_t Build(uint8_t *frame, uint16_t length, uint16_t command)
{
    size_t total = length + REFEREE_FRAME_OVERHEAD;
    memset(frame, 0, total);
    frame[0] = 0xa5;
    frame[1] = (uint8_t)length;
    frame[2] = (uint8_t)(length >> 8);
    Append_CRC8_Check_Sum(frame, REFEREE_FRAME_HEADER_SIZE);
    frame[5] = (uint8_t)command;
    frame[6] = (uint8_t)(command >> 8);
    Append_CRC16_Check_Sum(frame, (uint32_t)total);
    return total;
}

int main(void)
{
    RefereeStream stream = {0};
    uint8_t data[2 * (REFEREE_MAX_PAYLOAD + REFEREE_FRAME_OVERHEAD)];
    size_t first = Build(data, 11, 0x0001);
    size_t second = Build(data + first, 17, 0x0201);

    RefereeStreamFeed(&stream, data, 4, Collect);
    assert(collected == 0 && stream.size == 4);
    RefereeStreamFeed(&stream, data + 4, first + second - 4, Collect);
    assert(collected == 2 && sizes[0] == 11 && sizes[1] == 17);
    assert(commands[0] == 0x0001 && commands[1] == 0x0201);

    data[first - 1] ^= 1u;
    RefereeStreamFeed(&stream, data, first + second, Collect);
    assert(collected == 3 && stream.invalid_frames == 1 && stream.size == 0);

    uint8_t impossible[REFEREE_FRAME_HEADER_SIZE] = {0xa5u, 0x01u, 0xffu, 0u, 0u};
    Append_CRC8_Check_Sum(impossible, sizeof(impossible));
    RefereeStreamFeed(&stream, impossible, sizeof(impossible), Collect);
    assert(collected == 3 && stream.invalid_frames == 2);
    impossible[2] = 0;
    impossible[4] ^= 1u;
    RefereeStreamFeed(&stream, impossible, sizeof(impossible), Collect);
    assert(collected == 3 && stream.invalid_frames == 3);

    size_t large = Build(data, REFEREE_MAX_PAYLOAD, 0x0310);
    for (size_t i = 0; i < large; ++i)
        RefereeStreamFeed(&stream, data + i, 1, Collect);
    assert(collected == 4 && sizes[3] == REFEREE_MAX_PAYLOAD && stream.size == 0);
    assert(stream.valid_frames == 4 && stream.invalid_frames == 3);
    puts("Referee stream tests passed");
    return 0;
}
