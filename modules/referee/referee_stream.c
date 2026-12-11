/**
 * @file referee_stream.c
 * @brief 裁判字节流的分包、粘包、CRC校验和重同步。
 * @details
 * 不解释具体赛季业务字段；接收方提供完整合法帧处理函数。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include "referee_stream.h"

#include <string.h>

#include "crc_ref.h"

static void Resynchronize(RefereeStream *stream, uint16_t consumed)
{
    while (consumed < stream->size && stream->data[consumed] != 0xa5u)
        ++consumed;
    stream->size -= consumed;
    if (stream->size)
        memmove(stream->data, stream->data + consumed, stream->size);
}

void RefereeStreamFeed(RefereeStream *stream, const uint8_t *bytes, size_t length,
                       RefereeFrameHandler handler)
{
    for (size_t at = 0; at < length; ++at)
    {
        if (!stream->size && bytes[at] != 0xa5u)
            continue;
        stream->data[stream->size++] = bytes[at];
        while (stream->size >= REFEREE_FRAME_HEADER_SIZE)
        {
            uint16_t payload = (uint16_t)(stream->data[1] | ((uint16_t)stream->data[2] << 8));
            if (payload > REFEREE_MAX_PAYLOAD ||
                !Verify_CRC8_Check_Sum(stream->data, REFEREE_FRAME_HEADER_SIZE))
            {
                ++stream->invalid_frames;
                Resynchronize(stream, 1);
                continue;
            }

            uint16_t frame_size = (uint16_t)(payload + REFEREE_FRAME_OVERHEAD);
            if (stream->size < frame_size)
                break;
            if (!Verify_CRC16_Check_Sum(stream->data, frame_size))
            {
                ++stream->invalid_frames;
                Resynchronize(stream, 1);
                continue;
            }

            ++stream->valid_frames;
            handler(stream->data, payload);
            Resynchronize(stream, frame_size);
        }
    }
}
