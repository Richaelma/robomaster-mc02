#ifndef REFEREE_STREAM_H
#define REFEREE_STREAM_H

#include <stddef.h>
#include <stdint.h>

#define REFEREE_FRAME_HEADER_SIZE 5u
#define REFEREE_FRAME_DATA_OFFSET 7u
#define REFEREE_FRAME_OVERHEAD 9u
#define REFEREE_MAX_PAYLOAD 300u

typedef struct
{
    uint8_t data[REFEREE_FRAME_OVERHEAD + REFEREE_MAX_PAYLOAD];
    uint16_t size;
    uint32_t valid_frames;
    uint32_t invalid_frames;
} RefereeStream;

typedef void (*RefereeFrameHandler)(const uint8_t *frame, uint16_t payload_size);

void RefereeStreamFeed(RefereeStream *stream, const uint8_t *bytes, size_t length,
                       RefereeFrameHandler handler);

#endif
