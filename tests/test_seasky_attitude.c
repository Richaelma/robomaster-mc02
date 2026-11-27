#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "seasky_protocol.h"

int main(void)
{
    // Recorded fixture shared with the NUC SeaSky parser test.
    const uint8_t expected[] = {
        0xa5, 0x0e, 0x00, 0xae, 0x02, 0x00, 0x01, 0x1e,
        0x00, 0x00, 0x48, 0x41, 0x00, 0x00, 0xe8, 0xc0,
        0x00, 0x00, 0x40, 0x40, 0x37, 0x85
    };
    uint8_t frame[sizeof(expected)] = {0};
    float angles[] = {12.5f, -7.25f, 3.0f};
    uint16_t length = 0;
    get_protocol_send_data(0x02u, 0x1e01u, angles, 3u, frame, &length);
    assert(length == sizeof(expected));
    assert(memcmp(frame, expected, sizeof(expected)) == 0);
    puts("SeaSky attitude fixture passed");
    return 0;
}
