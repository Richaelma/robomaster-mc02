#include <cassert>
#include <cstdio>

#include "io/seasky/seasky.hpp"

int main()
{
  const std::uint8_t fixture[] = {
    0xa5, 0x0e, 0x00, 0xae, 0x02, 0x00, 0x01, 0x1e,
    0x00, 0x00, 0x48, 0x41, 0x00, 0x00, 0xe8, 0xc0,
    0x00, 0x00, 0x40, 0x40, 0x37, 0x85
  };
  const auto * end = fixture + sizeof(fixture);
  io::SeaSky decoder("memory");
  serial::queued_bytes.assign(fixture, fixture + 7);
  assert(!decoder.poll());
  serial::queued_bytes.assign(fixture + 7, end);
  const auto attitude = decoder.poll();
  assert(attitude && attitude->yaw == 12.5f && attitude->pitch == -7.25f && attitude->roll == 3.0f);
  assert(!decoder.poll());
  serial::queued_bytes.assign(fixture, end);
  serial::queued_bytes[21] ^= 1u;
  serial::queued_bytes.insert(serial::queued_bytes.end(), fixture, end);
  assert(decoder.poll());
  const auto count = decoder.diagnostics();
  assert(count.bytes_received == 3 * sizeof(fixture));
  assert(count.valid_frames == 2 && count.rejected_frames == 1);
  std::puts("SPVision SeaSky decoder tests passed");
}
