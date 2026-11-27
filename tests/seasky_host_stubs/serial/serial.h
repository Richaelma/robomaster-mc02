#ifndef SEASKY_HOST_SERIAL_H
#define SEASKY_HOST_SERIAL_H

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace serial
{
inline std::vector<std::uint8_t> queued_bytes;

struct Timeout
{
  static Timeout simpleTimeout(unsigned) { return {}; }
};

class Serial
{
public:
  Serial(const std::string &, unsigned, Timeout) {}
  std::size_t available() const { return queued_bytes.size(); }

  std::size_t read(std::uint8_t * buffer, std::size_t requested)
  {
    const auto count = std::min(requested, queued_bytes.size());
    std::copy_n(queued_bytes.begin(), count, buffer);
    queued_bytes.erase(queued_bytes.begin(), queued_bytes.begin() + count);
    return count;
  }
};
}

#endif
