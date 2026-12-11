/**
 * @file serial.h
 * @brief 主机测试使用的serial.h接口替身。
 * @details
 * 仅提供目标模块在PC编译所需的最小声明/行为，不是STM32驱动或实物时序实现。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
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
