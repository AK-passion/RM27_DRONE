#pragma once

#include <cstddef>
#include <cstdint>

namespace tools {

// Same CRC16 variant as sp_vision: reflected polynomial 0x8408,
// initial value 0xffff, no final XOR.
inline std::uint16_t crc16(const std::uint8_t *bytes, std::size_t size) {
  std::uint16_t crc = 0xffff;
  for (std::size_t i = 0; i < size; ++i) {
    crc ^= bytes[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc >> 1) ^ ((crc & 1) ? 0x8408 : 0);
    }
  }
  return crc;
}

}  // namespace tools
