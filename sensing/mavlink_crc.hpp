#pragma once
// Shared MAVLink CRC-16/MCRF4XX (X.25) checksum helper for Ironlark C++20 components.

#include <cstddef>
#include <cstdint>

namespace ironlark {

inline uint16_t mavlink_crc16_accum(uint8_t b, uint16_t crc) {
  uint8_t tmp = b ^ static_cast<uint8_t>(crc & 0xFF);
  tmp ^= static_cast<uint8_t>(tmp << 4);
  return static_cast<uint16_t>((crc >> 8) ^ (static_cast<uint16_t>(tmp) << 8) ^ (static_cast<uint16_t>(tmp) << 3) ^
                               (tmp >> 4));
}

inline uint16_t mavlink_crc16_x25(const uint8_t *data, size_t len, uint8_t crc_extra) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i)
    crc = mavlink_crc16_accum(data[i], crc);
  return mavlink_crc16_accum(crc_extra, crc);
}

}  // namespace ironlark
