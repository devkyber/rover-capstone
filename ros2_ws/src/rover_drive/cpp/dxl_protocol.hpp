#pragma once

#include "bus.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <vector>

namespace rover_drive::dxl
{
// Register transactions used by Layer 0, from the ROBOTIS Protocol 2.0 e-Manual.
using Bytes = std::vector<uint8_t>;
constexpr std::array<uint8_t, 4> header{0xff, 0xff, 0xfd, 0x00};
constexpr uint8_t broadcast = 0xfe;
constexpr uint8_t ping = 0x01, read = 0x02, write = 0x03, status = 0x55;
constexpr uint8_t sync_read = 0x82, sync_write = 0x83;
constexpr size_t prefix_length = 7;
// The largest status used here has 10 data bytes. Include spare space for stuffing.
constexpr size_t max_status_length = 32;
constexpr size_t status_overhead = 11;

inline void append_le(Bytes & bytes, uint32_t value, size_t count)
{
  for (size_t i = 0; i < count; ++i) {
    bytes.push_back(static_cast<uint8_t>(value >> (8 * i)));
  }
}

inline uint32_t read_le(const uint8_t * bytes, size_t count)
{
  uint32_t value = 0;
  for (size_t i = 0; i < count; ++i) {
    value |= static_cast<uint32_t>(bytes[i]) << (8 * i);
  }
  return value;
}

inline int32_t read_signed(const uint8_t * bytes, size_t count)
{
  const int64_t value = read_le(bytes, count);
  const int64_t range = int64_t{1} << (8 * count);
  return static_cast<int32_t>(value >= range / 2 ? value - range : value);
}

constexpr auto crc_table()
{
  std::array<uint16_t, 256> table{};
  for (size_t i = 0; i < table.size(); ++i) {
    unsigned value = static_cast<unsigned>(i) << 8;
    for (int bit = 0; bit < 8; ++bit) {
      value = (value << 1) ^ ((value & 0x8000) ? 0x8005u : 0u);
    }
    table[i] = static_cast<uint16_t>(value);
  }
  return table;
}

inline uint16_t crc16(const uint8_t * bytes, size_t count)
{
  constexpr auto table = crc_table();
  uint16_t crc = 0;
  for (size_t i = 0; i < count; ++i) {
    crc = static_cast<uint16_t>((crc << 8) ^ table[(crc >> 8) ^ bytes[i]]);
  }
  return crc;
}

inline Bytes packet(uint8_t id, uint8_t instruction, const Bytes & parameters)
{
  Bytes out;
  out.reserve(prefix_length + 3 + parameters.size() + parameters.size() / 3);
  out.insert(out.end(), header.begin(), header.end());
  out.insert(out.end(), {id, 0, 0, instruction});
  for (uint8_t byte : parameters) {
    out.push_back(byte);
    const size_t i = out.size() - 1;
    if (i >= prefix_length + 2 && byte == 0xfd && out[i - 1] == 0xff && out[i - 2] == 0xff) {
      out.push_back(0xfd);
    }
  }
  const size_t length = out.size() - prefix_length + 2;
  out[5] = static_cast<uint8_t>(length);
  out[6] = static_cast<uint8_t>(length >> 8);
  append_le(out, crc16(out.data(), out.size()), 2);
  return out;
}

struct Status
{
  int id{}, error{};
  std::array<uint8_t, max_status_length> data{};
  size_t size{};
};

inline std::optional<Status> decode(const uint8_t * bytes, size_t count)
{
  if (count < status_overhead || count > max_status_length ||
    !std::equal(header.begin(), header.end(), bytes) || bytes[4] > max_motor_id ||
    count != prefix_length + read_le(bytes + 5, 2) || bytes[7] != status ||
    crc16(bytes, count - 2) != read_le(bytes + count - 2, 2))
  {
    return std::nullopt;
  }
  Status out{};
  out.id = bytes[4];
  out.error = bytes[8];
  for (size_t i = 9; i < count - 2; ++i) {
    out.data[out.size++] = bytes[i];
    if (bytes[i - 2] == 0xff && bytes[i - 1] == 0xff && bytes[i] == 0xfd) {
      if (++i >= count - 2 || bytes[i] != 0xfd) {
        return std::nullopt;
      }
    }
  }
  return out;
}

inline Bytes sync_read_packet(const MotorIds & ids)
{
  Bytes parameters;
  append_le(parameters, present_current, 2);
  append_le(parameters, feedback_length, 2);
  for (int id : ids) {
    parameters.push_back(static_cast<uint8_t>(id));
  }
  return packet(broadcast, sync_read, parameters);
}

inline Bytes sync_write_packet(int address, const Goals & goals)
{
  Bytes parameters;
  append_le(parameters, address, 2);
  append_le(parameters, 4, 2);
  std::array<bool, max_motor_id + 1> seen{};
  for (const auto & [id, value] : goals) {
    if (seen[id]) {
      throw BusError("ID " + std::to_string(id) + ": sync write addParam failed");
    }
    seen[id] = true;
    parameters.push_back(static_cast<uint8_t>(id));
    append_le(parameters, static_cast<uint32_t>(value), 4);
  }
  return packet(broadcast, sync_write, parameters);
}
}  // namespace rover_drive::dxl
