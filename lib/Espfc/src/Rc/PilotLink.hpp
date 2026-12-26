#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace Espfc::Rc::PilotLink {

constexpr uint8_t VERSION = 1;
constexpr uint8_t POLL = 0x31;
constexpr uint8_t COMMAND = 0x32;

constexpr uint8_t ARM = 0x01;
constexpr uint8_t ANGLE = 0x02;
constexpr uint8_t EMERGENCY = 0x04;

constexpr uint8_t ALLOWED_FLAGS =
    ARM | ANGLE | EMERGENCY;

constexpr uint16_t LOW = 1000;
constexpr uint16_t MID = 1500;
constexpr uint16_t HIGH = 2000;

constexpr size_t POLL_SIZE = 12;
constexpr size_t COMMAND_SIZE = 21;

using Poll = std::array<uint8_t, POLL_SIZE>;
using Command = std::array<uint8_t, COMMAND_SIZE>;

struct Controls
{
  uint16_t roll = MID;
  uint16_t pitch = MID;
  uint16_t throttle = LOW;
  uint16_t yaw = MID;
  uint8_t flags = 0;
};

inline void put16(uint8_t* p, uint16_t value)
{
  p[0] = static_cast<uint8_t>(value);
  p[1] = static_cast<uint8_t>(value >> 8);
}

inline uint16_t get16(const uint8_t* p)
{
  return static_cast<uint16_t>(p[0]) |
         (static_cast<uint16_t>(p[1]) << 8);
}

inline void put64(uint8_t* p, uint64_t value)
{
  for (size_t i = 0; i < 8; ++i)
  {
    p[i] = static_cast<uint8_t>(value >> (8 * i));
  }
}

inline uint64_t get64(const uint8_t* p)
{
  uint64_t value = 0;

  for (size_t i = 0; i < 8; ++i)
  {
    value |= static_cast<uint64_t>(p[i]) << (8 * i);
  }

  return value;
}

inline uint16_t crc16(const uint8_t* data, size_t length)
{
  uint16_t crc = 0xffff;

  for (size_t i = 0; i < length; ++i)
  {
    crc ^= static_cast<uint16_t>(data[i]) << 8;

    for (uint8_t bit = 0; bit < 8; ++bit)
    {
      crc = static_cast<uint16_t>(
          (crc & 0x8000u) ?
              (crc << 1) ^ 0x1021u :
              crc << 1);
    }
  }

  return crc;
}

inline bool validAxis(uint16_t value)
{
  return value >= LOW && value <= HIGH;
}

inline bool validControls(const Controls& controls)
{
  return validAxis(controls.roll) &&
         validAxis(controls.pitch) &&
         validAxis(controls.throttle) &&
         validAxis(controls.yaw) &&
         !(controls.flags & ~ALLOWED_FLAGS) &&
         !((controls.flags & ARM) &&
           (controls.flags & EMERGENCY));
}

inline Poll makePoll(uint64_t token)
{
  Poll packet{};

  packet[0] = VERSION;
  packet[1] = POLL;
  put64(packet.data() + 2, token);
  put16(packet.data() + 10, crc16(packet.data(), 10));

  return packet;
}

inline bool readPoll(
    const uint8_t* data,
    size_t length,
    uint64_t& token)
{
  if (!data || length != POLL_SIZE) return false;
  if (data[0] != VERSION || data[1] != POLL) return false;
  if (get16(data + 10) != crc16(data, 10)) return false;

  token = get64(data + 2);

  return token != 0;
}

inline bool makeCommand(
    uint64_t token,
    const Controls& controls,
    Command& packet)
{
  if (!token || !validControls(controls)) return false;

  packet[0] = VERSION;
  packet[1] = COMMAND;

  put64(packet.data() + 2, token);
  put16(packet.data() + 10, controls.roll);
  put16(packet.data() + 12, controls.pitch);
  put16(packet.data() + 14, controls.throttle);
  put16(packet.data() + 16, controls.yaw);

  packet[18] = controls.flags;

  put16(packet.data() + 19, crc16(packet.data(), 19));

  return true;
}

inline bool readCommand(
    const uint8_t* data,
    size_t length,
    uint64_t& token,
    Controls& controls)
{
  if (!data || length != COMMAND_SIZE) return false;
  if (data[0] != VERSION || data[1] != COMMAND) return false;
  if (get16(data + 19) != crc16(data, 19)) return false;

  Controls candidate{};

  candidate.roll = get16(data + 10);
  candidate.pitch = get16(data + 12);
  candidate.throttle = get16(data + 14);
  candidate.yaw = get16(data + 16);
  candidate.flags = data[18];

  const uint64_t candidateToken = get64(data + 2);

  if (!candidateToken || !validControls(candidate))
  {
    return false;
  }

  token = candidateToken;
  controls = candidate;

  return true;
}

} // namespace Espfc::Rc::PilotLink
