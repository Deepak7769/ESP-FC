#pragma once

#include "Rc/PilotLink.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace Espfc::Rc::PilotLink {

using CrsfFrame = std::array<uint8_t, 26>;

inline uint16_t channelTicks(uint16_t us)
{
  if (us < LOW) us = LOW;
  if (us > HIGH) us = HIGH;

  return static_cast<uint16_t>(
      192u +
      (static_cast<uint32_t>(us - LOW) * 1600u + 500u) /
          1000u);
}

inline uint8_t crsfCrc(const uint8_t* data, size_t length)
{
  uint8_t crc = 0;

  for (size_t i = 0; i < length; ++i)
  {
    crc ^= data[i];

    for (uint8_t bit = 0; bit < 8; ++bit)
    {
      crc = static_cast<uint8_t>(
          (crc & 0x80u) ?
              (crc << 1) ^ 0xd5u :
              crc << 1);
    }
  }

  return crc;
}

inline CrsfFrame makeCrsfFrame(const Controls& controls)
{
  std::array<uint16_t, 16> channels{};

  channels.fill(MID);

  channels[0] = controls.roll;
  channels[1] = controls.pitch;
  channels[2] = controls.throttle;
  channels[3] = controls.yaw;

  const bool emergency = controls.flags & EMERGENCY;

  channels[4] =
      (controls.flags & ARM) && !emergency ? HIGH : LOW;

  channels[5] =
      controls.flags & ANGLE ? MID : LOW;

  channels[6] = emergency ? HIGH : LOW;

  CrsfFrame frame{};

  frame[0] = 0xc8;
  frame[1] = 24;
  frame[2] = 0x16;

  uint32_t accumulator = 0;
  uint8_t bits = 0;
  size_t offset = 3;

  for (uint16_t channel : channels)
  {
    accumulator |=
        static_cast<uint32_t>(channelTicks(channel)) << bits;

    bits += 11;

    while (bits >= 8)
    {
      frame[offset++] = static_cast<uint8_t>(accumulator);
      accumulator >>= 8;
      bits -= 8;
    }
  }

  frame[25] = crsfCrc(frame.data() + 2, 23);

  return frame;
}

} // namespace Espfc::Rc::PilotLink
