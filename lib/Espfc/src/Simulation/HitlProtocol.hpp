#pragma once

#include <cstddef>
#include <cstdint>

namespace Espfc::Simulation {

constexpr uint16_t SENSOR_MAGIC = 0x5348;
constexpr uint16_t MOTOR_MAGIC = 0x4D48;

constexpr uint8_t PROTOCOL_VERSION = 1;

constexpr uint8_t FLAG_ARMED = 1u << 0;
constexpr uint8_t FLAG_FAULT = 1u << 1;
constexpr uint8_t FLAG_VALID = 1u << 2;

#pragma pack(push, 1)

struct SensorFrame
{
  uint16_t magic;
  uint8_t version;
  uint8_t validity;

  uint32_t sequence;
  uint32_t simulationTimeUs;

  int16_t gyro[3];
  int16_t accel[3];
  int16_t mag[3];

  uint32_t pressurePa;
  int16_t temperatureCentiC;

  uint16_t rc[6];

  uint16_t crc;
};

struct MotorFrame
{
  uint16_t magic;
  uint8_t version;
  uint8_t flags;

  uint32_t sequence;
  uint32_t controllerTimeUs;

  uint16_t motorUs[4];

  uint16_t crc;
};

#pragma pack(pop)

static_assert(sizeof(SensorFrame) == 50);
static_assert(sizeof(MotorFrame) == 22);

inline uint16_t crc16(const uint8_t* data, size_t length)
{
  uint16_t crc = 0xFFFF;

  for (size_t i = 0; i < length; ++i)
  {
    crc ^= static_cast<uint16_t>(data[i]) << 8;

    for (int bit = 0; bit < 8; ++bit)
    {
      crc = (crc & 0x8000)
          ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
          : static_cast<uint16_t>(crc << 1);
    }
  }

  return crc;
}

} // namespace Espfc::Simulation
