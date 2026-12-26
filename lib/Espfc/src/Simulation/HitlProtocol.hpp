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

constexpr uint8_t SENSOR_VALID_GYRO = 1u << 0;
constexpr uint8_t SENSOR_VALID_ACCEL = 1u << 1;
constexpr uint8_t SENSOR_VALID_MAG = 1u << 2;
constexpr uint8_t SENSOR_VALID_BARO = 1u << 3;
constexpr uint8_t SENSOR_VALID_RC = 1u << 4;

constexpr uint8_t REQUIRED_VALIDITY =
    SENSOR_VALID_GYRO |
    SENSOR_VALID_ACCEL |
    SENSOR_VALID_MAG |
    SENSOR_VALID_BARO |
    SENSOR_VALID_RC;

constexpr uint32_t STEP_US = 4000;
constexpr uint32_t TIMEOUT_US = 12000;
constexpr uint32_t MIN_SPACING_US = 2000;

constexpr uint16_t MOTOR_STOP_US = 1000;
constexpr uint16_t MOTOR_MAX_US = 2000;

inline uint16_t sensorCrc(const SensorFrame& frame)
{
  return crc16(
      reinterpret_cast<const uint8_t*>(&frame),
      offsetof(SensorFrame, crc));
}

inline uint16_t motorCrc(const MotorFrame& frame)
{
  return crc16(
      reinterpret_cast<const uint8_t*>(&frame),
      offsetof(MotorFrame, crc));
}

inline bool validSensorFrame(const SensorFrame& frame)
{
  if (frame.magic != SENSOR_MAGIC ||
      frame.version != PROTOCOL_VERSION ||
      frame.validity != REQUIRED_VALIDITY ||
      sensorCrc(frame) != frame.crc)
  {
    return false;
  }

  if (frame.pressurePa < 30000u ||
      frame.pressurePa > 110000u ||
      frame.temperatureCentiC < -4000 ||
      frame.temperatureCentiC > 8500)
  {
    return false;
  }

  for (size_t i = 0; i < 6; ++i)
  {
    if (frame.rc[i] < 1000 ||
        frame.rc[i] > 2000)
    {
      return false;
    }
  }

  if (frame.mag[0] == 0 &&
      frame.mag[1] == 0 &&
      frame.mag[2] == 0)
  {
    return false;
  }

  return true;
}

inline MotorFrame stoppedFrame(
    uint32_t sequence,
    uint32_t now,
    bool fault)
{
  MotorFrame result{};

  result.magic = MOTOR_MAGIC;
  result.version = PROTOCOL_VERSION;
  result.sequence = sequence;
  result.controllerTimeUs = now;

  result.flags = fault ? FLAG_FAULT : 0;

  for (size_t i = 0; i < 4; ++i)
  {
    result.motorUs[i] = MOTOR_STOP_US;
  }

  result.crc = motorCrc(result);
  return result;
}

inline bool validMotorFrame(const MotorFrame& frame)
{
  if (frame.magic != MOTOR_MAGIC ||
      frame.version != PROTOCOL_VERSION ||
      frame.crc != motorCrc(frame))
  {
    return false;
  }

  constexpr uint8_t knownFlags =
      FLAG_VALID | FLAG_ARMED | FLAG_FAULT;

  if (frame.flags & static_cast<uint8_t>(~knownFlags))
  {
    return false;
  }

  const bool armed = frame.flags & FLAG_ARMED;
  const bool valid = frame.flags & FLAG_VALID;
  const bool fault = frame.flags & FLAG_FAULT;

  if ((armed && !valid) ||
      (fault && (armed || valid)))
  {
    return false;
  }

  for (size_t i = 0; i < 4; ++i)
  {
    if (frame.motorUs[i] < MOTOR_STOP_US ||
        frame.motorUs[i] > MOTOR_MAX_US)
    {
      return false;
    }

    if (!armed && frame.motorUs[i] != MOTOR_STOP_US)
    {
      return false;
    }
  }

  return true;
}

} // namespace Espfc::Simulation
