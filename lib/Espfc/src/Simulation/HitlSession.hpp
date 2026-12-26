#pragma once

#include "Simulation/HitlProtocol.hpp"
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace Espfc::Simulation {

class HitlSession
{
public:
  enum class State : uint8_t
  {
    Waiting,
    Running,
    Fault
  };

  enum class Result : uint8_t
  {
    Pending,
    Accepted,
    Rejected,
    Fault
  };

  void reset()
  {
    _state = State::Waiting;
    _used = 0;
    _lastSequence = 0;
    _lastSimulationUs = 0;
    _lastReceiveUs = 0;
  }

  State state() const
  {
    return _state;
  }

  uint32_t lastSequence() const
  {
    return _lastSequence;
  }

  bool expired(uint32_t now) const
  {
    return _state == State::Running &&
           static_cast<uint32_t>(
               now - _lastReceiveUs) >= TIMEOUT_US;
  }

  void fault()
  {
    _state = State::Fault;
    _used = 0;
  }

  Result push(
      uint8_t byte,
      uint32_t now,
      SensorFrame& output)
  {
    if (_state == State::Fault)
    {
      return Result::Fault;
    }

    if (expired(now))
    {
      fault();
      return Result::Fault;
    }

    constexpr uint8_t lowMagic =
        static_cast<uint8_t>(SENSOR_MAGIC & 0xFF);

    constexpr uint8_t highMagic =
        static_cast<uint8_t>(SENSOR_MAGIC >> 8);

    if (_used == 0)
    {
      if (byte == lowMagic)
      {
        _buffer[_used++] = byte;
      }

      return Result::Pending;
    }

    if (_used == 1 && byte != highMagic)
    {
      _used = 0;

      if (byte == lowMagic)
      {
        _buffer[_used++] = byte;
      }

      return Result::Pending;
    }

    _buffer[_used++] = byte;

    if (_used < sizeof(SensorFrame))
    {
      return Result::Pending;
    }

    SensorFrame candidate{};

    std::memcpy(
        &candidate,
        _buffer,
        sizeof(candidate));

    _used = 0;

    if (!validSensorFrame(candidate))
    {
      return reject();
    }

    if (_state == State::Waiting)
    {
      if (candidate.sequence != 0 ||
          candidate.simulationTimeUs != 0 ||
          candidate.rc[4] >= 1700 ||
          candidate.rc[2] > 1050)
      {
        return Result::Rejected;
      }
    }
    else
    {
      const uint32_t sequenceDelta =
          candidate.sequence - _lastSequence;

      const uint32_t simulationDelta =
          candidate.simulationTimeUs -
          _lastSimulationUs;

      const uint32_t receiveDelta =
          now - _lastReceiveUs;

      if (sequenceDelta != 1u ||
          simulationDelta != STEP_US ||
          receiveDelta <= MIN_SPACING_US ||
          receiveDelta >= TIMEOUT_US)
      {
        fault();
        return Result::Fault;
      }
    }

    _lastSequence = candidate.sequence;
    _lastSimulationUs = candidate.simulationTimeUs;
    _lastReceiveUs = now;
    _state = State::Running;

    output = candidate;

    return Result::Accepted;
  }

private:
  Result reject()
  {
    if (_state == State::Running)
    {
      fault();
      return Result::Fault;
    }

    return Result::Rejected;
  }

  State _state = State::Waiting;

  uint8_t _buffer[sizeof(SensorFrame)]{};
  size_t _used = 0;

  uint32_t _lastSequence = 0;
  uint32_t _lastSimulationUs = 0;
  uint32_t _lastReceiveUs = 0;
};

} // namespace Espfc::Simulation
