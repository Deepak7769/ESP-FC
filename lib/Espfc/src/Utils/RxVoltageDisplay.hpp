#pragma once

#include <cstdint>

namespace Espfc::Utils {

class RxVoltageDisplay
{
public:
  static constexpr uint32_t TIMEOUT_MS = 1000u;
  static constexpr uint16_t MAX_MILLIVOLTS = 26000u;

  enum class Status : uint8_t
  {
    UNAVAILABLE,
    VALID,
    SENSOR_ERROR,
    INVALID,
    STALE
  };

  void reset()
  {
    _millivolts = 0;
    _receivedMs = 0;
    _status = Status::UNAVAILABLE;
  }

  void invalidate(Status reason)
  {
    _millivolts = 0;

    _status = reason == Status::VALID
        ? Status::INVALID
        : reason;
  }

  void accept(uint16_t millivolts, uint32_t nowMs)
  {
    if (millivolts == 0 || millivolts > MAX_MILLIVOLTS)
    {
      invalidate(Status::INVALID);
      return;
    }

    _millivolts = millivolts;
    _receivedMs = nowMs;
    _status = Status::VALID;
  }

  void expire(uint32_t nowMs)
  {
    if (_status == Status::VALID &&
        uint32_t(nowMs - _receivedMs) >= TIMEOUT_MS)
    {
      invalidate(Status::STALE);
    }
  }

  uint16_t millivolts(uint32_t nowMs)
  {
    expire(nowMs);

    return _status == Status::VALID
        ? _millivolts
        : 0u;
  }

  Status status(uint32_t nowMs)
  {
    expire(nowMs);
    return _status;
  }

private:
  uint32_t _receivedMs = 0;
  uint16_t _millivolts = 0;
  Status _status = Status::UNAVAILABLE;
};

} // namespace Espfc::Utils
