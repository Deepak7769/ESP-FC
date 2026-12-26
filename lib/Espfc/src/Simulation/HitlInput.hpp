#pragma once

#if defined(ESPFC_HITL)

#include "Device/InputDevice.hpp"
#include "Simulation/HitlDevices.hpp"

namespace Espfc::Simulation {

class HitlInput final : public Device::InputDevice
{
public:
  InputStatus update() override
  {
    if (!sample.valid)
    {
      return INPUT_FAILSAFE;
    }

    if (_received &&
        _lastSequence == sample.frame.sequence)
    {
      return INPUT_IDLE;
    }

    _lastSequence = sample.frame.sequence;
    _received = true;

    return INPUT_RECEIVED;
  }

  uint16_t get(uint8_t channel) const override
  {
    if (channel >= 6) return 1500;
    return sample.frame.rc[channel];
  }

  void get(uint16_t* data, size_t len) const override
  {
    for (size_t i = 0; i < len; ++i)
    {
      data[i] = get(static_cast<uint8_t>(i));
    }
  }

  size_t getChannelCount() const override
  {
    return 6;
  }

  bool needAverage() const override
  {
    return false;
  }

private:
  uint32_t _lastSequence = 0;
  bool _received = false;
};

inline HitlInput input;

} // namespace Espfc::Simulation

#endif
