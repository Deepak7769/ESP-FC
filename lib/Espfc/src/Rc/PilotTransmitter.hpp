#pragma once

#include "Rc/PilotLink.hpp"

#include <cstdint>

namespace Espfc::Rc::PilotLink {

struct AxisCalibration
{
  uint16_t minimum = 0;
  uint16_t center = 0;
  uint16_t maximum = 0;
  uint16_t deadband = 0;
  bool reverse = false;

  bool valid() const
  {
    return minimum < center &&
           center < maximum &&
           deadband < center - minimum &&
           deadband < maximum - center;
  }

  bool convert(uint16_t raw, uint16_t& output) const
  {
    if (!valid()) return false;
    if (raw < minimum || raw > maximum) return false;

    const uint32_t lower = center - deadband;
    const uint32_t upper = center + deadband;

    uint32_t result = MID;

    if (raw < lower)
    {
      result = LOW +
               (static_cast<uint32_t>(raw - minimum) * 500u) /
                   (lower - minimum);
    }
    else if (raw > upper)
    {
      result = MID +
               (static_cast<uint32_t>(raw - upper) * 500u) /
                   (maximum - upper);
    }

    output = static_cast<uint16_t>(
        reverse ? LOW + HIGH - result : result);

    return true;
  }
};

struct StickSamples
{
  uint16_t roll = 0;
  uint16_t pitch = 0;
  uint16_t throttle = 0;
  uint16_t yaw = 0;

  bool arm = false;
  bool angle = false;
  bool emergency = false;
};

struct StickCalibration
{
  AxisCalibration roll;
  AxisCalibration pitch;
  AxisCalibration throttle;
  AxisCalibration yaw;
};

class PilotTransmitter
{
public:
  explicit PilotTransmitter(const StickCalibration& calibration):
      _calibration(calibration)
  {
  }

  void reset()
  {
    _armReleased = false;
    _armAccepted = false;
    _previousArm = false;
  }

  bool sample(const StickSamples& raw, Controls& output)
  {
    Controls candidate{};

    if (raw.emergency)
    {
      reset();

      candidate.flags = EMERGENCY;
      output = candidate;

      return true;
    }

    if (!_calibration.roll.convert(raw.roll, candidate.roll) ||
        !_calibration.pitch.convert(raw.pitch, candidate.pitch) ||
        !_calibration.throttle.convert(raw.throttle, candidate.throttle) ||
        !_calibration.yaw.convert(raw.yaw, candidate.yaw))
    {
      reset();
      return false;
    }

    if (!raw.arm)
    {
      _armReleased = true;
      _armAccepted = false;
    }
    else if (!_previousArm)
    {
      _armAccepted =
          _armReleased && candidate.throttle <= 1025;

      _armReleased = false;
    }

    _previousArm = raw.arm;

    if (_armAccepted && raw.arm)
    {
      candidate.flags |= ARM;
    }

    if (raw.angle)
    {
      candidate.flags |= ANGLE;
    }

    output = candidate;

    return true;
  }

private:
  StickCalibration _calibration;

  bool _armReleased = false;
  bool _armAccepted = false;
  bool _previousArm = false;
};

} // namespace Espfc::Rc::PilotLink
