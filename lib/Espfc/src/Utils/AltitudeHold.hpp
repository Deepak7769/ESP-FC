#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace Espfc::Utils {

struct AltitudeHealth
{
  static constexpr uint32_t BARO_TIMEOUT_US = 250000u;
  static constexpr uint32_t ESTIMATE_TIMEOUT_US = 100000u;
  static constexpr uint8_t REQUIRED_SAMPLES = 5u;

  uint32_t lastBaro = 0;
  uint32_t lastEstimate = 0;
  uint32_t sequence = 0;
  uint32_t errors = 0;

  uint8_t goodSamples = 0;

  bool baroValid = false;
  bool estimateValid = false;
  bool blocked = false;

  static bool validPressure(float pressure)
  {
    return std::isfinite(pressure) &&
           pressure >= 30000.f &&
           pressure <= 110000.f;
  }

  static bool validTemperature(float temperature)
  {
    return std::isfinite(temperature) &&
           temperature >= -40.f &&
           temperature <= 85.f;
  }

  void invalidate()
  {
    baroValid = false;
    estimateValid = false;
    goodSamples = 0;

    if (errors != UINT32_MAX) ++errors;
  }

  void acceptBaro(uint32_t now)
  {
    if (goodSamples != 0 &&
        now - lastBaro > BARO_TIMEOUT_US)
    {
      goodSamples = 0;
      estimateValid = false;
    }

    lastBaro = now;
    ++sequence;

    if (goodSamples < REQUIRED_SAMPLES)
    {
      ++goodSamples;
    }

    baroValid = goodSamples >= REQUIRED_SAMPLES;
  }

  bool baroFresh(uint32_t now) const
  {
    return baroValid &&
           now - lastBaro <= BARO_TIMEOUT_US;
  }

  void acceptEstimate(uint32_t now)
  {
    lastEstimate = now;
    estimateValid = true;
  }

  bool readyAt(uint32_t now) const
  {
    return baroFresh(now) &&
           estimateValid &&
           now - lastEstimate <= ESTIMATE_TIMEOUT_US;
  }
};

struct AltitudeCommand
{
  static constexpr float DEADBAND = 0.10f;
  static constexpr float CLIMB_RATE = 1.50f;
  static constexpr float DESCENT_RATE = 1.00f;
  static constexpr float MAX_CORRECTION = 1.00f;
  static constexpr float MAX_ERROR = 2.00f;

  float target = 0.f;
  bool active = false;
  bool moving = false;

  void reset()
  {
    target = 0.f;
    active = false;
    moving = false;
  }

  static bool centered(float stick)
  {
    return std::isfinite(stick) &&
           std::fabs(stick) <= DEADBAND;
  }

  static float climbRate(float stick)
  {
    if (!std::isfinite(stick)) return 0.f;

    stick = std::clamp(stick, -1.f, 1.f);

    if (stick > DEADBAND)
    {
      return CLIMB_RATE *
             (stick - DEADBAND) / (1.f - DEADBAND);
    }

    if (stick < -DEADBAND)
    {
      return DESCENT_RATE *
             (stick + DEADBAND) / (1.f - DEADBAND);
    }

    return 0.f;
  }

  float update(float stick, float height, float gain)
  {
    if (!std::isfinite(stick) ||
        !std::isfinite(height) ||
        !std::isfinite(gain) ||
        gain <= 0.f)
    {
      reset();
      return 0.f;
    }

    if (!active)
    {
      target = height;
      active = true;
      moving = false;
    }

    const float climb = climbRate(stick);

    if (climb != 0.f)
    {
      moving = true;
      target = height;
      return climb;
    }

    if (moving)
    {
      target = height;
      moving = false;
    }

    const float error = std::clamp(
      target - height, -MAX_ERROR, MAX_ERROR);

    return std::clamp(
      gain * error, -MAX_CORRECTION, MAX_CORRECTION);
  }
};

} // namespace Espfc::Utils
