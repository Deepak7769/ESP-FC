#pragma once

#include "Utils/GyroHealth.hpp"
#include <cstdint>

namespace Espfc::Utils {

struct AccelHealth
{
  uint32_t good = 0;
  uint32_t bad = 0;
  uint32_t last = 0;
  uint32_t lastFusion = 0;
  uint32_t consecutiveErrors = 0;
  uint32_t invalidSamples = 0;

  bool valid = false;
  bool fused = false;
  bool blocked = false;
  bool aligned = false;
  uint32_t alignmentUs = 0;
  uint32_t coastUs = 0;
  uint32_t rejectedCorrections = 0;

  void invalidate()
  {
    fused = false;
    aligned = false;
    alignmentUs = 0;
    coastUs = 0;
  }

  void qualify(bool gravity, bool agrees, uint32_t elapsed)
  {
    if (!gravity) GyroHealth::add(rejectedCorrections);
    if (gravity) coastUs = 0;
    else GyroHealth::add(coastUs, elapsed);
    if (coastUs >= 500000u) aligned = false;
    if (!agrees) alignmentUs = 0;
    else GyroHealth::add(alignmentUs, elapsed);
    if (alignmentUs >= 250000u) aligned = true;
  }

  static constexpr uint32_t MAX_AGE_PERIODS = 5u;

  static bool fresh(
      uint32_t now,
      uint32_t timestamp,
      uint32_t period)
  {
    if (!period || period > UINT32_MAX / MAX_AGE_PERIODS)
    {
      return false;
    }

    return uint32_t(now - timestamp) <
           MAX_AGE_PERIODS * period;
  }

  void observe(bool ok, uint32_t now)
  {
    valid = ok;

    if (ok)
    {
      last = now;
      consecutiveErrors = 0;
      GyroHealth::add(good);
    }
    else
    {
      GyroHealth::add(bad);
      GyroHealth::add(consecutiveErrors);
    }
  }

  void markFusion(uint32_t sampleTime)
  {
    lastFusion = sampleTime;
    fused = true;
  }

  bool sampleFresh(uint32_t now, uint32_t period) const
  {
    return good &&
           fresh(now, last, period);
  }

  bool readyAt(uint32_t now, uint32_t period) const
  {
    return sampleFresh(now, period) &&
           fused &&
           fresh(now, lastFusion, period);
  }
};

} // namespace Espfc::Utils
