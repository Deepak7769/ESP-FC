#pragma once

#include <cstdint>

namespace Espfc::Utils {

struct GyroHealth
{
  uint32_t good = 0;
  uint32_t bad = 0;
  uint32_t last = 0;
  uint32_t control = 0;
  uint32_t missed = 0;
  uint32_t timeouts = 0;
  uint32_t rejected = 0;
  uint32_t accelErrors = 0;
  uint32_t maxReadTime = 0;
  uint32_t meanError = 0;
  uint32_t resultDrops = 0;

  bool valid = false;
  bool controlled = false;
  bool fault = false;
  bool configured = false;
  bool meanAvailable = false;

  static constexpr uint32_t DEADLINE_PERIODS = 3u;

  static void add(uint32_t& n, uint32_t amount = 1)
  {
    n += amount > UINT32_MAX - n ? UINT32_MAX - n : amount;
  }

  static bool withinDeadline(
      uint32_t now,
      uint32_t timestamp,
      uint32_t period)
  {
    if (!period || period > UINT32_MAX / DEADLINE_PERIODS)
    {
      return false;
    }

    return uint32_t(now - timestamp) <
           DEADLINE_PERIODS * period;
  }

  bool timingValid(uint32_t now, uint32_t period) const
  {
    return good &&
           controlled &&
           withinDeadline(now, last, period) &&
           withinDeadline(now, control, period);
  }

  void observe(bool ok, uint32_t now, uint32_t period, bool armed)
  {
    if (armed && !timingValid(now, period))
    {
      fault = true;
    }

    valid = ok;

    if (ok)
    {
      last = now;
      add(good);
    }
    else
    {
      add(bad);
    }
  }

  void used(uint32_t now)
  {
    control = now;
    controlled = true;
  }

  bool acceptControl(uint32_t now, uint32_t period, bool armed)
  {
    const bool sampleFresh =
        good && withinDeadline(now, last, period);

    const bool previousControlFresh =
        controlled && withinDeadline(now, control, period);

    if (armed && (!sampleFresh || !previousControlFresh))
    {
      fault = true;
    }

    if (!configured || !valid || fault || !sampleFresh)
    {
      return false;
    }

    used(now);
    return true;
  }

  bool ready() const
  {
    return configured && valid && controlled && !fault;
  }

  bool readyAt(uint32_t now, uint32_t period) const
  {
    return ready() && timingValid(now, period);
  }

  bool permitOutput(uint32_t now, uint32_t period, bool armed)
  {
    if (fault)
    {
      return false;
    }

    if (!armed)
    {
      return true;
    }

    if (!readyAt(now, period))
    {
      fault = true;
      return false;
    }

    return true;
  }
};

struct ErrorWindow
{
  uint64_t sum = 0;
  uint32_t count = 0;

  bool push(uint32_t error, uint32_t& result)
  {
    sum += error;

    if (++count < 256)
    {
      return false;
    }

    result = uint32_t((sum + 128u) / 256u);

    sum = 0;
    count = 0;

    return true;
  }
};

} // namespace Espfc::Utils