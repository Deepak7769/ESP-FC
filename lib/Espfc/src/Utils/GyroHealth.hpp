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

  static void add(uint32_t& n, uint32_t amount = 1)
  {
    n += amount > UINT32_MAX - n ? UINT32_MAX - n : amount;
  }

  void observe(bool ok, uint32_t now, uint32_t period, bool armed)
  {
    if (armed &&
        (!controlled || !good || !period ||
         uint32_t(now - last) >= 3u * period ||
         uint32_t(now - control) >= 3u * period))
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

  bool ready() const
  {
    return configured && valid && controlled && !fault;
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