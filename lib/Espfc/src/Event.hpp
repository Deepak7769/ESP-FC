#pragma once

#include "Hal/Queue.hpp"
#include <cstdint>

namespace Espfc {

struct TimingSample
{
  uint32_t errorUs;
};

struct TimingResult
{
  uint32_t meanErrorUs;
  uint32_t droppedResults;
};

class BackgroundBudget
{
public:
  static constexpr uint32_t MAX_BATCH = 16u;

  bool shouldIdle(bool worked)
  {
    if (!worked)
    {
      _processed = 0;
      return true;
    }

    if (++_processed >= MAX_BATCH)
    {
      _processed = 0;
      return true;
    }

    return false;
  }

private:
  uint32_t _processed = 0;
};

using TimingQueue = Hal::Queue<TimingSample, 16>;
using TimingResultQueue = Hal::Queue<TimingResult, 4>;

} // namespace Espfc
