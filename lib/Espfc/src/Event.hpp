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

using TimingQueue = Hal::Queue<TimingSample, 16>;
using TimingResultQueue = Hal::Queue<TimingResult, 4>;

} // namespace Espfc
