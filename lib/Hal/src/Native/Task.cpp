#if defined(UNIT_TEST)

#include "Hal/Task.hpp"

namespace Hal {

bool Task::create(Function function, const char* name, size_t stackSize, void* arg, Priority priority, uint8_t core)
{
  return false;
}

Task::Handle Task::currentHandle()
{
  return nullptr;
}

bool Task::notifyFromIsr(Handle handle)
{
  return false;
}

uint32_t Task::waitNotify(uint32_t)
{
  return 0;
}

void Task::idle() {}

void Task::exitCurrent() {}

void Task::disableIdleWatchdog() {}

} // namespace Hal

#endif
