#include <Espfc.hpp>
#include <Event.hpp>
#include <Hal/Board.hpp>
#include <Hal/FastCode.hpp>
#include <Hal/Platform.hpp>
#include <Hal/Task.hpp>
#include <atomic>

#if defined(ESPFC_HAL_C_LINKAGE_ENTRY)
extern "C" void setup();
extern "C" void loop();
extern "C" void setup1();
extern "C" void loop1();
#endif

Espfc::Espfc espfc;

#if defined(ESPFC_HITL)

#include "Simulation/HitlLink.hpp"

void setup()
{
  if (!espfc.load() || !espfc.begin())
  {
    Hal::abort("HITL initialization failed");
  }

  Espfc::Simulation::beginLink();
}

void loop()
{
  Espfc::Simulation::pollLink(espfc);
}

#elif ESPFC_HAL_CORE_COUNT > 1

static std::atomic<bool> setupDone{false};

#if defined(ESPFC_HAL_FREE_RTOS)

using Hal::Task;

Task::Handle gyroTaskHandle = nullptr;

bool ISR_CODE_ATTR gyroTimerIsr(void*)
{
  return Task::notifyFromIsr(gyroTaskHandle);
}

void gyroTask(void*)
{
  gyroTaskHandle = Task::currentHandle();

  if (!gyroTaskHandle)
  {
    Hal::abort("Gyro task handle unavailable");
  }

  if (!espfc.begin())
  {
    Hal::abort("Flight initialization failed");
  }

  if (!espfc.beginGyroTimer(gyroTimerIsr))
  {
    Hal::abort("Gyro timer initialization failed");
  }

  setupDone.store(true, std::memory_order_release);

  while (true)
  {
    const uint32_t notifications = Task::waitNotify(20);

    if (notifications == 0)
    {
      espfc.timerTimeout();
      continue;
    }

    espfc.update(true, notifications);
  }
}

void backgroundTask(void*)
{
  Espfc::BackgroundBudget budget;

  while (!setupDone.load(std::memory_order_acquire))
  {
    Task::idle();
  }

  while (true)
  {
    const bool worked = espfc.updateOther() != 0;

    if (budget.shouldIdle(worked))
    {
      Task::idle();
    }
  }
}

void setup()
{
  if (!espfc.load())
  {
    Hal::abort("Configuration loading failed");
  }

  if (!Task::create(
          backgroundTask,
          "backgroundTask",
          8192,
          nullptr,
          Task::Priority::Low,
          0))
  {
    Hal::abort("Background task creation failed");
  }

  if (!Task::create(
          gyroTask,
          "gyroTask",
          8192,
          nullptr,
          Task::Priority::High,
          1))
  {
    Hal::abort("Gyro task creation failed");
  }

  Task::exitCurrent();
}

void loop() {}

#elif defined(ESPFC_HAL_MULTI_CORE_RP2040)

bool core1_separate_stack = true;

void setup()
{
  if (!espfc.load() || !espfc.begin())
  {
    Hal::abort("Flight initialization failed");
  }

  setupDone.store(true, std::memory_order_release);
}

void loop()
{
  espfc.update();
}

void setup1() {}

void loop1()
{
  if (setupDone.load(std::memory_order_acquire))
  {
    espfc.updateOther();
  }
}

#else
#error "No supported multicore implementation"
#endif

#else

void setup()
{
  if (!espfc.load() || !espfc.begin())
  {
    Hal::abort("Flight initialization failed");
  }
}

void loop()
{
  espfc.update();
}

#endif