#if !defined(__linux__) || !defined(__x86_64__) || defined(__ILP32__) || GZ12_HOST_ONLY != 1 || \
    defined(ARDUINO) || defined(ESP_PLATFORM) || defined(ESP32) || defined(ESP32S2) || defined(ESP32S3) || \
    defined(ESP32C3) || defined(ARCH_RP2040) || defined(ARCH_RP2350) || defined(PLATFORMIO) || \
    defined(UNIT_TEST) || defined(ESPFC_PRODUCTION)
#error "GZ12 requires standalone Linux x86-64 host"
#endif

#include "Utils/Sma.ipp"
#include "Utils/Timer.cpp"

namespace {
volatile uint32_t simulatedUs;
struct Sample
{
  unsigned step;
  uint32_t us;
  float x;
};

// Synthetic scalar angular velocity in rad/s, relative microseconds.
constexpr Sample capture[] = {{0, 0, 2}, {1, 500, 8}, {2, 1000, -4}, {3, 2000, 6}};
volatile float trace[3];
} // namespace

extern "C" unsigned long micros()
{
  return simulatedUs;
}

void Hal::abort(const char*)
{
  __builtin_trap();
}

namespace {
int replay(const Sample (&samples)[4])
{
  for (unsigned i = 0; i < 4; ++i)
    if (samples[i].step != i || (i ? samples[i].us <= samples[i - 1].us : samples[i].us != 0)) return 1;

  Espfc::Utils::Timer timer;
  timer.setInterval(1000);
  Espfc::Utils::Sma<float, 2> average;
  unsigned count = 0;
  for (const auto& sample : samples)
  {
    simulatedUs = sample.us;
    if (!timer.check()) continue;
    if (count >= 3 || timer.last != count * 1000 || timer.delta != (count ? 1000u : 0u)) return 2;
    trace[count++] = average.update(sample.x);
  }
  return count == 3 && timer.iteration == 3 && trace[0] == 1 && trace[1] == -1 && trace[2] == 1 ? 0 : 3;
}

int check()
{
  Sample bad[] = {capture[0], capture[1], capture[2], capture[3]};
  bad[2].step = 1;
  if (replay(bad) != 1) return 4;
  bad[2].step = 3;
  if (replay(bad) != 1) return 5;
  bad[2] = capture[2];
  bad[2].us = 500;
  if (replay(bad) != 1) return 6;
  bad[2].us = 499;
  if (replay(bad) != 1) return 7;
  if (replay(capture)) return 8;
  return replay(capture);
}
} // namespace

extern "C" [[gnu::used]] const char gz12_identity[] = "ESPFC-GZ12-HOST-ONLY-v1";

extern "C" [[noreturn, gnu::force_align_arg_pointer]] void _start()
{
  const int status = check();
  asm volatile("syscall" : : "a"(60L), "D"(long(status)) : "rcx", "r11", "memory");
  __builtin_unreachable();
}
