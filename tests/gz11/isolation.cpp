#if !defined(__linux__) || !defined(__x86_64__) || defined(__ILP32__) || GZ11_HOST_ONLY != 1 || \
    defined(ARDUINO) || defined(ESP_PLATFORM) || defined(ESP32) || defined(ESP32S2) || defined(ESP32S3) || \
    defined(ESP32C3) || defined(ARCH_RP2040) || defined(ARCH_RP2350) || defined(PLATFORMIO) || \
    defined(UNIT_TEST) || defined(ESPFC_PRODUCTION)
#error "GZ11 requires standalone Linux x86-64 host"
#endif

#include "../../lib/Espfc/src/Utils/Math.hpp"

namespace {
struct FakeBench
{
  volatile int tick;
  volatile int rejected;
  volatile bool fault;

  void reset()
  {
    tick = rejected = 0;
    fault = false;
  }

  bool requestOutput()
  {
    ++rejected;
    return false;
  }
};

int check()
{
  FakeBench bench{};
  if (bench.tick || bench.fault || bench.rejected) return 1;
  ++bench.tick;
  if (Espfc::Utils::deadband<int>(bench.tick, 2) != 0 || bench.requestOutput()) return 2;
  bench.fault = true;
  if (!bench.fault || bench.requestOutput() || bench.rejected != 2) return 3;
  bench.reset();
  if (bench.tick || bench.fault || bench.rejected || bench.requestOutput()) return 4;
  return 0;
}
} // namespace

extern "C" [[gnu::used]] const char gz11_identity[] = "ESPFC-GZ11-HOST-ONLY-v1";

extern "C" [[noreturn, gnu::force_align_arg_pointer]] void _start()
{
  const int status = check();
  asm volatile("syscall" : : "a"(60L), "D"(long(status)) : "rcx", "r11", "memory");
  __builtin_unreachable();
}
