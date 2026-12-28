#if !defined(__linux__) || !defined(__x86_64__) || defined(__ILP32__) || GZ12_HOST_ONLY != 1 || \
    defined(ARDUINO) || defined(ESP_PLATFORM) || defined(ESP32) || defined(ESP32S2) || defined(ESP32S3) || \
    defined(ESP32C3) || defined(ARCH_RP2040) || defined(ARCH_RP2350) || defined(PLATFORMIO) || \
    !defined(UNIT_TEST) || !defined(GZ12_HEALTH_ONLY) || defined(ESPFC_PRODUCTION)
#error "GZ12 requires standalone Linux x86-64 host"
#endif

#include "Model.hpp"

static_assert(Hal::ESC_PROTOCOL_DISABLED == ESPFC_OUTPUT_PROTOCOL);
static_assert(ESPFC_FEATURE_MASK == 0);

// Freestanding compiler support. No libc or platform runtime.
extern "C" void* memset(void* dest, int value, size_t count)
{
  auto bytes = static_cast<volatile unsigned char*>(dest);
  for (size_t i = 0; i < count; ++i) bytes[i] = static_cast<unsigned char>(value);
  return dest;
}

extern "C" [[gnu::used]] const char gz12_model_identity[] = "ESPFC-GZ12-HEALTH-REPLAY-v1";

namespace {
volatile uint32_t nowUs;
struct Observation
{
  unsigned step;
  uint32_t us;
  bool gyroOk;
  bool accelOk;
};

// Synthetic read outcomes only. The 500 us poll must not consume a sample.
constexpr Observation records[] = {
  {0, 0, true, false}, {1, 500, false, true}, {2, 1000, false, true},
  {3, 2000, true, false}, {4, 3000, true, false},
};
} // namespace

extern "C" unsigned long micros()
{
  return nowUs;
}

namespace Hal {
[[noreturn]] void abort(const char*)
{
  __builtin_trap();
}
}

namespace {
int replay(Espfc::Model& model, const Observation (&frames)[5])
{
  for (unsigned i = 0; i < 5; ++i)
    if (frames[i].step != i || (i ? frames[i].us <= frames[i - 1].us : frames[i].us != 0)) return 1;

  auto& state = model.state;
  auto& gyro = state.gyro;
  auto& accel = state.accel;
  gyro.timer.setInterval(1000);
  state.loopTimer.setRate(1000, 2);
  accel.timer.setRate(1000, 2);
  unsigned dueMask = 0, loopMask = 0;
  for (const auto& frame : frames)
  {
    nowUs = frame.us;
    if (!gyro.timer.checkPeriodic()) continue;
    dueMask |= 1u << frame.step;
    const bool armed = model.isModeActive(Espfc::MODE_ARMED);
    if (armed || gyro.timer.last != frame.us) return 2;
    gyro.health.observe(frame.gyroOk, micros(), state.loopTimer.interval, armed);
    if (state.loopTimer.syncTo(gyro.timer)) loopMask |= 1u << frame.step;
    if (accel.timer.syncTo(gyro.timer)) accel.health.observe(frame.accelOk, micros());
    if (gyro.health.valid != frame.gyroOk || gyro.health.readyAt(micros(), state.loopTimer.interval) ||
        accel.health.readyAt(micros(), accel.timer.interval) || model.attitudeReady(micros())) return 3;
  }
  if (dueMask != 29 || loopMask != 20 || accel.timer.iteration != 2 || state.loopTimer.iteration != 2) return 4;
  if (gyro.health.good != 3 || gyro.health.bad != 1 || gyro.health.last != 3000 ||
      gyro.health.configured || gyro.health.controlled || gyro.health.fault) return 5;
  if (accel.health.good != 1 || accel.health.bad != 1 || accel.health.last != 1000 ||
      accel.health.valid || accel.health.consecutiveErrors != 1) return 6;
  nowUs = 10999;
  if (!accel.health.sampleFresh(micros(), accel.timer.interval)) return 7;
  nowUs = 11000;
  if (accel.health.sampleFresh(micros(), accel.timer.interval)) return 8;
  return 0;
}
} // namespace

extern "C" [[noreturn, gnu::force_align_arg_pointer]] void _start()
{
  Espfc::Model model;
  Observation bad[] = {records[0], records[1], records[2], records[3], records[4]};
  bad[2].step = 1;
  int status = replay(model, bad) == 1 ? 0 : 9;
  bad[2] = records[2];
  bad[2].us = 499;
  if (replay(model, bad) != 1) status = 10;
  if (!status) status = replay(model, records);
  asm volatile("syscall" : : "a"(60L), "D"(long(status)) : "rcx", "r11", "memory");
  __builtin_unreachable();
}
