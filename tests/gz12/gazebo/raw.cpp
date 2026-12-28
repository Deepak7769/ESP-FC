#if !defined(__linux__) || !defined(__x86_64__) || defined(__ILP32__) || GZ12_HOST_ONLY != 1 || \
    defined(ARDUINO) || defined(ESP_PLATFORM) || defined(ESP32) || defined(ESP32S2) || defined(ESP32S3) || \
    defined(ESP32C3) || defined(ARCH_RP2040) || defined(ARCH_RP2350) || defined(PLATFORMIO) || \
    !defined(UNIT_TEST) || !defined(GZ12_RAW_ONLY) || defined(ESPFC_PRODUCTION)
#error "GZ12 requires standalone Linux x86-64 host"
#endif

#include "Model.hpp"
#include "Sensor/BaseSensor.hpp"
#include "Utils/Sma.ipp"

static_assert(Hal::ESC_PROTOCOL_DISABLED == ESPFC_OUTPUT_PROTOCOL);
static_assert(ESPFC_FEATURE_MASK == 0);

// Freestanding compiler support. No libc or platform runtime.
extern "C" void* memset(void* dest, int value, size_t count)
{
  auto bytes = static_cast<volatile unsigned char*>(dest);
  for (size_t i = 0; i < count; ++i) bytes[i] = static_cast<unsigned char>(value);
  return dest;
}

extern "C" [[gnu::used]] const char gz12_model_identity[] = "ESPFC-GZ12-RAW-REPLAY-v1";

namespace {
volatile uint32_t nowUs;
struct Observation
{
  unsigned step;
  uint32_t us;
  unsigned length;
  uint8_t bytes[6];
};

// Big-endian signed XYZ counts. Step 1 is early and step 2 is truncated.
constexpr Observation records[] = {
  {0, 0, 6, {0, 2, 255, 252, 0, 6}},
  {1, 500, 6, {0, 7, 0, 7, 0, 7}},
  {2, 1000, 5, {0, 1, 0, 2, 0}},
  {3, 2000, 6, {255, 254, 0, 8, 255, 250}},
  {4, 3000, 6, {128, 0, 127, 255, 255, 255}},
};

struct RawFixture
{
  Espfc::Sensor::BaseSensor sensor;
  Espfc::Utils::Sma<VectorFloat, 2> average;
  VectorFloat result{};

  bool consume(Observation frame)
  {
    if (frame.length != sizeof(frame.bytes)) return false;
    VectorInt16 raw{};
    sensor.toVector(raw, frame.bytes);
    VectorFloat counts = static_cast<VectorFloat>(raw);
    sensor.align(counts, Espfc::ALIGN_CW90_DEG);
    result = average.update(counts);
    return true;
  }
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
  RawFixture fixture;
  constexpr float expected[5][3] = {
    {-2, -1, 3}, {}, {-2, -1, 3}, {2, 0, 0}, {16387.5f, 16385, -3.5f}
  };
  gyro.timer.setInterval(1000);
  state.loopTimer.setRate(1000, 2);
  unsigned dueMask = 0, loopMask = 0;
  for (const auto& frame : frames)
  {
    nowUs = frame.us;
    if (!gyro.timer.checkPeriodic()) continue;
    dueMask |= 1u << frame.step;
    const bool armed = model.isModeActive(Espfc::MODE_ARMED);
    if (armed || gyro.timer.last != frame.us) return 2;
    const bool ok = fixture.consume(frame);
    const auto& reference = expected[frame.step];
    if (ok != (frame.step != 2) || fixture.result.x != reference[0] ||
        fixture.result.y != reference[1] || fixture.result.z != reference[2]) return 7;
    gyro.health.observe(ok, micros(), state.loopTimer.interval, armed);
    if (state.loopTimer.syncTo(gyro.timer)) loopMask |= 1u << frame.step;
    if (gyro.health.valid != ok || gyro.health.readyAt(micros(), state.loopTimer.interval) ||
        model.attitudeReady(micros())) return 3;
  }
  if (dueMask != 29 || loopMask != 20 || state.loopTimer.iteration != 2) return 4;
  if (gyro.health.good != 3 || gyro.health.bad != 1 || gyro.health.last != 3000 ||
      gyro.health.configured || gyro.health.controlled || gyro.health.fault) return 5;
  if (gyro.health.readyAt(micros(), state.loopTimer.interval)) return 6;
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
