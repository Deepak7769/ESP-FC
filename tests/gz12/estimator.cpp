#if !defined(__linux__) || !defined(__x86_64__) || defined(__ILP32__) || GZ12_HOST_ONLY != 1 || \
    defined(ARDUINO) || defined(ESP_PLATFORM) || defined(ESP32) || defined(ESP32S2) || defined(ESP32S3) || \
    defined(ESP32C3) || defined(ARCH_RP2040) || defined(ARCH_RP2350) || defined(PLATFORMIO) || \
    defined(UNIT_TEST) || defined(ESPFC_PRODUCTION)
#error "GZ12 requires standalone Linux x86-64 host"
#endif

#include "../../lib/AHRS/src/Mahony.cpp"
#include "Utils/Timer.cpp"

namespace {
volatile uint32_t simulatedUs;
struct Frame
{
  unsigned step;
  uint32_t us;
  float gx, gy, gz, ax, ay, az;
};

// Synthetic sensor axes, rad/s and m/s^2. No motion command.
constexpr Frame frames[] = {
  {0, 0, 0, 0, 0, 0, 0, 9.81f},
  {1, 1000, 0, 0, 0, 0, 0, 9.81f},
  {2, 2000, 0, 0, 0.2f, 0, 0, 9.81f},
  {3, 4000, 0, 0, 0.2f, 0, 0, 9.81f},
};
volatile float trace[4][4];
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
int replay(const Frame (&data)[4])
{
  for (unsigned i = 0; i < 4; ++i)
    if (data[i].step != i || (i ? data[i].us <= data[i - 1].us : data[i].us != 0)) return 1;

  Espfc::Utils::Timer timer;
  timer.setInterval(1000);
  Mahony estimator;
  estimator.begin(timer.rate);
  constexpr float expectedZ[] = {0, 0, 0.0001f, 0.0003f};
  for (const auto& f : data)
  {
    simulatedUs = f.us;
    if (!timer.check() || timer.last != f.us || timer.iteration != f.step + 1) return 2;
    if (f.step) estimator.setDelta(timer.delta * 1e-6f);
    estimator.update(f.gx, f.gy, f.gz, f.ax, f.ay, f.az);
    const auto q = estimator.getQuaternion();
    auto row = trace[f.step];
    row[0] = q.w;
    row[1] = q.x;
    row[2] = q.y;
    row[3] = q.z;
    if (!(row[0] > 0.999f && row[0] <= 1.001f && row[1] == 0 && row[2] == 0 &&
          __builtin_fabsf(row[3] - expectedZ[f.step]) < 1e-7f)) return 3;
  }
  return 0;
}

int check()
{
  Frame bad[] = {frames[0], frames[1], frames[2], frames[3]};
  bad[2].step = 1;
  if (replay(bad) != 1) return 4;
  bad[2] = frames[2];
  bad[2].us = 999;
  if (replay(bad) != 1) return 5;
  bad[2].us = 1500;
  if (replay(bad) != 2) return 6;
  if (replay(frames)) return 7;
  return replay(frames);
}
} // namespace

extern "C" [[gnu::used]] const char gz12_identity[] = "ESPFC-GZ12-ESTIMATOR-v1";

extern "C" [[noreturn, gnu::force_align_arg_pointer]] void _start()
{
  const int status = check();
  asm volatile("syscall" : : "a"(60L), "D"(long(status)) : "rcx", "r11", "memory");
  __builtin_unreachable();
}
