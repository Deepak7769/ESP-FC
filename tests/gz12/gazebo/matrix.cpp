#if !defined(__linux__) || !defined(__x86_64__) || defined(__ILP32__) || GZ12_MATRIX_ONLY != 1 || \
    defined(ARDUINO) || defined(ESP_PLATFORM) || defined(ESP32) || defined(ESP32S2) || defined(ESP32S3) || \
    defined(ESP32C3) || defined(ARCH_RP2040) || defined(ARCH_RP2350) || defined(PLATFORMIO) || defined(UNIT_TEST)
#error "GZ12 matrix host only"
#endif
#include <helper_3dmath.hpp>

namespace {
volatile int16_t samples[][3] = {{4, -8, 12}, {-16, 20, -24}, {0, 0, 0}};
volatile float result[3];

[[gnu::noinline]] bool matches(RotationMatrixFloat& matrix, VectorFloat input, VectorFloat expected)
{
  const auto v = matrix.apply(input);
  result[0] = v.x;
  result[1] = v.y;
  result[2] = v.z;
  return __builtin_fabsf(result[0] - expected.x) < 0.00001f &&
         __builtin_fabsf(result[1] - expected.y) < 0.00001f &&
         __builtin_fabsf(result[2] - expected.z) < 0.00001f;
}

int check()
{
  RotationMatrixFloat identity, quarter;
  quarter.init(VectorFloat{0.f, 0.f, 1.57079632679f});
  const VectorFloat expected[] = {{1, -2, 3}, {-4, 5, -6}, {0, 0, 0}};
  for (unsigned i = 0; i < 3; ++i)
  {
    const VectorInt16 counts{samples[i][0], samples[i][1], samples[i][2]};
    const auto input = static_cast<VectorFloat>(counts) * 0.25f;
    const auto& ref = expected[i];
    if (!matches(identity, input, ref)) return 1;
    if (!matches(quarter, input, VectorFloat{ref.y, -ref.x, ref.z})) return 2;
  }
  return 0;
}
}

extern "C" [[noreturn, gnu::force_align_arg_pointer]] void _start()
{
  const int status = check();
  asm volatile("syscall" : : "a"(60L), "D"(long(status)) : "rcx", "r11", "memory");
  __builtin_unreachable();
}
