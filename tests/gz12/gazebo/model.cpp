#if !defined(__linux__) || !defined(__x86_64__) || defined(__ILP32__) || GZ12_HOST_ONLY != 1 || \
    defined(ARDUINO) || defined(ESP_PLATFORM) || defined(ESP32) || defined(ESP32S2) || defined(ESP32S3) || \
    defined(ESP32C3) || defined(ARCH_RP2040) || defined(ARCH_RP2350) || defined(PLATFORMIO) || \
    !defined(UNIT_TEST) || !defined(GZ12_MODEL_ONLY) || defined(ESPFC_PRODUCTION)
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

extern "C" [[gnu::used]] const char gz12_model_identity[] = "ESPFC-GZ12-MODEL-CONSTRUCTION-v1";

extern "C" [[noreturn, gnu::force_align_arg_pointer]] void _start()
{
  Espfc::Model model;
  // Observe the entire object without calling any methods or exporting state.
  asm volatile("" : : "m"(model) : "memory");
  asm volatile("syscall" : : "a"(60L), "D"(0L) : "rcx", "r11", "memory");
  __builtin_unreachable();
}
