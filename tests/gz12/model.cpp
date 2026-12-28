#if !defined(__linux__) || !defined(__x86_64__) || defined(__ILP32__) || GZ12_HOST_ONLY != 1 || \
    defined(ARDUINO) || defined(ESP_PLATFORM) || defined(ESP32) || defined(ESP32S2) || defined(ESP32S3) || \
    defined(ESP32C3) || defined(ARCH_RP2040) || defined(ARCH_RP2350) || defined(PLATFORMIO) || \
    (defined(UNIT_TEST) != defined(GZ12_LINK_DIAGNOSTIC)) || defined(ESPFC_PRODUCTION)
#error "GZ12 requires standalone Linux x86-64 host"
#endif

#include "Model.hpp"

extern "C" [[gnu::used]] const char gz12_model_identity[] = "ESPFC-GZ12-MODEL-AUDIT-v1";

extern "C" [[noreturn, gnu::force_align_arg_pointer]] void _start()
{
  Espfc::Model model;
  // Observe the entire object without calling any methods or exporting state.
  asm volatile("" : : "m"(model) : "memory");
  asm volatile("syscall" : : "a"(60L), "D"(0L) : "rcx", "r11", "memory");
  __builtin_unreachable();
}
