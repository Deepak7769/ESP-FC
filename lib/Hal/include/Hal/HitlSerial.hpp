#pragma once

#include <cstddef>
#include <cstdint>

namespace Hal::HitlSerial {

bool begin(uint32_t baud);
int available();
int read();
size_t availableForWrite();
size_t write(const uint8_t* data, size_t length);

}
