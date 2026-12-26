#if defined(ESPFC_HITL)

#include "Hal/HitlSerial.hpp"
#include "Hal/Serial.hpp"

namespace Hal::HitlSerial {

namespace {

SerialUart* port = nullptr;

}

bool begin(uint32_t baud)
{
  port = getSerialUart(0);

  if (!port || baud == 0)
  {
    port = nullptr;
    return false;
  }

  SerialDeviceConfig config{};

  config.baud = baud;
  config.rx_pin = -1;
  config.tx_pin = -1;
  config.inverted = false;
  config.data_bits = 8;
  config.parity = SDC_SERIAL_PARITY_NONE;
  config.stop_bits = SDC_SERIAL_STOP_BITS_1;

  port->begin(config);

  return true;
}

int available()
{
  return port ? port->available() : 0;
}

int read()
{
  return port ? port->read() : -1;
}

size_t availableForWrite()
{
  if (!port) return 0;

  const int available = port->availableForWrite();

  return available > 0
      ? static_cast<size_t>(available)
      : 0;
}

size_t write(const uint8_t* data, size_t length)
{
  if (!port || !data || !length)
  {
    return 0;
  }

  if (availableForWrite() < length)
  {
    return 0;
  }

  return port->write(data, length);
}

} // namespace Hal::HitlSerial

#endif
