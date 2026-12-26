#if defined(ESPFC_HITL)

#include "Hal/HitlSerial.hpp"
#include "Hal/Serial.hpp"

#if defined(ESPFC_HITL_USB_CDC) && \
    !defined(ESPFC_HAL_USB_CDC)
#error "HITL USB CDC requires HAL USB CDC support"
#endif

namespace Hal::HitlSerial {

namespace {

#if defined(ESPFC_HITL_USB_CDC)

SerialUsb* port = nullptr;

#else

SerialUart* port = nullptr;

#endif

}

bool begin(uint32_t baud)
{
#if defined(ESPFC_HITL_USB_CDC)

  port = getSerialUsb();

#else

  port = getSerialUart(0);

#endif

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
  if (!port)
  {
    return 0;
  }

#if defined(ESPFC_HITL_USB_CDC)

  port->completeTx();

#endif

  return port->available();
}

int read()
{
  return port ? port->read() : -1;
}

size_t availableForWrite()
{
  if (!port)
  {
    return 0;
  }

  const int available =
      port->availableForWrite();

  return available > 0
      ? static_cast<size_t>(available)
      : 0;
}

size_t write(
    const uint8_t* data,
    size_t length)
{
  if (!port || !data || !length)
  {
    return 0;
  }

  if (availableForWrite() < length)
  {
    return 0;
  }

#if defined(ESPFC_HITL_USB_CDC)

  const size_t written =
      port->write(data, length);

  port->completeTx();

  return written;

#else

  return port->write(data, length);

#endif
}

} // namespace Hal::HitlSerial

#endif
