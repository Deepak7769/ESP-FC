#include "BaroBMP280.hpp"
#include "Hal/Time.hpp"
#include <cmath>

namespace Espfc::Device::Baro {

constexpr uint8_t BMP280_ADDRESS_FIRST = 0x76;
constexpr uint8_t BMP280_ADDRESS_SECOND = 0x77;
constexpr uint8_t BMP280_WHOAMI_ID = 0x58;

constexpr uint8_t BMP280_WHOAMI_REG = 0xD0;
constexpr uint8_t BMP280_VERSION_REG = 0xD1;
constexpr uint8_t BMP280_RESET_REG = 0xE0;
constexpr uint8_t BMP280_RESET_VAL = 0xB6;

constexpr uint8_t BMP280_CALIB_REG = 0x88;
constexpr uint8_t BMP280_CAL26_REG = 0xE1; // R calibration stored in 0xE1-0xF0

constexpr uint8_t BMP280_STATUS_REG = 0xF3;
constexpr uint8_t BMP280_CONTROL_REG = 0xF4;
constexpr uint8_t BMP280_CONFIG_REG = 0xF5;
constexpr uint8_t BMP280_PRESSURE_REG = 0xF7;
constexpr uint8_t BMP280_TEMPERATURE_REG = 0xFA;

constexpr uint8_t BMP280_MODE_NORMAL = 0x03;

constexpr uint8_t BMP280_FILTER_OFF = 0x00;
constexpr uint8_t BMP280_FILTER_X2 = 0x01;
constexpr uint8_t BMP280_FILTER_X4 = 0x02;
constexpr uint8_t BMP280_FILTER_X8 = 0x03;
constexpr uint8_t BMP280_FILTER_X16 = 0x04;

constexpr uint8_t BMP280_SAMPLING_X1 = 1;
constexpr uint8_t BMP280_SAMPLING_X2 = 2;
constexpr uint8_t BMP280_SAMPLING_X4 = 3;
constexpr uint8_t BMP280_SAMPLING_X8 = 4;

int BaroBMP280::begin(Hal::BusDevice* bus)
{
  return begin(bus, BMP280_ADDRESS_FIRST) ? 1 : begin(bus, BMP280_ADDRESS_SECOND) ? 1 : 0;
}

int BaroBMP280::begin(Hal::BusDevice* bus, uint8_t addr)
{
  setBus(bus, addr);

  if (!testConnection()) return 0;

  if (_bus->read(_addr, BMP280_CALIB_REG,
                 sizeof(CalibrationData),
                 reinterpret_cast<uint8_t*>(&_cal)) !=
      static_cast<int>(sizeof(CalibrationData)))
  {
    return 0;
  }

  if (_cal.dig_P1 == 0 || _cal.dig_P1 == 0xffff)
  {
    return 0;
  }

  if (!writeReg(BMP280_RESET_REG, BMP280_RESET_VAL))
  {
    return 0;
  }

  delay(2);

  if (!writeReg(BMP280_CONFIG_REG, BMP280_FILTER_X4 << 2))
  {
    return 0;
  }

  if (!writeReg(BMP280_CONTROL_REG,
                BMP280_SAMPLING_X2 << 5 |
                BMP280_SAMPLING_X8 << 2 |
                BMP280_MODE_NORMAL))
  {
    return 0;
  }

  delay(20);

  return 1;
}

BaroDeviceType BaroBMP280::getType() const
{
  return BARO_BMP280;
}

float BaroBMP280::readTemperature()
{
  float T = (_t_fine * 5 + 128) >> 8;
  return T * 0.01f;
}

float BaroBMP280::readPressure()
{
  if (!readMesurment()) return NAN;

  int32_t adc_T = _raw_temp;
  adc_T >>= 4;

  int32_t vart1 = ((((adc_T >> 3) - ((int32_t)_cal.dig_T1 << 1))) * ((int32_t)_cal.dig_T2)) >> 11;
  int32_t vart2 = (((((adc_T >> 4) - ((int32_t)_cal.dig_T1)) * ((adc_T >> 4) - ((int32_t)_cal.dig_T1))) >> 12) *
                   ((int32_t)_cal.dig_T3)) >>
                  14;
  _t_fine = vart1 + vart2;
  //_t_fine += ((var1 + var2) - _t_fine + 4) >> 3; // smooth t_fine

  int32_t adc_P = _raw_pressure;
  adc_P >>= 4;

  int64_t var1 = ((int64_t)_t_fine) - 128000;
  int64_t var2 = var1 * var1 * (int64_t)_cal.dig_P6;
  var2 += ((var1 * (int64_t)_cal.dig_P5) << 17);
  var2 += (((int64_t)_cal.dig_P4) << 35);
  var1 = ((var1 * var1 * (int64_t)_cal.dig_P3) >> 8) + ((var1 * (int64_t)_cal.dig_P2) << 12);
  var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)_cal.dig_P1) >> 33;

  if (var1 == 0)
  {
    return NAN;
  }
  int64_t p = 1048576 - adc_P;
  p = (((p << 31) - var2) * 3125) / var1;
  var1 = (((int64_t)_cal.dig_P9) * (p >> 13) * (p >> 13)) >> 25;
  var2 = (((int64_t)_cal.dig_P8) * p) >> 19;

  p = ((p + var1 + var2) >> 8) + (((int64_t)_cal.dig_P7) << 4);

  return ((float)p) / 256.f; // Pa
}

void BaroBMP280::setMode(BaroDeviceMode mode)
{
  (void)mode;
}

int BaroBMP280::getDelay(BaroDeviceMode mode) const
{
  switch (mode)
  {
    case BARO_MODE_TEMP:
      return 0;
    default:
      // return 5500; // if sapling X1
      // return 7500; // if sampling X2
      // return 11500;  // if sampling X4
      return 19500; // if sampling X8
                    // return 37500;  // if sampling X16
  }
}

bool BaroBMP280::testConnection()
{
  uint8_t whoami = 0;
  if (_bus->read(_addr, BMP280_WHOAMI_REG, 1, &whoami) != 1) return false;
  setChipId(whoami);
  if (whoami != BMP280_WHOAMI_ID) return false;
  return true;
}

bool BaroBMP280::readMesurment()
{
  uint8_t buffer[6] = {};

  if (_bus->readFast(
        _addr, BMP280_PRESSURE_REG, 6, buffer) != 6)
  {
    return false;
  }

  const int32_t pressure =
    buffer[2] | (buffer[1] << 8) | (buffer[0] << 16);

  const int32_t temperature =
    buffer[5] | (buffer[4] << 8) | (buffer[3] << 16);

  if ((pressure >> 4) == 0x80000 ||
      (temperature >> 4) == 0x80000 ||
      pressure == 0 ||
      pressure == 0xffffff)
  {
    return false;
  }

  _raw_pressure = pressure;
  _raw_temp = temperature;

  return true;
}

int8_t BaroBMP280::writeReg(uint8_t reg, uint8_t val)
{
  return _bus->write(_addr, reg, 1, &val);
}

} // namespace Espfc::Device::Baro
