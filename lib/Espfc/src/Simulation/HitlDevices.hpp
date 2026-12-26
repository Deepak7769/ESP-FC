#pragma once

#if defined(ESPFC_HITL)

#include "Device/GyroDevice.hpp"
#include "Device/MagDevice.hpp"
#include "Device/BaroDevice.hpp"
#include "Simulation/HitlProtocol.hpp"

namespace Espfc::Simulation {

struct Sample
{
  SensorFrame frame{};
  bool valid = false;
  bool gyroConsumed = true;
};

inline Sample sample{};

class HitlGyro final : public Device::GyroDevice
{
public:
  int begin(Hal::BusDevice*) override
  {
    return 1;
  }

  int begin(Hal::BusDevice*, uint8_t) override
  {
    return 1;
  }

  DeviceType getType() const override
  {
    return GYRO_MPU6500;
  }

  int readGyro(VectorInt16& v) override
  {
    if (!sample.valid || sample.gyroConsumed)
    {
      return 0;
    }

    v.x = sample.frame.gyro[0];
    v.y = sample.frame.gyro[1];
    v.z = sample.frame.gyro[2];

    sample.gyroConsumed = true;
    return 1;
  }

  int readAccel(VectorInt16& v) override
  {
    if (!sample.valid) return 0;

    v.x = sample.frame.accel[0];
    v.y = sample.frame.accel[1];
    v.z = sample.frame.accel[2];

    return 1;
  }

  void setDLPFMode(uint8_t) override {}

  int getRate() const override
  {
    return ESPFC_HITL_RATE;
  }

  void setRate(int) override {}

  bool testConnection() override
  {
    return sample.valid;
  }

  bool verifyConfiguration() override
  {
    return ESPFC_HITL_RATE == 250;
  }
};

class HitlMag final : public Device::MagDevice
{
public:
  int begin(Hal::BusDevice*) override
  {
    return 1;
  }

  int begin(Hal::BusDevice*, uint8_t) override
  {
    return 1;
  }

  DeviceType getType() const override
  {
    return MAG_QMC5883P;
  }

  int readMag(VectorInt16& v) override
  {
    if (!sample.valid) return 0;

    v.x = sample.frame.mag[0];
    v.y = sample.frame.mag[1];
    v.z = sample.frame.mag[2];

    return 1;
  }

  const VectorFloat convert(
      const VectorInt16& v) const override
  {
    return VectorFloat(
        v.x * 0.1f,
        v.y * 0.1f,
        v.z * 0.1f);
  }

  int getRate() const override
  {
    return 50;
  }

  bool testConnection() override
  {
    return sample.valid;
  }
};

class HitlBaro final : public Device::BaroDevice
{
public:
  int begin(Hal::BusDevice*) override
  {
    return 1;
  }

  int begin(Hal::BusDevice*, uint8_t) override
  {
    return 1;
  }

  DeviceType getType() const override
  {
    return BARO_BMP280;
  }

  float readTemperature() override
  {
    return sample.frame.temperatureCentiC * 0.01f;
  }

  float readPressure() override
  {
    return static_cast<float>(
        sample.frame.pressurePa);
  }

  int getDelay(BaroDeviceMode) const override
  {
    return 10000;
  }

  void setMode(BaroDeviceMode) override {}

  bool testConnection() override
  {
    return sample.valid;
  }
};

inline HitlGyro gyro;
inline HitlMag mag;
inline HitlBaro baro;

} // namespace Espfc::Simulation

#endif
