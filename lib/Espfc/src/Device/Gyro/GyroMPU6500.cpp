#include "GyroMPU6500.hpp"
#include "Hal/FastCode.hpp"

namespace Espfc::Device::Gyro {

constexpr uint8_t MPU6050_RA_WHO_AM_I = 0x75;
constexpr uint8_t MPU6500_ACCEL_CONF2 = 0x1D;
constexpr uint8_t MPU6500_WHOAMI_DEFAULT_VALUE = 0x70;
constexpr uint8_t MPU6500_WHOAMI_ALT_VALUE = 0x75;

constexpr uint8_t MPU6500_REG_CONFIG = 0x1A;
constexpr uint8_t MPU6500_REG_GYRO_CONFIG = 0x1B;
constexpr uint8_t MPU6500_REG_ACCEL_CONFIG = 0x1C;

constexpr uint8_t MPU6500_GYRO_RANGE_MASK = 0x18;
constexpr uint8_t MPU6500_ACCEL_RANGE_MASK = 0x18;
constexpr uint8_t MPU6500_DLPF_MASK = 0x07;
constexpr uint8_t MPU6500_FCHOICE_MASK = 0x03;

GyroDeviceType GyroMPU6500::getType() const
{
  return GYRO_MPU6500;
}

void GyroMPU6500::setDLPFMode(uint8_t mode)
{
  GyroMPU6050::setDLPFMode(mode);
  _bus->writeByte(_addr, MPU6500_ACCEL_CONF2, mode);
}

bool GyroMPU6500::testConnection()
{
  uint8_t whoami = 0;
  if (_bus->readByte(_addr, MPU6050_RA_WHO_AM_I, &whoami) != 1) return false;
  setChipId(whoami);
  return whoami == MPU6500_WHOAMI_DEFAULT_VALUE || whoami == MPU6500_WHOAMI_ALT_VALUE;
}

bool GyroMPU6500::verifyConfiguration()
{
  if (!_bus) return false;

  uint8_t config = 0;
  uint8_t gyroConfig = 0;
  uint8_t accelConfig = 0;

  if (_bus->readByte(_addr, MPU6500_REG_CONFIG, &config) != 1)
  {
    return false;
  }

  if (_bus->readByte(_addr, MPU6500_REG_GYRO_CONFIG, &gyroConfig) != 1)
  {
    return false;
  }

  if (_bus->readByte(_addr, MPU6500_REG_ACCEL_CONFIG, &accelConfig) != 1)
  {
    return false;
  }

  if ((config & MPU6500_DLPF_MASK) != (_dlpf & MPU6500_DLPF_MASK))
  {
    return false;
  }

  if ((gyroConfig & MPU6500_GYRO_RANGE_MASK) != 0x18)
  {
    return false;
  }

  if ((gyroConfig & MPU6500_FCHOICE_MASK) != 0)
  {
    return false;
  }

  if ((accelConfig & MPU6500_ACCEL_RANGE_MASK) != 0x18)
  {
    return false;
  }

  return testConnection();
}
int FAST_CODE_ATTR GyroMPU6500::readGyro(VectorInt16& v)
{
  if (!_bus) return 0;

  VectorInt16 sample{};

  if (GyroMPU6050::readGyro(sample) != 1)
  {
    return 0;
  }

  if (_bus->isSPI())
  {
    const bool allZero =
        sample.x == 0 &&
        sample.y == 0 &&
        sample.z == 0;

    const bool allOnes =
        sample.x == -1 &&
        sample.y == -1 &&
        sample.z == -1;

    if (allZero || allOnes)
    {
      uint8_t whoami = 0;

      if (_bus->readByte(_addr, MPU6050_RA_WHO_AM_I, &whoami) != 1)
      {
        return 0;
      }

      if (whoami != MPU6500_WHOAMI_DEFAULT_VALUE &&
          whoami != MPU6500_WHOAMI_ALT_VALUE)
      {
        return 0;
      }
    }
  }

  v = sample;

  return 1;
}

} // namespace Espfc::Device::Gyro
