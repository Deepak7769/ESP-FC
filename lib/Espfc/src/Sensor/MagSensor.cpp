#include "MagSensor.hpp"
#include "Hal/Time.hpp"
#include <cmath>

#ifdef abs
#undef abs
#endif

namespace Espfc::Sensor {

MagSensor::MagSensor(Model& model): _model(model) {}

int MagSensor::begin()
{
  auto& mag = _model.state.mag;

  _mag = nullptr;
  mag.sampleValid = false;
  mag.fusionValid = false;
  mag.rawSeen = false;
  mag.calibratedThisBoot = false;
  mag.lastSampleUs = 0;
  mag.lastChangeUs = 0;
  mag.lastFusionUs = 0;

  if (!_model.magActive()) return 0;

  _mag = _model.state.mag.dev;
  if (!_mag) return 0;

  if (_model.state.mag.timer.rate < 5)
  {
    _mag = nullptr;
    return 0;
  }

  // by default use eeprom calibration settings
  _model.state.mag.calibrationState = CALIBRATION_IDLE;
  _model.state.mag.calibrationValid = true;

  reload(MODEL_CHANGE_FILTER);

  _model.logger.info()
      .log("MAG INIT")
      .log(Device::MagDevice::getName(_mag->getType()))
      .log(_mag->getAddress())
      .logln(_model.state.mag.timer.rate);

  return 1;
}

int MagSensor::reload(ModelChangeEvent event)
{
  switch (event)
  {
    case MODEL_CHANGE_FILTER:
      if (_model.magActive())
      {
        for (size_t i = 0; i < AXIS_COUNT_RPY; i++)
        {
          _model.state.mag.filter[i].begin(_model.config.mag.filter, _model.state.mag.timer.rate);
        }
      }
      break;
    default:
      break;
  }
  return 1;
}

int MagSensor::update()
{
  int status = read();

  if (status) filter();

  return status;
}

int MagSensor::read()
{
  if (!_mag || !_model.magActive() || !_model.state.mag.timer.check()) return 0;

  Utils::Stats::Measure measure(_model.state.stats, COUNTER_MAG_READ);

  auto& mag = _model.state.mag;
  VectorInt16 raw{};

  if (_mag->readMag(raw) != 1 ||
      (raw.x == 0 && raw.y == 0 && raw.z == 0) ||
      raw.x == -32768 || raw.x == 32767 ||
      raw.y == -32768 || raw.y == 32767 ||
      raw.z == -32768 || raw.z == 32767)
  {
    mag.sampleValid = false;
    mag.fusionValid = false;
    return 0;
  }

  const uint32_t now = micros();

  if (!mag.rawSeen ||
      raw.x != mag.raw.x ||
      raw.y != mag.raw.y ||
      raw.z != mag.raw.z)
  {
    mag.rawSeen = true;
    mag.lastChangeUs = now;
  }

  mag.raw = raw;

  return 1;
}

int MagSensor::filter()
{
  if (!_mag || !_model.magActive()) return 0;

  Utils::Stats::Measure measure(_model.state.stats, COUNTER_MAG_FILTER);

  auto& mag = _model.state.mag;

  const auto converted = _mag->convert(mag.raw);

  if (!std::isfinite(converted.x) ||
      !std::isfinite(converted.y) ||
      !std::isfinite(converted.z))
  {
    mag.sampleValid = false;
    mag.fusionValid = false;
    return 0;
  }

  mag.adc = converted;

  align(mag.adc, _model.config.mag.align);
  _model.state.mag.adc = _model.state.boardAlignment.apply(_model.state.mag.adc);

  for (size_t i = 0; i < AXIS_COUNT_RPY; i++)
  {
    _model.state.mag.adc.set(i, _model.state.mag.filter[i].update(_model.state.mag.adc[i]));
  }

  const bool idle =
      mag.calibrationState == CALIBRATION_IDLE;

  calibrate();

  const float norm2 = mag.adc.dot(mag.adc);
  const uint32_t now = micros();

  mag.sampleValid =
      idle &&
      mag.calibrationState == CALIBRATION_IDLE &&
      mag.calibrationValid &&
      std::isfinite(norm2) &&
      norm2 > 1e-12f &&
      mag.rawSeen &&
      now - mag.lastChangeUs < 1000000u;

  if (mag.sampleValid)
  {
    mag.lastSampleUs = now;
  }
  else
  {
    mag.fusionValid = false;
  }

  return 1;
}

void MagSensor::calibrate()
{
  switch (_model.state.mag.calibrationState)
  {
    case CALIBRATION_IDLE:
      if (_model.state.mag.calibrationValid)
      {
        _model.state.mag.adc -= _model.state.mag.calibrationOffset;
        _model.state.mag.adc *= _model.state.mag.calibrationScale;
      }
      break;
    case CALIBRATION_START:
      resetCalibration();
      _model.state.mag.calibrationSamples = 30 * _model.state.mag.timer.rate;
      _model.state.mag.calibrationState = CALIBRATION_UPDATE;
      break;
    case CALIBRATION_UPDATE:
      updateCalibration();
      _model.state.mag.calibrationSamples--;
      if (_model.state.mag.calibrationSamples <= 0) _model.state.mag.calibrationState = CALIBRATION_APPLY;
      break;
    case CALIBRATION_APPLY:
      applyCalibration();
      _model.state.mag.calibrationState = CALIBRATION_SAVE;
      break;
    case CALIBRATION_SAVE:
      _model.finishCalibration();
      _model.state.mag.calibrationState = CALIBRATION_IDLE;
      break;
    default:
      _model.state.mag.calibrationState = CALIBRATION_IDLE;
      break;
  }
}

void MagSensor::resetCalibration()
{
  _model.state.mag.calibrationMin = VectorFloat();
  _model.state.mag.calibrationMax = VectorFloat();
  _model.state.mag.calibrationValid = false;
  _model.state.mag.calibratedThisBoot = false;
  _model.state.mag.sampleValid = false;
  _model.state.mag.fusionValid = false;
}

void MagSensor::updateCalibration()
{
  for (int i = 0; i < AXIS_COUNT_RPY; i++)
  {
    if (_model.state.mag.adc[i] < _model.state.mag.calibrationMin[i])
    {
      _model.state.mag.calibrationMin.set(i, _model.state.mag.adc[i]);
    }
    if (_model.state.mag.adc[i] > _model.state.mag.calibrationMax[i])
    {
      _model.state.mag.calibrationMax.set(i, _model.state.mag.adc[i]);
    }
  }
}

void MagSensor::applyCalibration()
{
  const float EPSILON = 0.001f;

  // verify calibration data and find biggest range
  float maxRange = -1;
  for (int i = 0; i < AXIS_COUNT_RPY; i++)
  {
    if (_model.state.mag.calibrationMin[i] > -EPSILON) return;
    if (_model.state.mag.calibrationMax[i] < EPSILON) return;
    if ((_model.state.mag.calibrationMax[i] - _model.state.mag.calibrationMin[i]) > maxRange)
    {
      maxRange = _model.state.mag.calibrationMax[i] - _model.state.mag.calibrationMin[i];
    }
  }

  // probably incomplete data, must be positive
  if (maxRange <= 0) return;

  VectorFloat scale(1.f, 1.f, 1.f);
  VectorFloat offset(0.f, 0.f, 0.f);

  for (int i = 0; i < AXIS_COUNT_RPY; i++)
  {
    const float range = (_model.state.mag.calibrationMax[i] - _model.state.mag.calibrationMin[i]);
    const float bias = (_model.state.mag.calibrationMax[i] + _model.state.mag.calibrationMin[i]) * 0.5f;

    if (std::abs(range) < EPSILON) return; // incomplete data

    scale.set(i, maxRange / range); // makes everything the same range
    offset.set(i, bias);            // level bias
  }

  _model.state.mag.calibrationScale = scale;
  _model.state.mag.calibrationOffset = offset;
  _model.state.mag.calibrationValid = true;
  _model.state.mag.calibratedThisBoot = true;
}

} // namespace Espfc::Sensor
