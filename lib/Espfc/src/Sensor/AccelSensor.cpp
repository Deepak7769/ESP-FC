#include "Sensor/AccelSensor.hpp"
#include "Hal/FastCode.hpp"
#include "Hal/Time.hpp"
#include <cmath>

namespace Espfc::Sensor {

static constexpr float ESPFC_FUZZY_ACCEL_ZERO = 0.05f;
static constexpr float ESPFC_FUZZY_GYRO_ZERO = 0.20f;

AccelSensor::AccelSensor(Model& model): _model(model) {}

int AccelSensor::begin()
{
  _model.state.accel.health = {};
  _model.state.accel.adc.store({0.0f, 0.0f, ACCEL_G});

  _gyro = _model.state.gyro.dev;
  if (!_gyro)
  {
    return 0;
  }

  const auto& timer = _model.state.accel.timer;

  if (timer.rate == 0 || timer.interval == 0)
  {
    return 0;
  }

  _model.state.accel.scale = 16.f * ACCEL_G / 32768.f;
  _model.state.accel.biasAlpha = 5.0f / timer.rate;
  _model.state.accel.calibrationState = CALIBRATION_IDLE;

  reload(MODEL_CHANGE_FILTER);
  reload(MODEL_CHANGE_ACCEL);

  _model.logger.info()
      .log("ACCEL INIT")
      .log(Device::GyroDevice::getName(_gyro->getType()))
      .log(_gyro->getAddress())
      .log(timer.rate)
      .log(timer.interval)
      .logln(_model.state.accel.present);

  return 1;
}

int AccelSensor::reload(ModelChangeEvent event)
{
  switch (event)
  {
    case MODEL_CHANGE_FILTER:
      for (size_t i = 0; i < AXIS_COUNT_RPY; i++)
      {
        _filter[i].begin(FilterConfig(FILTER_FIR2, 1), _model.state.accel.timer.rate);
        _model.state.accel.filter[i].begin(_model.config.accel.filter, _model.state.accel.timer.rate);
      }
      break;
    case MODEL_CHANGE_ACCEL:
      _model.state.boardAlignment.init(VectorFloat(Utils::toRad(_model.config.boardAlignment[0]),
                                                   Utils::toRad(_model.config.boardAlignment[1]),
                                                   Utils::toRad(_model.config.boardAlignment[2])));
      _model.state.trimRotation.init(VectorFloat{Utils::toRad(_model.config.accel.trim[1]) * 0.1f,
                                                 Utils::toRad(_model.config.accel.trim[0]) * 0.1f, 0.0f});
      break;
    default:
      break;
  }
  return 1;
}

int FAST_CODE_ATTR AccelSensor::update()
{
  auto& state = _model.state.accel;

  if (!_model.accelActive())
  {
    return 0;
  }

  const uint32_t sampleTime = micros();

  const bool acquired = read() == 1;
  const bool processed = acquired && filter() == 1;

  if (!processed && state.calibrationState != CALIBRATION_IDLE)
  {
    state.calibrationState = CALIBRATION_START;
  }
  state.health.observe(processed, sampleTime);

  return processed ? 1 : 0;
}

int FAST_CODE_ATTR AccelSensor::read()
{
  if (!_model.accelActive() || !_gyro)
  {
    return 0;
  }

  Utils::Stats::Measure measure(
      _model.state.stats,
      COUNTER_ACCEL_READ);

  VectorInt16 raw{};

  if (_gyro->readAccel(raw) != 1)
  {
    return 0;
  }

  _model.state.accel.raw = raw;

  return 1;
}

int FAST_CODE_ATTR AccelSensor::filter()
{
  if (!_model.accelActive())
  {
    return 0;
  }

  Utils::Stats::Measure measure(_model.state.stats, COUNTER_ACCEL_FILTER);

  auto accel = VectorFloat{_model.state.accel.raw} * _model.state.accel.scale;

  align(accel, _model.config.gyro.align);
  accel = _model.state.boardAlignment.apply(accel);

  if (!std::isfinite(accel.x) ||
      !std::isfinite(accel.y) ||
      !std::isfinite(accel.z))
  {
    Utils::GyroHealth::add(
        _model.state.accel.health.invalidSamples);

    return 0;
  }

  for (size_t i = 0; i < AXIS_COUNT_RPY; i++)
  {
    if (_model.config.debug.mode == DEBUG_ACCELEROMETER)
    {
      _model.state.debug[i] = _model.state.accel.raw[i];
    }
    accel.set(i, _filter[i].update(accel[i]));
    accel.set(i, _model.state.accel.filter[i].update(accel[i]));
  }

  if (!std::isfinite(accel.x) ||
      !std::isfinite(accel.y) ||
      !std::isfinite(accel.z))
  {
    Utils::GyroHealth::add(
        _model.state.accel.health.invalidSamples);

    return 0;
  }

  calibrate(accel);

  if (_model.state.accel.calibrationState == CALIBRATION_IDLE)
  {
    accel = _model.state.trimRotation.apply(accel);
  }

  if (!std::isfinite(accel.x) ||
      !std::isfinite(accel.y) ||
      !std::isfinite(accel.z))
  {
    Utils::GyroHealth::add(
        _model.state.accel.health.invalidSamples);

    return 0;
  }

  _model.state.accel.adc.store(accel);

  return 1;
}

void FAST_CODE_ATTR AccelSensor::calibrate(VectorFloat& accel)
{
  auto& s = _model.state.accel;
  if (s.calibrationState == CALIBRATION_IDLE)
  {
    accel -= s.bias;
    return;
  }

  s.health.invalidate();
  const auto& gyro = _model.state.gyro;
  const bool stable = !_model.isModeActive(MODE_ARMED) && gyro.health.valid &&
                      !gyro.health.fault && gyro.sampled.getMagnitude() < ESPFC_FUZZY_GYRO_ZERO &&
                      std::fabs(accel.getMagnitude() - ACCEL_G) < 0.1f * ACCEL_G &&
                      accel.z > 0.f && accel.x * accel.x + accel.y * accel.y < 0.01f * ACCEL_G * ACCEL_G &&
                      _havePrevious && (accel - _previous).getMagnitude() < ESPFC_FUZZY_ACCEL_ZERO;
  _previous = accel;
  _havePrevious = true;
  if (!stable || s.calibrationState == CALIBRATION_START)
  {
    _candidate = VectorFloat{0.f, 0.f, ACCEL_G};
    s.biasSamples = 2 * s.timer.rate;
    s.calibrationState = CALIBRATION_UPDATE;
    return;
  }
  _candidate += (accel - _candidate) * s.biasAlpha;
  if (--s.biasSamples > 0) return;

  const auto previousBias = s.bias;
  s.bias = _candidate;
  s.bias.z -= ACCEL_G;
  s.calibrationState = CALIBRATION_SAVE;
  _model.finishCalibration();
  if (!_model.calibrationSaved())
  {
    s.bias = previousBias;
    for (size_t i = 0; i < AXIS_COUNT_RPY; ++i)
      _model.config.accel.bias[i] = lrintf(s.bias[i] * 1000.f);
    _model.setRebootRequired();
  }
  s.calibrationState = CALIBRATION_IDLE;
  accel -= s.bias;
}

} // namespace Espfc::Sensor
