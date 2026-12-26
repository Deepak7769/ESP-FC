#include "Sensor/BaroSensor.hpp"
#include "Hal/Time.hpp"
#include <cmath>

namespace Espfc::Sensor {

BaroSensor::BaroSensor(Model& model): _model(model), _baro(nullptr), _state(BARO_STATE_INIT), _wait(0), _counter(0) {}

int BaroSensor::begin()
{
  auto& baro = _model.state.baro;
  auto& altitude = _model.state.altitude;

  altitude.health = {};
  altitude.command.reset();

  _baro = nullptr;
  _first = true;
  _hasTemperature = false;
  _hasPressure = false;
  _temperatureValid = false;
  _lastPressure = 0;
  _wait = 0;
  _state = BARO_STATE_INIT;

  if (!_model.baroActive() || !baro.dev) return 0;

  const uint32_t gyroInterval =
    _model.state.gyro.timer.interval;

  if (!gyroInterval) return 0;

  _baro = baro.dev;

  const int delay =
    _baro->getDelay(BARO_MODE_TEMP) +
    _baro->getDelay(BARO_MODE_PRESS);

  if (delay <= 0)
  {
    _baro = nullptr;
    return 0;
  }

  const uint32_t toGyroRate =
    static_cast<uint32_t>(delay) / gyroInterval + 1u;

  const uint32_t interval = gyroInterval * toGyroRate;

  if (!interval || interval > 1000000u)
  {
    _baro = nullptr;
    return 0;
  }

  const int rate = 1000000u / interval;

  baro.rate = rate;
  baro.altitudeBias = 0.f;
  baro.altitudeGround = 0.f;
  baro.altitudePrev = 0.f;
  baro.vario = 0.f;

  const float dt = 1.f / rate;

  _biasAlpha = 1.f - expf(-dt / 0.8f);
  baro.altitudeBiasSamples = 3 * rate;

  reload(MODEL_CHANGE_FILTER);

  _model.logger.info().log("BARO INIT").log(Device::BaroDevice::getName(_baro->getType())).logln(rate);

  _baro->setMode(BARO_MODE_TEMP);

  return 1;
}

int BaroSensor::reload(ModelChangeEvent event)
{
  switch (event)
  {
    case MODEL_CHANGE_FILTER: {
      const int rate = _model.state.baro.rate;
      if (rate <= 0) return 0;

      _model.state.altitude.health.invalidate();

      _first = true;
      _hasPressure = false;
      _hasTemperature = false;
      _temperatureValid = false;
      _lastPressure = 0;
      const auto internalFilter = FILTER_PT1;
      const auto internalCutoff = std::max((rate + 2) / 4, 1);
      _temperatureFilter.begin(FilterConfig(internalFilter, internalCutoff), rate);
      _pressureFilter.begin(FilterConfig(internalFilter, internalCutoff), rate);
      _varioFilter.begin(FilterConfig(internalFilter, internalCutoff), rate);
      break;
    }
    default:
      break;
  }
  return 1;
}

int BaroSensor::update()
{
  int status = read();

  return status;
}

int BaroSensor::read()
{
  if (!_baro || !_model.baroActive()) return 0;

  if (_state != BARO_STATE_INIT &&
      static_cast<int32_t>(micros() - _wait) < 0)
  {
    return 0;
  }

  Utils::Stats::Measure measure(_model.state.stats, COUNTER_BARO);

  // if(_model.config.debug.mode == DEBUG_BARO)
  // {
  //   _model.state.debug[0] = _state;
  // }

  switch (_state)
  {
    case BARO_STATE_INIT:
      _baro->setMode(BARO_MODE_TEMP);
      _state = BARO_STATE_TEMP_GET;
      _wait = micros() + _baro->getDelay(BARO_MODE_TEMP);
      return 0;
    case BARO_STATE_TEMP_GET:
      _temperatureValid = readTemperature();

      if (!_temperatureValid)
      {
        _model.state.altitude.health.invalidate();
      }
      _baro->setMode(BARO_MODE_PRESS);
      _state = BARO_STATE_PRESS_GET;
      _wait = micros() + _baro->getDelay(BARO_MODE_PRESS);
      _counter = 1;
      return 1;
    case BARO_STATE_PRESS_GET:
      if (_temperatureValid && readPressure())
      {
        updateAltitude();
      }
      else
      {
        _model.state.altitude.health.invalidate();
        _first = true;
      }

      _temperatureValid = false;
      if (--_counter > 0)
      {
        _baro->setMode(BARO_MODE_PRESS);
        _state = BARO_STATE_PRESS_GET;
        _wait = micros() + _baro->getDelay(BARO_MODE_PRESS);
      }
      else
      {
        _baro->setMode(BARO_MODE_TEMP);
        _state = BARO_STATE_TEMP_GET;
        _wait = micros() + _baro->getDelay(BARO_MODE_TEMP);
      }
      return 1;
      break;
    default:
      _state = BARO_STATE_INIT;
      break;
  }

  return 0;
}

bool BaroSensor::readTemperature()
{
  auto& baro = _model.state.baro;

  const float temp = _baro->readTemperature();

  if (!Utils::AltitudeHealth::validTemperature(temp))
  {
    return false;
  }

  baro.temperatureRaw = temp;

  const float filtered = _temperatureFilter.update(temp);

  baro.temperature = _hasTemperature ? filtered : temp;
  _hasTemperature = true;

  return std::isfinite(baro.temperature);
}

bool BaroSensor::readPressure()
{
  auto& baro = _model.state.baro;

  const float press = _baro->readPressure();

  if (!Utils::AltitudeHealth::validPressure(press))
  {
    return false;
  }

  if (_hasPressure &&
      std::fabs(press - baro.pressureRaw) > 500.f)
  {
    return false;
  }

  if (!_hasPressure)
  {
    _pressureReference = press;
    _pressureFilter.reset();

    baro.pressureRaw = press;
    baro.pressure = press;

    _hasPressure = true;

    return true;
  }

  const float offset = press - _pressureReference;

  const float filtered =
    _pressureReference + _pressureFilter.update(offset);

  if (!Utils::AltitudeHealth::validPressure(filtered))
  {
    _pressureFilter.reset();
    _hasPressure = false;
    return false;
  }

  baro.pressureRaw = press;
  baro.pressure = filtered;

  return true;
}

void BaroSensor::updateAltitude()
{
  auto& baro = _model.state.baro;
  auto& health = _model.state.altitude.health;

  const uint32_t now = micros();
  const uint32_t elapsed = now - _lastPressure;

  const float altitude = Utils::toAltitude(baro.pressure);

  if (!std::isfinite(altitude))
  {
    health.invalidate();
    _first = true;
    return;
  }

  baro.altitudeRaw = altitude;
  baro.altitude = altitude;

  if (_first ||
      elapsed == 0 ||
      elapsed > Utils::AltitudeHealth::BARO_TIMEOUT_US)
  {
    baro.altitudePrev = altitude;
    baro.vario = 0.f;
    _varioFilter.reset();

    if (baro.altitudeBiasSamples == 3 * baro.rate)
    {
      baro.altitudeBias = altitude;
    }

    _first = false;
  }
  else
  {
    const float dt = elapsed * 0.000001f;

    const float velocity =
      (altitude - baro.altitudePrev) / dt;

    if (!std::isfinite(velocity))
    {
      health.invalidate();
      _first = true;
      return;
    }

    baro.vario = _varioFilter.update(velocity);
  }

  baro.altitudePrev = altitude;
  _lastPressure = now;

  if (baro.altitudeBiasSamples > 0)
  {
    if (_model.isModeActive(MODE_ARMED))
    {
      health.invalidate();
      return;
    }

    baro.altitudeBias +=
      (altitude - baro.altitudeBias) * _biasAlpha;

    --baro.altitudeBiasSamples;
  }

  baro.altitudeGround = altitude - baro.altitudeBias;

  if (!std::isfinite(baro.altitudeGround) ||
      !std::isfinite(baro.vario))
  {
    health.invalidate();
    _first = true;
    return;
  }

  if (baro.altitudeBiasSamples == 0)
  {
    health.acceptBaro(now);
  }


  if (_model.config.debug.mode == DEBUG_BARO)
  {
    _model.state.debug[0] = lrintf(baro.vario * 100.0f);     // cm/s
    _model.state.debug[1] = lrintf(baro.pressureRaw * 0.1f); // hPa x 10
    //_model.state.debug[1] = lrintf(baro.pressureRaw - 100000.0f); // Pa - 100000
    _model.state.debug[2] = lrintf(baro.temperatureRaw * 100.f); // deg C x 100
    _model.state.debug[3] = lrintf(baro.altitudeGround * 100.f); // cm
  }
}

} // namespace Espfc::Sensor
