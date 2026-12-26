#include "SensorManager.hpp"
#include "Hal/FastCode.hpp"
#include "Hal/Time.hpp"
#include <cmath>

namespace Espfc {

SensorManager::SensorManager(Model& model)
    : _model(model), _gyro(model), _accel(model), _mag(model), _baro(model), _voltage(model), _fusion(model),
      _altitude(model), _fusionUpdate(false)
{
}

int SensorManager::begin()
{
  _gyro.begin();
  _accel.begin();
  _mag.begin();
  _baro.begin();
#if !defined(ESPFC_HITL)
  _voltage.begin();
#endif
  _fusion.begin();
  _altitude.begin();
#if !defined(ESPFC_HITL)
  _button.begin(_model.config.pin[PIN_BUTTON]);
#endif

  return 1;
}

int SensorManager::reload(ModelChangeEvent event)
{
  _gyro.reload(event);
  _accel.reload(event);
  _fusion.reload(event);
  _baro.reload(event);
  _mag.reload(event);
  _altitude.reload(event);
#if !defined(ESPFC_HITL)
  _voltage.reload(event);
#endif
  return 1;
}



int FAST_CODE_ATTR SensorManager::preLoop()
{
  if (!_gyro.filter())
  {
    return 0;
  }

  if (_model.state.gyro.biasSamples == 0)
  {
    _model.state.gyro.biasSamples = -1;
    _fusion.restoreGain();
  }

  return 1;
}

int SensorManager::postLoop()
{
  _gyro.postLoop();
  return 1;
}

int FAST_CODE_ATTR SensorManager::fusion()
{
  auto& accel = _model.state.accel;

  if (!_model.accelActive() ||
      _model.config.fusion.mode <= FUSION_NONE ||
      _model.config.fusion.mode >= FUSION_MAX ||
      !accel.health.sampleFresh(
          micros(),
          accel.timer.interval))
  {
    accel.health.invalidate();
    return 0;
  }

  if (!_fusion.update())
  {
    accel.health.invalidate();
    Utils::GyroHealth::add(accel.health.invalidSamples);
    return 0;
  }

  const auto& attitude = _model.state.attitude;

  if (!std::isfinite(attitude.euler.x) ||
      !std::isfinite(attitude.euler.y) ||
      !std::isfinite(attitude.euler.z) ||
      !std::isfinite(accel.world.x) ||
      !std::isfinite(accel.world.y) ||
      !std::isfinite(accel.world.z))
  {
    accel.health.invalidate();

    Utils::GyroHealth::add(
        accel.health.invalidSamples);

    return 0;
  }

  accel.health.markFusion(accel.health.last);

  _altitude.update();

  return 1;
}

int FAST_CODE_ATTR SensorManager::update()
{
  return _gyro.read();
}

int SensorManager::updateDelayed(bool gyroValid)
{
  int status = 0;

  auto& accel = _model.state.accel;

  if (!gyroValid || !accel.health.sampleFresh(micros(), accel.timer.interval))
  {
    accel.health.invalidate();
    _fusionUpdate = false;
  }

  if (_fusionUpdate)
  {
    _fusionUpdate = false;

    if (gyroValid &&
        accel.health.sampleFresh(
            micros(),
            accel.timer.interval))
    {
      fusion();
    }
  }

  if (accel.timer.syncTo(_model.state.gyro.timer))
  {
    const bool accelValid = _accel.update() == 1;

    if (_model.accelActive() && !accelValid)
    {
      Utils::GyroHealth::add(
          _model.state.gyro.health.accelErrors);
    }

    _fusionUpdate = accelValid && gyroValid;

#if !defined(ESPFC_HITL)
    _model.state.mode.button = _button.update();
#endif

    status = 1;
  }

  if (status) return 1;

  if (_mag.update()) return 1;
  if (_baro.update()) return 1;
#if !defined(ESPFC_HITL)
  if (_voltage.update()) return 0;
#endif

  return 0;
}

} // namespace Espfc
