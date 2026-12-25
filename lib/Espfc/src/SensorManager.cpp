#include "SensorManager.hpp"
#include "Hal/FastCode.hpp"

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
  _voltage.begin();
  _fusion.begin();
  _altitude.begin();
  _button.begin(_model.config.pin[PIN_BUTTON]);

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
  _voltage.reload(event);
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
  _fusion.update();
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
  bool accelValid = false;

  if (_model.state.accel.timer.syncTo(_model.state.gyro.timer))
  {
    accelValid = _accel.update() != 0;

    if (_model.accelActive() && !accelValid)
    {
      Utils::GyroHealth::add(_model.state.gyro.health.accelErrors);
    }

    _model.state.mode.button = _button.update();
    status = 1;
  }

  if (_fusionUpdate && gyroValid)
  {
    fusion();
  }

  _fusionUpdate = accelValid && gyroValid;

  if (status) return 1;

  if (_mag.update()) return 1;
  if (_baro.update()) return 1;
  if (_voltage.update()) return 0;

  return 0;
}

} // namespace Espfc
