#include "Espfc.hpp"
#include "Debug_Espfc.hpp"
#include "Hal/FastCode.hpp"
#include "Hal/Platform.hpp"
#include "Hal/Time.hpp"

namespace Espfc {

Espfc::Espfc()
    : _hardware{_model}, _controller{_model}, _telemetry{_model}, _input{_model, _telemetry}, _actuator{_model},
      _sensor{_model}, _mixer{_model}, _blackbox{_model}, _buzzer{_model}, _serial{_model, _telemetry}
{
}

int Espfc::load()
{
  PIN_DEBUG_INIT();
  _model.load();
  _model.appQueue.begin();
  return 1;
}

int Espfc::begin()
{
  _model.state.led.begin(_model.config.pin[PIN_LED_BLINK], _model.config.led.type, _model.config.led.invert);

  _serial.begin();   // requires _model.load()
  _hardware.begin(); // requires _model.load()
  _model.begin();    // requires _hardware.begin()
  _mixer.begin();
  _sensor.begin();   // requires _hardware.begin()
  _input.begin();    // requires _serial.begin()
  _actuator.begin(); // requires _model.begin()
  _controller.begin();
  _blackbox.begin(); // requires _serial.begin(), _actuator.begin()
  _buzzer.begin();

  _lastMixerTime = 0;
  _mixerStarted = false;
  _gyroTimingStarted = false;
  _model.state.buzzer.push(BUZZER_SYSTEM_INIT);

  _model.setConfigChangeListener([this](ModelChangeEvent event) {
    _serial.reload(event);
    _sensor.reload(event);
    _input.reload(event);
    _controller.reload(event);
  });

  return 1;
}

int FAST_CODE_ATTR Espfc::update(bool externalTrigger)
{
  auto& state = _model.state;
  auto& gyroTimer = state.gyro.timer;

  if (externalTrigger)
  {
    gyroTimer.update();
  }
  else
  {
    if (!gyroTimer.checkPeriodic()) return 0;
  }

  Utils::Stats::Measure measure(state.stats, COUNTER_CPU_0);

  if (_gyroTimingStarted)
  {
    state.stats.recordGyroPeriod(gyroTimer.delta, gyroTimer.interval);
  }
  else
  {
    _gyroTimingStarted = true;
  }

  if constexpr (Hal::MULTI_CORE)
  {
    _sensor.read();
  }
  else
  {
    _sensor.update();

    if (state.loopTimer.syncTo(gyroTimer))
    {
      _sensor.preLoop();

      _controller.update();

      if (state.mixer.timer.syncTo(state.loopTimer))
      {
        _mixer.update();
      }

      _blackbox.update();

      _sensor.postLoop();
    }
  }

  // Receiver scheduling is independent of the PID divider.
  if (state.input.timer.syncTo(gyroTimer, 1u))
  {
    _input.update();
  }

  // Arming and flight-mode processing use their own timer.
  if (state.actuatorTimer.check())
  {
    _actuator.update();
  }

  if constexpr (!Hal::MULTI_CORE)
  {
    _sensor.updateDelayed();
  }

  _serial.update();
  _buzzer.update();
  state.led.update();
  state.stats.update();

  return 1;
}

// Multicore control task.
int FAST_CODE_ATTR Espfc::updateOther()
{
  if constexpr (Hal::MULTI_CORE)
  {
    Event e;

    if (!_model.appQueue.pop(e))
    {
      return 0;
    }

    Utils::Stats::Measure measure(_model.state.stats, COUNTER_CPU_1);

    switch (e.type)
    {
      case EVENT_GYRO_READ:
      {
        _sensor.preLoop();
        _controller.update();

        const uint32_t now = micros();
        const uint32_t minimumSpacing = _model.state.loopTimer.interval / 2;

        const bool spacingReady =
            !_mixerStarted || uint32_t(now - _lastMixerTime) > minimumSpacing;

        if (e.mixerDue && spacingReady)
        {
          _lastMixerTime = now;
          _mixerStarted = true;

          _mixer.update();
        }

        if (spacingReady)
        {
          _blackbox.update();
        }

        _sensor.postLoop();
        break;
      }

      case EVENT_ACCEL_READ:
        _sensor.fusion();
        break;

      default:
        break;
    }
  }

  return 1;
}

} // namespace Espfc
