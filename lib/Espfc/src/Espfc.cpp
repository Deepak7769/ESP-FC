#include "Espfc.hpp"
#include "Debug_Espfc.hpp"
#include "Hal/FastCode.hpp"
#include "Hal/Platform.hpp"
#include "Hal/Time.hpp"
#if defined(ESPFC_HITL)
#include "Simulation/HitlDevices.hpp"
#include "Simulation/HitlProtocol.hpp"
#endif

namespace Espfc {

Espfc::Espfc()
    : _hardware{_model}, _controller{_model}, _telemetry{_model}, _input{_model, _telemetry}, _actuator{_model},
      _sensor{_model}, _mixer{_model}, _blackbox{_model}, _buzzer{_model}, _serial{_model, _telemetry}
{
}

int Espfc::load()
{
#if !defined(ESPFC_HITL)
  PIN_DEBUG_INIT();
#endif
  _model.load();
  _timingQueue.begin();
  _timingResults.begin();
  return 1;
}

int Espfc::begin()
{
#if !defined(ESPFC_HITL)
  _model.state.led.begin(_model.config.pin[PIN_LED_BLINK], _model.config.led.type, _model.config.led.invert);

  _serial.begin();   // requires _model.load()
#endif
  _hardware.begin(); // requires _model.load()
  _model.begin();    // requires _hardware.begin()
  _mixer.begin();
  _sensor.begin();   // requires _hardware.begin()
  _input.begin();    // requires _serial.begin()
  _actuator.begin(); // requires _model.begin()
  _controller.begin();
#if !defined(ESPFC_HITL)
  _blackbox.begin(); // requires _serial.begin(), _actuator.begin()
  _buzzer.begin();
#endif

  _lastMixerTime = 0;
  _mixerStarted = false;
  _gyroTimingStarted = false;
  _backgroundWindow = {};
  _inlineWindow = {};
  _backgroundDrops = 0;
  _model.state.buzzer.push(BUZZER_SYSTEM_INIT);

  _model.setConfigChangeListener([this](ModelChangeEvent event) {
#if !defined(ESPFC_HITL)
    _serial.reload(event);
#endif
    _sensor.reload(event);
    _input.reload(event);
    _controller.reload(event);
  });

  return 1;
}

int FAST_CODE_ATTR Espfc::update(bool externalTrigger, uint32_t notifications)
{
  auto& state = _model.state;
  auto& gyroTimer = state.gyro.timer;
  auto& health = state.gyro.health;

  if (externalTrigger)
  {
    if (notifications == 0)
    {
      timerTimeout();
      return 0;
    }

    if (notifications > 1)
    {
      Utils::GyroHealth::add(health.missed, notifications - 1);
    }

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
    processTiming(gyroTimer.delta, gyroTimer.interval);
  }
  else
  {
    _gyroTimingStarted = true;
  }

  const bool gyroValid = _sensor.update() != 0;

  health.observe(
      gyroValid,
      micros(),
      state.loopTimer.interval,
      _model.isModeActive(MODE_ARMED));

  if (health.fault)
  {
    handleGyroFault();
  }

  const bool loopDue = state.loopTimer.syncTo(gyroTimer);

  if (loopDue)
  {
    const bool mixerDue = state.mixer.timer.syncTo(state.loopTimer);

    const bool controlValid =
        gyroValid && !health.fault && _sensor.preLoop();

    if (controlValid)
    {
      const bool controllerValid =
          _controller.update() == 1;

      const uint32_t now = micros();

      if (!controllerValid)
      {
        health.fault = true;
        health.valid = false;

        _model.setRebootRequired();
      }

      const bool controlAccepted =
          controllerValid &&
          health.acceptControl(
              now,
              state.loopTimer.interval,
              _model.isModeActive(MODE_ARMED));

      if (controlAccepted)
      {
        const uint32_t minimumSpacing =
            state.loopTimer.interval / 2;

        const bool spacingReady =
            !_mixerStarted ||
            uint32_t(now - _lastMixerTime) > minimumSpacing;

        if (mixerDue && spacingReady)
        {
          _lastMixerTime = now;
          _mixerStarted = true;

          _mixer.update();

          if (health.fault)
          {
            handleGyroFault();
          }
        }

        if (spacingReady && !health.fault)
        {
#if !defined(ESPFC_HITL)
          _blackbox.update();
#endif
        }

        if (!health.fault)
        {
          _sensor.postLoop();
        }
      }
      else
      {
        Utils::GyroHealth::add(health.rejected);

        if (health.fault)
        {
          handleGyroFault();
        }
        else if (!_model.isModeActive(MODE_ARMED))
        {
          _mixer.writeSafeOutput();
        }
      }
    }
    else
    {
      Utils::GyroHealth::add(health.rejected);

      if (health.fault || !_model.isModeActive(MODE_ARMED))
      {
        _mixer.writeSafeOutput();
      }
    }
  }

  if (state.input.timer.syncTo(gyroTimer, 1u))
  {
    _input.update();
  }

  if (state.actuatorTimer.check())
  {
    _actuator.update();
  }

  if (health.fault)
  {
    handleGyroFault();
  }

  _sensor.updateDelayed(gyroValid && !health.fault);

#if !defined(ESPFC_HITL)
  _serial.update();
  _buzzer.update();

  state.led.update();
#endif
  state.stats.update();

  return 1;
}

void FAST_CODE_ATTR Espfc::processTiming(uint32_t actual, uint32_t target)
{
  auto& health = _model.state.gyro.health;

  const uint32_t error =
      actual >= target ? actual - target : target - actual;

  if constexpr (Hal::MULTI_CORE)
  {
    if (!_timingQueue.push(TimingSample{error}))
    {
      _model.state.stats.recordGyroQueueDrop();
    }

    TimingResult result{};

    if (_timingResults.pop(result))
    {
      health.meanError = result.meanErrorUs;
      health.resultDrops = result.droppedResults;
      health.meanAvailable = true;
    }
  }
  else
  {
    uint32_t result = 0;

    if (_inlineWindow.push(error, result))
    {
      health.meanError = result;
      health.meanAvailable = true;
    }
  }
}

int FAST_CODE_ATTR Espfc::updateOther()
{
  if constexpr (Hal::MULTI_CORE)
  {
    TimingSample sample{};

    if (!_timingQueue.pop(sample))
    {
      return 0;
    }

    uint32_t result = 0;

    if (_backgroundWindow.push(sample.errorUs, result))
    {
      if (!_timingResults.push(TimingResult{result, _backgroundDrops}))
      {
        Utils::GyroHealth::add(_backgroundDrops);
      }
    }

    return 1;
  }

  return 0;
}

void FAST_CODE_ATTR Espfc::handleGyroFault()
{
  auto& health = _model.state.gyro.health;

  if (!health.fault) return;

  _model.setArmingDisabled(ARMING_DISABLED_NO_GYRO, true);
  _model.setRebootRequired();

  if (_model.isModeActive(MODE_ARMED))
  {
    _model.disarm(DISARM_REASON_ARMING_DISABLED);
    _mixer.writeSafeOutput();
  }
}

void FAST_CODE_ATTR Espfc::timerTimeout()
{
  auto& health = _model.state.gyro.health;

  Utils::GyroHealth::add(health.timeouts);

  health.valid = false;
  health.fault = true;

  handleGyroFault();

  _mixer.writeSafeOutput();
}

#if defined(ESPFC_HITL)

bool Espfc::hitlStep(
    const Simulation::SensorFrame& frame,
    Simulation::MotorFrame& output)
{
  auto& sample = Simulation::sample;
  auto& state = _model.state;

  output.flags = 0;

  for (size_t i = 0; i < 4; ++i)
  {
    output.motorUs[i] = 1000;
  }

  if (state.gyro.health.fault ||
      _model.getRebootRequired())
  {
    return false;
  }

  sample.frame = frame;
  sample.valid = true;
  sample.gyroConsumed = false;

  _mixer.resetHitlOutput();

  const bool armedBefore =
      _model.isModeActive(MODE_ARMED);

  if (armedBefore && frame.rc[4] < 1700)
  {
    _model.disarm(DISARM_REASON_SWITCH);
    _mixer.writeSafeOutput();
  }

  const int result = update(true, 1);

  updateOther();

  const bool consumed = sample.gyroConsumed;

  sample.valid = false;
  sample.gyroConsumed = true;

  if (result != 1 ||
      !consumed ||
      state.gyro.health.fault ||
      _model.getRebootRequired())
  {
    return false;
  }

  const bool armedAfter =
      _model.isModeActive(MODE_ARMED);

  const bool receiverHealthy =
      state.input.channelsValid &&
      !state.input.rxLoss &&
      !state.input.rxFailSafe &&
      state.failsafe.phase == FC_FAILSAFE_IDLE &&
      !_model.isModeActive(MODE_FAILSAFE);

  if (armedAfter &&
      (!receiverHealthy ||
       state.input.armReleaseRequired ||
       frame.rc[4] < 1700))
  {
    return false;
  }

  if (!armedBefore || !armedAfter)
  {
    output.flags = Simulation::FLAG_VALID;
    return true;
  }

  if (!_mixer.hitlOutputAccepted() ||
      !state.gyro.health.readyAt(
          micros(), state.loopTimer.interval))
  {
    return false;
  }

  for (size_t i = 0; i < 4; ++i)
  {
    const int value = state.output.us[i];

    if (value < 1000 || value > 2000 ||
        _model.config.output.channel[i].servo)
    {
      return false;
    }
  }

  for (size_t i = 0; i < 4; ++i)
  {
    output.motorUs[i] =
        static_cast<uint16_t>(state.output.us[i]);
  }

  output.flags =
      Simulation::FLAG_VALID |
      Simulation::FLAG_ARMED;

  return true;
}

bool Espfc::hitlPid(
    const Simulation::PidFrame& request,
    Simulation::PidFrame& response)
{
  if (_model.isModeActive(MODE_ARMED) ||
      !Simulation::validPidFrame(request))
  {
    return false;
  }

  if (request.command == Simulation::PID_APPLY)
  {
    if (!Simulation::applyPid(
            _model.config.pid,
            request))
    {
      return false;
    }

    if (_controller.reload(
            MODEL_CHANGE_PID) != 1)
    {
      return false;
    }
  }

  Simulation::exportPid(
      _model.config.pid,
      response);

  return true;
}

void Espfc::hitlFault()
{
  Simulation::sample.valid = false;
  Simulation::sample.gyroConsumed = true;

  _model.state.input.rxLoss = true;
  _model.state.input.rxFailSafe = true;
  _model.state.input.channelsValid = false;
  _model.state.input.armReleaseRequired = true;

  _model.state.failsafe.phase =
      FC_FAILSAFE_RX_LOSS_DETECTED;

  _mixer.resetHitlOutput();

  timerTimeout();
}

#endif

} // namespace Espfc
