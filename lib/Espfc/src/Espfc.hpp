#pragma once

#include "Blackbox/Blackbox.hpp"
#include "Connect/Buzzer.hpp"
#include "Control/Actuator.hpp"
#include "Event.hpp"
#include "Utils/GyroHealth.hpp"
#include "Control/Controller.hpp"
#include "Hardware.hpp"
#include "Input.hpp"
#include "Model.hpp"
#include "Output/Mixer.hpp"
#include "SensorManager.hpp"
#include "SerialManager.hpp"
#include "TelemetryManager.hpp"
#if defined(ESPFC_HITL)
#include "Simulation/HitlProtocol.hpp"
#include "Simulation/HitlPid.hpp"
#endif

namespace Espfc {

class Espfc
{
public:
  Espfc();

  int load();
  int begin();
  int update(bool externalTrigger = false, uint32_t notifications = 1);
  int updateOther();
  void timerTimeout();

#if defined(ESPFC_HITL)
  bool hitlStep(
      const Simulation::SensorFrame& frame,
      Simulation::MotorFrame& output);

  bool hitlPid(
      const Simulation::PidFrame& request,
      Simulation::PidFrame& response);

  void hitlFault();
#endif

  int getGyroInterval() const
  {
    return _model.state.gyro.timer.interval;
  }

  bool beginGyroTimer(Hal::HwTimer::Callback callback)
  {
    return _model.state.gyro.hwTimer.begin(getGyroInterval(), callback);
  }

private:
  Model _model;
  Hardware _hardware;
  Control::Controller _controller;
  TelemetryManager _telemetry;
  Input _input;
  Control::Actuator _actuator;
  SensorManager _sensor;
  Output::Mixer _mixer;
  Blackbox::Blackbox _blackbox;
  Connect::Buzzer _buzzer;
  SerialManager _serial;
  uint32_t _lastMixerTime = 0;
  bool _mixerStarted = false;
  bool _gyroTimingStarted = false;

  TimingQueue _timingQueue;
  TimingResultQueue _timingResults;

  Utils::ErrorWindow _backgroundWindow{};
  Utils::ErrorWindow _inlineWindow{};

  uint32_t _backgroundDrops = 0;

  void processTiming(uint32_t actual, uint32_t target);
  void handleGyroFault();
};

} // namespace Espfc
