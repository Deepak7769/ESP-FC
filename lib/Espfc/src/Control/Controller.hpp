#pragma once

#include "Control/Rates.hpp"
#include "Model.hpp"

namespace Espfc::Control {

class Controller
{
public:
  Controller(Model& model);
  int begin();
  int reload(ModelChangeEvent event);
  int update();

  void outerLoopRobot();
  void innerLoopRobot();
  void outerLoop();
  void innerLoop();

  inline float getTpaFactor() const;
  inline void resetIterm();
  float calculateSetpointRate(int axis, float input) const;
  float calculateAltHoldSetpoint();

private:
  void reloadFilter();
  void reloadPid();

  Model& _model;
  Rates _rates;
  Utils::Filter _speedFilter;
  bool _lastAngle = false;
  bool _lastHorizon = false;
  bool _lastBeginner = false;
  bool _lastSport = false;
  bool _wasArmed = false;
  float _blend = 1.f;
  float _fromRate[AXIS_COUNT_RP]{};
};

} // namespace Espfc::Control
