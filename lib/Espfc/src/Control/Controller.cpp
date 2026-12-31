#include "Control/Controller.hpp"
#include "Hal/FastCode.hpp"
#include "Hal/Time.hpp"
#include "Utils/Math.hpp"
#include <algorithm>
#include <cmath>

namespace Espfc::Control {

Controller::Controller(Model& model): _model(model), _rates{} {}

int Controller::begin()
{
  _model.resetPositionHold();
  _lastAngle = false;
  _lastHorizon = false;
  _lastBeginner = false;
  _lastSport = false;
  _wasArmed = false;
  _blend = 1.f;
  reload(MODEL_CHANGE_RATES);
  reload(MODEL_CHANGE_FILTER);
  reload(MODEL_CHANGE_PID);
  return 1;
}

int Controller::reload(ModelChangeEvent event)
{
  _model.resetPositionHold();
  if ((event == MODEL_CHANGE_PID ||
       event == MODEL_CHANGE_FILTER) &&
      _model.isModeActive(MODE_ALTHOLD))
  {
    _model.state.altitude.health.blocked = true;
    _model.state.altitude.command.reset();
    _model.state.altitude.blend = 0.f;

    _model.clearMode(MODE_ALTHOLD);
  }
  switch (event)
  {
    case MODEL_CHANGE_RATES:
      _rates.begin(_model.config.input);
      break;
    case MODEL_CHANGE_FILTER:
      reloadFilter();
      break;
    case MODEL_CHANGE_PID:
      reloadPid();
      break;
    default:
      break;
  }
  return 1;
}

int FAST_CODE_ATTR Controller::update()
{
  auto& altitudeState = _model.state.altitude;

  if (_model.isModeActive(MODE_ALTHOLD))
  {
    const bool healthy =
      _model.isModeActive(MODE_ARMED) &&
      _model.isModeActive(MODE_ANGLE) &&
      !altitudeState.health.blocked &&
      _model.altitudeReady(micros());

    if (!healthy)
    {
      altitudeState.health.blocked = true;
      altitudeState.command.reset();
      altitudeState.blend = 0.f;

      _model.clearMode(MODE_ALTHOLD);
    }
  }
  const bool level =
      _model.isModeActive(MODE_ANGLE) ||
      _model.isModeActive(MODE_HORIZON);

  if ((level || _model.isModeActive(MODE_ALTHOLD)) &&
      (_model.state.accel.health.blocked ||
       !_model.attitudeReady(micros()) ||
       (level && !_model.levelConfigValid())))
  {
    if (_model.isModeActive(MODE_ARMED))
    {
      _model.state.accel.health.blocked = true;
    }

    _model.clearMode(MODE_ANGLE);
    _model.clearMode(MODE_HORIZON);
    _model.clearMode(MODE_BEGINNER);
    _model.clearMode(MODE_ALTHOLD);
    _model.clearMode(MODE_HEADING_HOLD);

    _model.state.mode.headingCaptured = false;
    _model.state.mode.headingBlocked =
        _model.isSwitchActive(MODE_HEADING_HOLD);
  }
  if (!_model.isModeActive(MODE_ALTHOLD))
  {
    altitudeState.command.reset();
    altitudeState.blend = 0.f;
  }

  if (!_model.isModeActive(MODE_ARMED) ||
      !_model.isModeActive(MODE_ANGLE) ||
      !_model.isModeActive(MODE_ALTHOLD) ||
      _model.isModeActive(MODE_FAILSAFE) ||
      _model.state.input.rxLoss ||
      _model.state.input.rxFailSafe)
  {
    if (_model.isModeActive(MODE_POSITION_HOLD) ||
        _model.positionRoute.released())
    {
      _model.resetPositionHold();
    }
  }
  uint32_t startTime = 0;
  if (_model.config.debug.mode == DEBUG_PIDLOOP)
  {
    startTime = micros();
    _model.state.debug[0] = startTime - _model.state.loopTimer.last;
  }

  {
    Utils::Stats::Measure measure(_model.state.stats, COUNTER_OUTER_PID);
    resetIterm();
    switch (_model.config.mixer.type)
    {
      case FC_MIXER_GIMBAL:
        outerLoopRobot();
        break;

      default:
        outerLoop();
        break;
    }
  }

  {
    Utils::Stats::Measure measure(_model.state.stats, COUNTER_INNER_PID);
    switch (_model.config.mixer.type)
    {
      case FC_MIXER_GIMBAL:
        innerLoopRobot();
        break;

      default:
        innerLoop();
        break;
    }
  }

  for (size_t axis = 0; axis < AXIS_COUNT_RPY; ++axis)
  {
    if (!_model.state.innerPid[axis].valid() ||
        !std::isfinite(_model.state.output.ch[axis]))
    {
      return 0;
    }
  }

  if (_model.isModeActive(MODE_ANGLE) ||
      _model.isModeActive(MODE_HORIZON))
  {
    for (size_t axis = 0; axis < AXIS_COUNT_RP; ++axis)
    {
      if (!_model.state.outerPid[axis].valid() ||
          !std::isfinite(
              _model.state.setpoint.rate[axis]))
      {
        return 0;
      }
    }
  }

  if (_model.isModeActive(MODE_ALTHOLD) &&
      !_model.state.innerPid[AXIS_THRUST].valid())
  {
    return 0;
  }

  if (!std::isfinite(
          _model.state.output.ch[AXIS_THRUST]))
  {
    return 0;
  }

  if (_model.config.debug.mode == DEBUG_PIDLOOP)
  {
    _model.state.debug[2] = micros() - startTime;
  }

  return 1;
}

void Controller::outerLoopRobot()
{
  const float speedScale = 2.f;
  const float gyroScale = 0.1f;
  const float speed = _speedFilter.update(_model.state.output.ch[AXIS_PITCH] * speedScale +
                                          _model.state.gyro.adc[AXIS_PITCH] * gyroScale);
  float angle = 0;
  const auto& input = _model.state.input;
  const auto& levelConf = _model.config.level;

  if (true || _model.isModeActive(MODE_ANGLE))
  {
    angle = input.ch[AXIS_PITCH] * Utils::toRad(levelConf.angleLimit);
  }
  else
  {
    angle = _model.state.outerPid[AXIS_PITCH].update(input.ch[AXIS_PITCH], speed) * Utils::toRad(levelConf.rateLimit);
  }
  _model.state.setpoint.angle.set(AXIS_PITCH, angle);
  _model.state.setpoint.rate[AXIS_YAW] = input.ch[AXIS_YAW] * Utils::toRad(levelConf.rateLimit);

  if (_model.config.debug.mode == DEBUG_ANGLERATE)
  {
    _model.state.debug[0] = speed * 1000;
    _model.state.debug[1] = lrintf(Utils::toDeg(angle) * 10);
  }
}

void Controller::innerLoopRobot()
{
  // VectorFloat v(0.f, 0.f, 1.f);
  // v.rotate(_model.state.attitude.quaternion);
  // const float angle = acos(v.z);

  const auto& attitude = _model.state.attitude;
  const auto& setpoint = _model.state.setpoint;

  auto& output = _model.state.output;
  auto& innerPid = _model.state.innerPid;

  const float angle = std::max(std::fabs(attitude.euler[AXIS_PITCH]), std::fabs(attitude.euler[AXIS_ROLL]));
  const bool stabilize = angle < Utils::toRad(_model.config.level.angleLimit);
  if (stabilize)
  {
    output.ch[AXIS_PITCH] = innerPid[AXIS_PITCH].update(setpoint.angle[AXIS_PITCH], attitude.euler[AXIS_PITCH]);
    output.ch[AXIS_YAW] = innerPid[AXIS_YAW].update(setpoint.rate[AXIS_YAW], _model.state.gyro.adc[AXIS_YAW]);
  }
  else
  {
    resetIterm();
    output.ch[AXIS_PITCH] = 0.f;
    output.ch[AXIS_YAW] = 0.f;
  }

  if (_model.config.debug.mode == DEBUG_ANGLERATE)
  {
    _model.state.debug[2] = lrintf(Utils::toDeg(attitude.euler[AXIS_PITCH]) * 10);
    _model.state.debug[3] = lrintf(output.ch[AXIS_PITCH] * 1000);
  }
}

void FAST_CODE_ATTR Controller::outerLoop()
{
  const bool angle = _model.isModeActive(MODE_ANGLE);
  const bool horizon =
      !angle && _model.isModeActive(MODE_HORIZON);

  const bool beginner =
      _model.isModeActive(MODE_BEGINNER);

  const bool sport =
      !beginner && _model.isModeActive(MODE_SPORT);

  const bool armed = _model.isModeActive(MODE_ARMED);

  const bool edge =
      angle != _lastAngle ||
      horizon != _lastHorizon ||
      beginner != _lastBeginner ||
      sport != _lastSport;

  auto& state = _model.state;
  if (edge || armed != _wasArmed)
  {
    for (size_t i = 0; i < AXIS_COUNT_RP; ++i)
    {
      auto& pid = state.outerPid[i];
      pid.resetIterm();
      pid.resetHistory();
      pid.ptermFilter.reset();
      pid.itermRelaxFilter.reset();
      state.innerPid[i].ftermFilter.reset();
      _fromRate[i] = state.setpoint.rate[i];
    }
    _blend = edge && armed && _wasArmed ? 0.f : 1.f;
  }
  _lastAngle = angle;
  _lastHorizon = horizon;
  _lastBeginner = beginner;
  _lastSport = sport;
  _wasArmed = armed;
  if (!armed || _model.isModeActive(MODE_FAILSAFE) || state.input.rxLoss || state.input.rxFailSafe ||
      state.failsafe.phase != FC_FAILSAFE_IDLE)
  {
    _blend = 1.f;
  }

  const float stick[AXIS_COUNT_RP] = {
      state.input.ch[AXIS_ROLL],
      state.input.ch[AXIS_PITCH]};

  const float length2 =
      stick[0] * stick[0] + stick[1] * stick[1];

  const float deflection =
      std::clamp(std::max(std::abs(stick[0]),
                          std::abs(stick[1])),
                 0.f, 1.f);

  const float levelWeight =
      angle ? 1.f :
      horizon ? 1.f - deflection : 0.f;

  const float angleLimit =
      beginner
          ? std::min<float>(_model.config.level.angleLimit, 20.f)
          : _model.config.level.angleLimit;

  const float rateLimit =
      beginner
          ? std::min<float>(_model.config.level.rateLimit, 120.f)
          : _model.config.level.rateLimit;

  const float angleScale =
      (angle || horizon)
          ? Utils::toRad(angleLimit) /
                (length2 > 1.f ? std::sqrt(length2) : 1.f)
          : 0.f;

  const float limit = Utils::toRad(rateLimit);
  PositionAngles positionAngles;

  const bool positionWasActive =
      _model.isModeActive(MODE_POSITION_HOLD);

  bool positionActive = false;

  if (Control::POSITION_AXES.valid() &&
      armed &&
      angle &&
      !horizon &&
      !beginner &&
      !sport &&
      _model.isModeActive(MODE_ALTHOLD) &&
      _blend >= 1.0f)
  {
    positionActive = _model.updatePositionHold(
        micros(),
        Utils::toRad(angleLimit),
        positionAngles);
  }
  else if (positionWasActive ||
           _model.positionRoute.released())
  {
    _model.resetPositionHold();
  }

  if (positionWasActive != positionActive)
  {
    for (size_t axis = 0;
         axis < AXIS_COUNT_RP;
         ++axis)
    {
      auto& pid = state.outerPid[axis];

      pid.resetIterm();
      pid.resetHistory();

      pid.ptermFilter.reset();
      pid.itermRelaxFilter.reset();
    }
  }

  for (size_t i = 0; i < AXIS_COUNT_RP; ++i)
  {
    const float manualTarget =
        stick[i] * angleScale;

    float target = manualTarget;

    if (positionActive && positionAngles.valid)
    {
      target =
          i == AXIS_ROLL
              ? positionAngles.roll
              : positionAngles.pitch;
    }

    state.setpoint.angle.set(i, target);

    float rate = 0.f;

    if (angle)
    {
      rate = state.outerPid[i].update(
          target, state.attitude.euler[i]);
    }
    else
    {
      const float rateCommand =
          calculateSetpointRate(i, stick[i]);

      rate = rateCommand;

      if (horizon)
      {
        float levelRate = state.outerPid[i].update(
            target, state.attitude.euler[i]);

        levelRate = std::clamp(levelRate, -limit, limit);

        rate += levelWeight * (levelRate - rateCommand);

        if (levelWeight < 0.1f)
        {
          state.outerPid[i].resetIterm();
        }
      }
    }

    if (_blend < 1.f)
    {
      rate = _fromRate[i] +
             _blend * (rate - _fromRate[i]);
    }

    if (angle)
    {
      rate = std::clamp(rate, -limit, limit);
    }

    state.setpoint.rate[i] = rate;
  }

  float yawRate = calculateSetpointRate(
      AXIS_YAW, state.input.ch[AXIS_YAW]);

  if (beginner)
  {
    const float yawLimit = Utils::toRad(90.f);
    yawRate = std::clamp(yawRate, -yawLimit, yawLimit);
  }

  auto& mode = state.mode;

  if (_model.isModeActive(MODE_HEADING_HOLD))
  {
    const float yaw = state.attitude.euler[AXIS_YAW];

    const bool available =
        armed &&
        angle &&
        !horizon &&
        !mode.headingBlocked &&
        !_model.isThrottleLow() &&
        _model.headingReady(micros()) &&
        std::isfinite(yaw) &&
        std::isfinite(state.input.ch[AXIS_YAW]);

    if (!available)
    {
      _model.clearMode(MODE_HEADING_HOLD);
      mode.headingBlocked = true;
      mode.headingCaptured = false;
      mode.headingTarget = 0.f;
    }
    else if (std::abs(state.input.ch[AXIS_YAW]) > 0.05f)
    {
      mode.headingCaptured = false;
      mode.headingTarget = yaw;
    }
    else
    {
      if (!mode.headingCaptured)
      {
        mode.headingTarget = yaw;
        mode.headingCaptured = true;
      }

      constexpr float pi = 3.14159265358979323846f;
      constexpr float twoPi = 2.f * pi;

      float error = mode.headingTarget - yaw;

      if (error > pi)
      {
        error -= twoPi;
      }
      else if (error < -pi)
      {
        error += twoPi;
      }

      const float correctionLimit =
          Utils::toRad(30.f);

      yawRate = std::clamp(
          2.f * error,
          -correctionLimit,
          correctionLimit);
    }
  }
  else
  {
    mode.headingCaptured = false;
    mode.headingTarget = 0.f;
  }

  state.setpoint.rate[AXIS_YAW] = yawRate;

  if (_model.isModeActive(MODE_ALTHOLD))
  {
    state.setpoint.rate[AXIS_THRUST] =
      calculateAltHoldSetpoint();
  }
  else
  {
    state.altitude.command.reset();
    state.altitude.blend = 0.f;

    state.setpoint.rate[AXIS_THRUST] =
      state.input.ch[AXIS_THRUST];
  }

  // debug
  if (_model.config.debug.mode == DEBUG_ANGLERATE)
  {
    for (size_t i = 0; i < AXIS_COUNT_RPY; ++i)
    {
      _model.state.debug[i] = lrintf(Utils::toDeg(_model.state.setpoint.rate[i]));
    }
  }
}

void FAST_CODE_ATTR Controller::innerLoop()
{
  // Roll/Pitch/Yaw rates control
  const float tpaFactor = getTpaFactor();
  const auto& setpoint = _model.state.setpoint;
  auto& altitude = _model.state.altitude;

  auto& innerPid = _model.state.innerPid;
  auto& output = _model.state.output;

  for (size_t i = 0; i < AXIS_COUNT_RPY; ++i)
  {
    auto& pid = innerPid[i];
    const float fScale = pid.fScale; // disable f-term in angle mode
    if ((_model.isModeActive(MODE_ANGLE) ||
         _model.isModeActive(MODE_HORIZON) ||
         _blend < 1.f) &&
        i < AXIS_COUNT_RP)
    {
      pid.fScale = 0.f;
    }
    output.ch[i] = pid.update(setpoint.rate[i], _model.state.gyro.adc[i]) * tpaFactor;
    pid.fScale = fScale;
  }

  if (_blend < 1.f)
  {
    _blend = std::min(1.f, _blend + _model.state.loopTimer.intervalf / 0.10f);
  }

  auto& thrustPid = innerPid[AXIS_THRUST];

  if (_model.isModeActive(MODE_ALTHOLD))
  {
    const float desiredVelocity =
      setpoint.rate[AXIS_THRUST];

    const float velocityError =
      desiredVelocity - altitude.vario;

    const bool highSaturation =
      output.saturated && velocityError > 0.f;

    const bool lowSaturation =
      output.ch[AXIS_THRUST] <= -0.98f &&
      velocityError < 0.f;

    thrustPid.outputSaturated =
      highSaturation || lowSaturation;

    const float controlled = thrustPid.update(
      desiredVelocity, altitude.vario);

    if (!thrustPid.valid() ||
        !std::isfinite(controlled))
    {
      altitude.health.blocked = true;
      altitude.command.reset();
      altitude.blend = 0.f;

      _model.clearMode(MODE_ALTHOLD);
      _model.resetPositionHold();

      output.ch[AXIS_THRUST] =
        _model.state.input.ch[AXIS_THRUST];
    }
    else
    {
      const float applied =
        altitude.entryThrust +
        altitude.blend *
        (controlled - altitude.entryThrust);

      output.ch[AXIS_THRUST] =
        std::clamp(applied, -1.f, 1.f);

      const float dt =
        _model.state.loopTimer.intervalf;

      if (std::isfinite(dt) && dt > 0.f)
      {
        altitude.blend = std::min(
          1.f, altitude.blend + dt / 0.25f);
      }
    }
  }
  else
  {
    thrustPid.outputSaturated = false;
    altitude.blend = 0.f;

    output.ch[AXIS_THRUST] =
      setpoint.rate[AXIS_THRUST];
  }

  if (_model.config.debug.mode == DEBUG_STACK)
  {
    _model.state.debug[0] = std::clamp(lrintf(setpoint.rate[AXIS_THRUST] * 1000.0f), -3000l, 3000l);    // hi mem
    _model.state.debug[1] = std::clamp(lrintf(altitude.vario * 1000.0f), -30000l, 30000l);              // lo mem
    _model.state.debug[2] = std::clamp(lrintf(altitude.height * 100.0f), -30000l, 30000l);              // curr
    _model.state.debug[3] = std::clamp(lrintf(innerPid[AXIS_THRUST].error * 1000.0f), -30000l, 30000l); // p
    _model.state.debug[4] = std::clamp(lrintf(innerPid[AXIS_THRUST].pTerm * 1000.0f), -3000l, 3000l);
    _model.state.debug[5] = std::clamp(lrintf(innerPid[AXIS_THRUST].iTerm * 1000.0f), -3000l, 3000l);
    _model.state.debug[6] = std::clamp(lrintf(innerPid[AXIS_THRUST].dTerm * 1000.0f), -3000l, 3000l);
    _model.state.debug[7] = std::clamp(lrintf(innerPid[AXIS_THRUST].fTerm * 1000.0f), -3000l, 3000l);
  }

  // debug
  if (_model.config.debug.mode == DEBUG_ITERM_RELAX)
  {
    _model.state.debug[0] = lrintf(Utils::toDeg(innerPid[AXIS_ROLL].itermRelaxBase));
    _model.state.debug[1] = lrintf(innerPid[AXIS_ROLL].itermRelaxFactor * 100.0f);
    _model.state.debug[2] = lrintf(Utils::toDeg(innerPid[AXIS_ROLL].iTermError));
    _model.state.debug[3] = lrintf(innerPid[AXIS_ROLL].iTerm * 1000.0f);
  }
}

float Controller::calculateAltHoldSetpoint()
{
  auto& state = _model.state;
  auto& altitude = state.altitude;
  auto& pid = state.innerPid[AXIS_THRUST];

  const float stick = state.input.ch[AXIS_THRUST];

  if (!altitude.command.active)
  {
    altitude.entryThrust =
      std::clamp(stick, -1.f, 1.f);

    altitude.blend = 0.f;

    pid.resetHistory();
    pid.ptermFilter.reset();

    pid.iTerm = std::clamp(
      altitude.entryThrust,
      pid.iLimitLow,
      pid.iLimitHigh);
  }

  const float gain = std::clamp(
    _model.config.pid[FC_PID_ALT].P * 0.01f,
    0.01f, 2.f);

  return altitude.command.update(
    stick, altitude.height, gain);
}

float Controller::getTpaFactor() const
{
  if (_model.config.controller.tpaScale == 0) return 1.f;
  float t = std::clamp<float>(_model.state.input.us[AXIS_THRUST], _model.config.controller.tpaBreakpoint, 2000.f);
  return Utils::map(t, (float)_model.config.controller.tpaBreakpoint, 2000.f, 1.f,
                    1.f - ((float)_model.config.controller.tpaScale * 0.01f));
}

void Controller::resetIterm()
{
  if (!_model.isModeActive(MODE_ARMED) // when not armed
      || (!_model.isAirModeActive() && _model.config.iterm.lowThrottleZeroIterm &&
          _model.isThrottleLow()) // on low throttle (not in air mode)
  )
  {
    for (size_t i = 0; i < AXIS_COUNT_RPY; i++)
    {
      _model.state.innerPid[i].resetIterm();
      _model.state.outerPid[i].resetIterm();
    }
  }
  if (!_model.isModeActive(MODE_ARMED))
  {
    //_model.state.innerPid[AXIS_THRUST].resetIterm();
  }
}

float Controller::calculateSetpointRate(int axis, float input) const
{
  return _rates.getSetpoint(axis, axis == AXIS_YAW ? -input : input);
}

void Controller::reloadPid()
{
  const int pidFilterRate = _model.state.loopTimer.rate;

  float pidScale[] = {1.f, 1.f, 1.f};
  if (_model.config.mixer.type == FC_MIXER_GIMBAL)
  {
    pidScale[AXIS_YAW] = 0.2f;   // ROBOT
    pidScale[AXIS_PITCH] = 20.f; // ROBOT
  }

  // inner loop
  for (size_t axis = 0; axis < AXIS_COUNT_RPY; axis++)
  {
    const auto& pc = _model.config.pid[axis];
    auto& pid = _model.state.innerPid[axis];
    pid.Kp = (float)pc.P * PTERM_SCALE * pidScale[axis];
    pid.Ki = (float)pc.I * ITERM_SCALE * pidScale[axis];
    pid.Kd = (float)pc.D * DTERM_SCALE * pidScale[axis];
    pid.Kf = (float)pc.F * FTERM_SCALE * pidScale[axis];
    pid.iLimitLow = -_model.config.iterm.limit * 0.01f;
    pid.iLimitHigh = _model.config.iterm.limit * 0.01f;
    pid.oLimitLow = -0.66f;
    pid.oLimitHigh = 0.66f;
    pid.rate = pidFilterRate;
    if (axis == AXIS_YAW)
    {
      pid.itermRelax =
          (_model.config.iterm.relax == ITERM_RELAX_RPY || _model.config.iterm.relax == ITERM_RELAX_RPY_INC)
              ? _model.config.iterm.relax
              : ITERM_RELAX_OFF;
    }
    else
    {
      pid.itermRelax = _model.config.iterm.relax;
    }
    pid.begin();
  }

  // outer loop
  for (size_t axis = 0; axis < AXIS_COUNT_RP; axis++)
  {
    const auto& pc = _model.config.pid[FC_PID_LEVEL];

    auto& pid = _model.state.outerPid[axis];
    pid.Kp = (float)pc.P * LEVEL_PTERM_SCALE;
    pid.Ki = (float)pc.I * LEVEL_ITERM_SCALE;
    pid.Kd = (float)pc.D * LEVEL_DTERM_SCALE;
    pid.Kf = (float)pc.F * LEVEL_FTERM_SCALE;
    pid.iLimitHigh = Utils::toRad(_model.config.level.rateLimit * 0.1f);
    pid.iLimitLow = -pid.iLimitHigh;
    pid.oLimitHigh = Utils::toRad(_model.config.level.rateLimit);
    pid.oLimitLow = -pid.oLimitHigh;
    pid.rate = pidFilterRate;
    // pid.iLimit = 0.3f; // ROBOT
    // pid.oLimit = 1.f;  // ROBOT
    pid.begin();
  }

  // alt hold pid
  float itermCenter = std::clamp((int)_model.config.altHold.itermCenter, 10, 60) * 0.01f;
  float itermRange = itermCenter * std::clamp((int)_model.config.altHold.itermRange, 10, 60) * 0.01f;
  const auto& pc = _model.config.pid[FC_PID_VEL];

  auto& pid = _model.state.innerPid[AXIS_THRUST];
  pid.Kp = (float)pc.P * VEL_PTERM_SCALE;
  pid.Ki = (float)pc.I * VEL_ITERM_SCALE;
  pid.Kd = (float)pc.D * VEL_DTERM_SCALE;
  pid.Kf = (float)pc.F * VEL_FTERM_SCALE;
  pid.iLimitLow = std::clamp(
    -1.f + 2.f * (itermCenter - itermRange),
    -1.f, 1.f);

  pid.iLimitHigh = std::clamp(
    -1.f + 2.f * (itermCenter + itermRange),
    -1.f, 1.f);

  pid.iReset = std::clamp(
    0.f, pid.iLimitLow, pid.iLimitHigh);

  pid.oLimitLow = -1.f;
  pid.oLimitHigh = 1.f;
  pid.rate = _model.state.loopTimer.rate;
  pid.begin();
}

void Controller::reloadFilter()
{
  _speedFilter.begin(FilterConfig(FILTER_BIQUAD, 10), _model.state.loopTimer.rate);

  const int pidFilterRate = _model.state.loopTimer.rate;

  // inner loop
  const auto& dtermConf = _model.config.dterm;
  for (size_t axis = 0; axis < AXIS_COUNT_RPY; axis++)
  {
    auto& pid = _model.state.innerPid[axis];
    pid.rate = pidFilterRate;
    pid.dtermNotchFilter.begin(dtermConf.notchFilter, pidFilterRate);
    if (dtermConf.dynLpfFilter.cutoff > 0)
    {
      pid.dtermFilter.begin(FilterConfig((FilterType)dtermConf.filter.type, dtermConf.dynLpfFilter.cutoff),
                            pidFilterRate);
    }
    else
    {
      pid.dtermFilter.begin(dtermConf.filter, pidFilterRate);
    }
    pid.dtermFilter2.begin(dtermConf.filter2, pidFilterRate);
    pid.ftermFilter.begin(_model.config.input.filterDerivative, pidFilterRate);
    pid.itermRelaxFilter.begin(FilterConfig(FILTER_PT1, _model.config.iterm.relaxCutoff), pidFilterRate);
    if (axis == AXIS_YAW)
    {
      pid.ptermFilter.begin(_model.config.yaw.filter, pidFilterRate);
    }
    pid.begin();
  }

  // outer loop
  for (size_t axis = 0; axis < AXIS_COUNT_RP; axis++)
  {
    auto& pid = _model.state.outerPid[axis];
    pid.rate = pidFilterRate;
    pid.ptermFilter.begin(_model.config.level.ptermFilter, pidFilterRate);
    pid.begin();
  }

  // alt hold pid
  auto& pid = _model.state.innerPid[AXIS_THRUST];
  pid.rate = _model.state.loopTimer.rate;
  pid.dtermFilter.begin(FilterConfig(FILTER_PT1, 10), _model.state.loopTimer.rate);
  pid.ftermDerivative = false;
  pid.begin();
}

} // namespace Espfc::Control
