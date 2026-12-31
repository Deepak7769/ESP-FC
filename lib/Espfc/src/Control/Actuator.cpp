#include "Control/Actuator.hpp"
#include "Hal/Time.hpp"
#include "Utils/Math.hpp"
#include <algorithm>
#include <cmath>

namespace Espfc::Control {

Actuator::Actuator(Model& model): _model(model) {}

int Actuator::begin()
{
  _model.state.mode.mask = 0;
  _model.state.mode.maskPrev = 0;
  _model.state.mode.maskPresent = 0;
  _model.state.mode.maskSwitch = 0;
  for (size_t i = 0; i < ACTUATOR_CONDITIONS; i++)
  {
    const auto& c = _model.config.conditions[i];
    if (c.min >= c.max) continue;                          // inactive
    if (c.ch < AXIS_AUX_1 || c.ch >= AXIS_COUNT) continue; // invalid channel
    if (c.id >= MODE_COUNT) continue;
    _model.state.mode.maskPresent |= 1 << c.id;
  }
  _model.state.mode.airmodeAllowed = false;
  _model.state.mode.rescueConfigMode = RESCUE_CONFIG_PENDING;
  return 1;
}

int Actuator::update()
{
  uint32_t startTime = micros();
  Utils::Stats::Measure measure(_model.state.stats, COUNTER_ACTUATOR);
  updateArmingDisabled();
  updateModeMask();
  updateArmed();
  updateAirMode();
  updateScaler();
  updateBuzzer();
  updateDynLpf();
  updateRescueConfig();
  updateLed();

  if (_model.config.debug.mode == DEBUG_PIDLOOP)
  {
    _model.state.debug[4] = micros() - startTime;
  }

  return 1;
}

void Actuator::updateScaler()
{
  for (size_t i = 0; i < SCALER_COUNT; i++)
  {
    uint32_t mode = _model.config.scaler[i].dimension;
    if (!mode) continue;

    short c = _model.config.scaler[i].channel;
    if (c < AXIS_AUX_1) continue;

    float v = _model.state.input.ch[c];
    float min = _model.config.scaler[i].minScale * 0.01f;
    float max = _model.config.scaler[i].maxScale * 0.01f;
    float scale = Utils::map3(v, -1.f, 0.f, 1.f, min, min < 0 ? 0.f : 1.f, max);
    for (size_t x = 0; x < AXIS_COUNT_RPYT; x++)
    {
      if ((x == AXIS_ROLL && (mode & ACT_AXIS_ROLL)) || (x == AXIS_PITCH && (mode & ACT_AXIS_PITCH)) ||
          (x == AXIS_YAW && (mode & ACT_AXIS_YAW)) || (x == AXIS_THRUST && (mode & ACT_AXIS_THRUST)))
      {

        if (mode & ACT_INNER_P) _model.state.innerPid[x].pScale = scale;
        if (mode & ACT_INNER_I) _model.state.innerPid[x].iScale = scale;
        if (mode & ACT_INNER_D) _model.state.innerPid[x].dScale = scale;
        if (mode & ACT_INNER_F) _model.state.innerPid[x].fScale = scale;

        if (mode & ACT_OUTER_P) _model.state.outerPid[x].pScale = scale;
        if (mode & ACT_OUTER_I) _model.state.outerPid[x].iScale = scale;
        if (mode & ACT_OUTER_D) _model.state.outerPid[x].dScale = scale;
        if (mode & ACT_OUTER_F) _model.state.outerPid[x].fScale = scale;
      }
    }
  }
}

void Actuator::updateArmingDisabled()
{
  int errors = _model.state.i2cErrorDelta;
  _model.state.i2cErrorDelta = 0;

  const auto& gyro = _model.state.gyro;

  const bool gyroUnavailable =
      !_model.gyroActive() ||
      !gyro.health.ready() ||
      !gyro.health.readyAt(
          micros(),
          _model.state.loopTimer.interval) ||
      errors != 0;

  _model.setArmingDisabled(
      ARMING_DISABLED_NO_GYRO,
      gyroUnavailable);
  _model.setArmingDisabled(ARMING_DISABLED_FAILSAFE, _model.state.failsafe.phase != FC_FAILSAFE_IDLE);
  _model.setArmingDisabled(ARMING_DISABLED_RX_FAILSAFE, _model.state.input.rxLoss || _model.state.input.rxFailSafe);
  _model.setArmingDisabled(ARMING_DISABLED_THROTTLE, !_model.isThrottleLow());
  _model.setArmingDisabled(ARMING_DISABLED_CALIBRATING, _model.calibrationActive());
  _model.setArmingDisabled(ARMING_DISABLED_MOTOR_PROTOCOL, _model.config.output.protocol == Hal::ESC_PROTOCOL_DISABLED);
  _model.setArmingDisabled(
    ARMING_DISABLED_REBOOT_REQUIRED,
    _model.getRebootRequired() ||
    _model.state.mode.rescueConfigMode == RESCUE_CONFIG_ACTIVE);

  if (_model.config.arming.smallAngle < 180.0f &&
      _model.accelActive())
  {
    const float maxTiltRad =
        Utils::toRad(_model.config.arming.smallAngle);

    const float roll =
        _model.state.attitude.euler[AXIS_ROLL];

    const float pitch =
        _model.state.attitude.euler[AXIS_PITCH];

    const float up = std::cos(roll) * std::cos(pitch);
    const bool unsafeAngle =
        !_model.attitudeReady(micros()) || !std::isfinite(up) ||
        up < std::cos(maxTiltRad);

    _model.setArmingDisabled(
        ARMING_DISABLED_ANGLE,
        unsafeAngle);
  }
  else
  {
    _model.setArmingDisabled(
        ARMING_DISABLED_ANGLE,
        false);
  }
  const uint32_t gpsNow = micros();

  _model.state.gps.navigation.expire(gpsNow);

  _model.setArmingDisabled(
      ARMING_DISABLED_GPS,
      !_model.gpsArmingReady(gpsNow));
}

void Actuator::updateModeMask()
{
  uint32_t newMask = 0;
  for (size_t i = 0; i < ACTUATOR_CONDITIONS; i++)
  {
    ActuatorCondition* c = &_model.config.conditions[i];
    if (c->min >= c->max) continue; // inactive

    int16_t min = c->min;                              // * 25 + 900;
    int16_t max = c->max;                              // * 25 + 900;
    size_t ch = c->ch;                                 // + AXIS_AUX_1;
    if (ch < AXIS_AUX_1 || ch >= AXIS_COUNT) continue; // invalid channel
    if (c->id >= MODE_COUNT) continue;

    int16_t val = _model.state.input.us[ch];
    if (val > min && val < max)
    {
      newMask |= 1 << c->id;
    }
  }

  _model.updateSwitchActive(newMask);
  // Position Hold activation belongs to the
  // qualified horizontal control route.
  newMask &= ~(1u << MODE_POSITION_HOLD);

  const bool altitudeRequested =
    _model.isSwitchActive(MODE_ALTHOLD);

  auto& altitudeHealth =
    _model.state.altitude.health;

  const auto& altitudeInput = _model.state.input;

  const bool altitudeInputHealthy =
    altitudeInput.frameCount >= 5 &&
    altitudeInput.channelsValid &&
    !altitudeInput.rxLoss &&
    !altitudeInput.rxFailSafe &&
    micros() - altitudeInput.signalTime < 200000u &&
    _model.state.failsafe.phase == FC_FAILSAFE_IDLE &&
    !_model.isSwitchActive(MODE_FAILSAFE);

  bool altitudeSwitchReleased = false;

  if (!altitudeRequested && altitudeInputHealthy)
  {
    bool configured = false;
    bool released = true;

    for (size_t i = 0; i < ACTUATOR_CONDITIONS; ++i)
    {
      const auto& condition = _model.config.conditions[i];

      if (condition.id != MODE_ALTHOLD ||
          condition.min >= condition.max)
      {
        continue;
      }

      configured = true;

      const size_t ch = condition.ch;

      if (ch < AXIS_AUX_1 ||
          ch >= altitudeInput.channelCount ||
          ch >= INPUT_CHANNELS)
      {
        released = false;
        break;
      }

      const auto& channel =
        _model.config.input.channel[ch];

      if (channel.min >= channel.max)
      {
        released = false;
        break;
      }

      const int32_t raw =
        static_cast<int32_t>(altitudeInput.raw[ch]) -
        (static_cast<int32_t>(_model.config.input.midRc) - 1500);

      const int32_t value = Utils::mapi(
        raw, channel.min, channel.max, 1000, 2000);

      if (value < _model.config.input.minRc ||
          value > _model.config.input.maxRc ||
          (value > condition.min && value < condition.max))
      {
        released = false;
        break;
      }
    }

    altitudeSwitchReleased = configured && released;
  }

  if (altitudeRequested &&
      !_model.isModeActive(MODE_ARMED))
  {
    altitudeHealth.blocked = true;
  }
  else if (altitudeSwitchReleased)
  {
    altitudeHealth.blocked = false;
  }

  _model.setArmingDisabled(
    ARMING_DISABLED_ALTHOLD, false);

  auto& accelHealth = _model.state.accel.health;

  const uint32_t angleMask = 1u << MODE_ANGLE;
  const uint32_t altitudeMask = 1u << MODE_ALTHOLD;
  const uint32_t horizonMask = 1u << MODE_HORIZON;
  const uint32_t beginnerMask = 1u << MODE_BEGINNER;
  const uint32_t sportMask = 1u << MODE_SPORT;

  if (newMask & beginnerMask)
  {
    newMask &= ~sportMask;
    newMask |= angleMask;
  }

  if (newMask & angleMask)
  {
    newMask &= ~horizonMask;
  }

  const uint32_t levelMask =
      angleMask | horizonMask;

  const uint32_t assistedMask =
      levelMask | altitudeMask | beginnerMask;

  const bool requested =
      (newMask & assistedMask) != 0;

  const bool unavailable =
      !_model.attitudeReady(micros()) ||
      ((newMask & levelMask) &&
       !_model.levelConfigValid());
  if (!requested)
  {
    accelHealth.blocked = false;
  }
  else if (unavailable && _model.isModeActive(MODE_ARMED))
  {
    accelHealth.blocked = true;
  }

  if (requested && (accelHealth.blocked || unavailable))
  {
    newMask &= ~assistedMask;

    if (!_model.isModeActive(MODE_ARMED))
    {
      _model.setArmingDisabled(
          ARMING_DISABLED_ANGLE,
          true);
    }
  }
  if (altitudeRequested)
  {
    const bool armed =
      _model.isModeActive(MODE_ARMED) &&
      (newMask & (1u << MODE_ARMED));

    const bool angleRequested =
      (newMask & angleMask) != 0;

    const bool entering =
      !_model.isModeActive(MODE_ALTHOLD);

    const float stick =
      _model.state.input.ch[AXIS_THRUST];

    const bool entryAllowed =
      !entering ||
      Utils::AltitudeCommand::centered(stick);

    const bool available =
      armed &&
      angleRequested &&
      entryAllowed &&
      _model.altitudeReady(micros());

    if (!available || altitudeHealth.blocked)
    {
      newMask &= ~altitudeMask;
      altitudeHealth.blocked = true;
    }
  }

  _model.setArmingDisabled(
      ARMING_DISABLED_FAILSAFE,
      _model.state.failsafe.phase != FC_FAILSAFE_IDLE);

  _model.setArmingDisabled(
      ARMING_DISABLED_BOXFAILSAFE,
      _model.isSwitchActive(MODE_FAILSAFE));

  auto& input = _model.state.input;

  const bool armRequested =
      _model.isSwitchActive(MODE_ARMED);

  const bool newArmRequest =
      armRequested && !_model.isModeActive(MODE_ARMED);

  if (input.armReleaseRequired || newArmRequest)
  {
    const bool armInputHealthy =
        input.frameCount >= 5 &&
        input.channelsValid &&
        !input.rxLoss &&
        !input.rxFailSafe &&
        micros() - input.signalTime < 200000u &&
        _model.state.failsafe.phase == FC_FAILSAFE_IDLE &&
        !_model.isSwitchActive(MODE_FAILSAFE);

    bool armChannelValid = false;
    bool rawArmRequested = false;

    for (size_t i = 0; i < ACTUATOR_CONDITIONS; ++i)
    {
      const auto& condition = _model.config.conditions[i];

      if (condition.id != MODE_ARMED ||
          condition.min >= condition.max)
      {
        continue;
      }

      const size_t ch = condition.ch;

      if (ch < AXIS_AUX_1 ||
          ch >= input.channelCount ||
          ch >= INPUT_CHANNELS)
      {
        armChannelValid = false;
        break;
      }

      const auto& channel = _model.config.input.channel[ch];

      if (channel.min >= channel.max)
      {
        armChannelValid = false;
        break;
      }

      const int32_t raw =
          static_cast<int32_t>(input.raw[ch]) -
          (static_cast<int32_t>(_model.config.input.midRc) - 1500);

      const int32_t value =
          Utils::mapi(raw, channel.min, channel.max, 1000, 2000);

      if (value < _model.config.input.minRc ||
          value > _model.config.input.maxRc)
      {
        armChannelValid = false;
        break;
      }

      armChannelValid = true;

      if (value > condition.min && value < condition.max)
      {
        rawArmRequested = true;
      }
    }

    if (!armInputHealthy ||
        !armChannelValid ||
        rawArmRequested != armRequested)
    {
      input.armReleaseRequired = true;
    }
    else if (!armRequested)
    {
      input.armReleaseRequired = false;
    }
  }

  _model.setArmingDisabled(
      ARMING_DISABLED_ARM_SWITCH,
      input.armReleaseRequired ||
          (_model.armingDisabled() && armRequested));

  if (_model.state.failsafe.phase != FC_FAILSAFE_IDLE)
  {
    newMask |= (1 << MODE_FAILSAFE);
  }

  const uint32_t headingMask =
      1u << MODE_HEADING_HOLD;

  auto& mode = _model.state.mode;

  const bool headingRequested =
      _model.isSwitchActive(MODE_HEADING_HOLD);

  if (!headingRequested &&
      altitudeInputHealthy)
  {
    mode.headingBlocked = false;
  }

  if (headingRequested)
  {
    const bool headingAllowed =
        _model.isModeActive(MODE_ARMED) &&
        (newMask & (1u << MODE_ARMED)) &&
        (newMask & angleMask) &&
        !(newMask & horizonMask) &&
        !_model.isThrottleLow() &&
        _model.headingReady(micros());

    if (!headingAllowed || mode.headingBlocked)
    {
      newMask &= ~headingMask;
      mode.headingBlocked = true;
      mode.headingCaptured = false;
    }
  }

  for (size_t i = 0; i < MODE_COUNT; i++)
  {
    bool newVal = newMask & (1 << i);
    bool oldVal = _model.state.mode.mask & (1 << i);
    if (newVal == oldVal) continue; // mode unchanged
    if (newVal && !canActivateMode((FlightMode)i))
    {
      newMask &= ~(1 << i); // block activation, clear bit
    }
  }

  if (!(newMask & (1u << MODE_ARMED)) ||
      !_model.isModeActive(MODE_ARMED) ||
      !_model.state.mode.airmodeAllowed)
  {
    newMask &= ~(1u << MODE_AIRMODE);
  }

  if (!(newMask & angleMask))
  {
    newMask &= ~(headingMask | beginnerMask);
  }

  if (!(newMask & (1u << MODE_ARMED)))
  {
    newMask &= ~headingMask;
  }

  if (!(newMask & headingMask))
  {
    mode.headingCaptured = false;
    mode.headingTarget = 0.f;
  }

  const uint32_t positionMask =
      1u << MODE_POSITION_HOLD;

  const uint32_t positionPrerequisites =
      (1u << MODE_ARMED) |
      (1u << MODE_ANGLE) |
      (1u << MODE_ALTHOLD);

  const uint32_t positionConflicts =
      (1u << MODE_FAILSAFE) |
      (1u << MODE_HORIZON) |
      (1u << MODE_BEGINNER) |
      (1u << MODE_SPORT);

  const bool positionAllowed =
      (newMask & positionPrerequisites) ==
          positionPrerequisites &&
      !(newMask & positionConflicts);

  if (!positionAllowed)
  {
    _model.resetPositionHold();

    newMask &= ~positionMask;
  }
  else if (_model.isModeActive(MODE_POSITION_HOLD))
  {
    const uint32_t now = micros();

    bool positionRequested = false;

    const bool switchValid =
        _model.positionSwitch(positionRequested);

    if (switchValid &&
        positionRequested &&
        _model.positionRoute.active(now) &&
        _model.horizontalEstimateReady(now) &&
        _model.headingReady(now) &&
        _model.altitudeReady(now))
    {
      newMask |= positionMask;
    }
    else
    {
      _model.resetPositionHold();

      newMask &= ~positionMask;
    }
  }
  _model.updateModes(newMask);
}

bool Actuator::canActivateMode(FlightMode mode)
{
  switch (mode)
  {
    case MODE_ARMED:
      return !_model.state.input.armReleaseRequired &&
             !_model.armingDisabled() &&
             _model.isThrottleLow() &&
             _model.state.gyro.health.readyAt(
                 micros(),
                 _model.state.loopTimer.interval);
    case MODE_ANGLE:
    case MODE_HORIZON:
    case MODE_BEGINNER:
      return _model.levelConfigValid() &&
             !_model.state.accel.health.blocked &&
             _model.attitudeReady(micros());

    case MODE_SPORT:
      return !_model.isSwitchActive(MODE_BEGINNER);

    case MODE_HEADING_HOLD:
      return _model.isModeActive(MODE_ARMED) &&
             !_model.isThrottleLow() &&
             !_model.state.mode.headingBlocked &&
             _model.headingReady(micros());

    case MODE_AIRMODE:
      return _model.state.mode.airmodeAllowed;

    case MODE_ALTHOLD:
      return _model.isModeActive(MODE_ARMED) &&
             (_model.isSwitchActive(MODE_ANGLE) ||
              _model.isSwitchActive(MODE_BEGINNER)) &&
             !_model.state.altitude.health.blocked &&
             Utils::AltitudeCommand::centered(
               _model.state.input.ch[AXIS_THRUST]) &&
             _model.altitudeReady(micros());
    case MODE_POSITION_HOLD:
      return false;
    default:
      return true;
  }
}

void Actuator::updateArmed()
{
  if (_model.hasChanged(MODE_ARMED))
  {
    bool armed = _model.isModeActive(MODE_ARMED);
    if (armed)
    {
      _model.state.mode.disarmReason = DISARM_REASON_SYSTEM;
      _model.state.mode.rescueConfigMode = RESCUE_CONFIG_DISABLED;
    }
    else if (!armed && _model.state.mode.disarmReason == DISARM_REASON_SYSTEM)
    {
      _model.state.mode.disarmReason = DISARM_REASON_SWITCH;
    }
    if (armed) _model.setGpsHome();
  }
}

void Actuator::updateAirMode()
{
  bool armed = _model.isModeActive(MODE_ARMED);
  if (!armed)
  {
    _model.state.mode.airmodeAllowed = false;
  }
  const int16_t airModeActivateThreshold = _model.config.input.airModeActivateThreshold * 10 + 1000;
  if (armed && !_model.state.mode.airmodeAllowed &&
      _model.state.input.us[AXIS_THRUST] > airModeActivateThreshold) // activate airmode in the air
  {
    _model.state.mode.airmodeAllowed = true;
  }
}

void Actuator::updateBuzzer()
{
  if (_model.isModeActive(MODE_FAILSAFE))
  {
    _model.state.buzzer.play(BUZZER_RX_LOST);
  }
  if (_model.state.battery.warn(_model.config.vbat.cellWarning))
  {
    _model.state.buzzer.play(BUZZER_BAT_LOW);
  }
  if (_model.isModeActive(MODE_BUZZER))
  {
    _model.state.buzzer.play(BUZZER_RX_SET);
  }
  if ((_model.hasChanged(MODE_ARMED)))
  {
    _model.state.buzzer.push(_model.isModeActive(MODE_ARMED) ? BUZZER_ARMING : BUZZER_DISARMING);
  }
  auto& gps = _model.state.gps;

  if (!gps.wasLocked &&
      _model.gpsNavigationReady(micros()))
  {
    _model.state.buzzer.play(BUZZER_READY_BEEP);

    gps.wasLocked = true;
  }
}

void Actuator::updateDynLpf()
{
  return; // temporary disable
  int scale = std::clamp((int)_model.state.input.us[AXIS_THRUST], 1000, 2000);
  if (_model.config.gyro.dynLpfFilter.cutoff > 0)
  {
    int gyroFreq =
        Utils::map(scale, 1000, 2000, _model.config.gyro.dynLpfFilter.cutoff, _model.config.gyro.dynLpfFilter.freq);
    for (size_t i = 0; i < AXIS_COUNT_RPY; i++)
    {
      _model.state.gyro.filter[i].reconfigure(gyroFreq);
    }
  }
  if (_model.config.dterm.dynLpfFilter.cutoff > 0)
  {
    int dtermFreq =
        Utils::map(scale, 1000, 2000, _model.config.dterm.dynLpfFilter.cutoff, _model.config.dterm.dynLpfFilter.freq);
    for (size_t i = 0; i < AXIS_COUNT_RPY; i++)
    {
      _model.state.innerPid[i].dtermFilter.reconfigure(dtermFreq);
    }
  }
}

void Actuator::updateRescueConfig()
{
  switch (_model.state.mode.rescueConfigMode)
  {
    case RESCUE_CONFIG_PENDING:
      // if some rc frames are received, disable to prevent activate later
      if (_model.state.input.frameCount > 100)
      {
        _model.state.mode.rescueConfigMode = RESCUE_CONFIG_DISABLED;
      }
      if (_model.state.failsafe.phase != FC_FAILSAFE_IDLE && _model.config.rescueConfigDelay > 0 &&
          millis() > _model.config.rescueConfigDelay * 1000)
      {
        _model.state.mode.rescueConfigMode = RESCUE_CONFIG_ACTIVE;
      }
      break;
    case RESCUE_CONFIG_ACTIVE:
    case RESCUE_CONFIG_DISABLED:
      // nothing to do here
      break;
  }
}

void Actuator::updateLed()
{
  if (_model.isModeActive(MODE_ARMED) || _model.state.mode.isLongClickActive())
  {
    if (_model.state.mode.isLongClickActive()) _model.setGpsHome();
    _model.state.led.setStatus(Connect::LED_ON);
  }
  else if (_model.armingDisabled())
  {
    _model.state.led.setStatus(Connect::LED_ERROR);
  }
  else
  {
    _model.state.led.setStatus(Connect::LED_OK);
  }
}

} // namespace Espfc::Control
