#pragma once

#include "Model.hpp"
#include "Hal/Time.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace Espfc::Control {

class Altitude
{
public:
  explicit Altitude(Model& model): _model(model) {}

  int begin()
  {
    reset();
    return 1;
  }

  int reload(ModelChangeEvent event)
  {
    if (event == MODEL_CHANGE_FILTER ||
        event == MODEL_CHANGE_ACCEL)
    {
      reset();
    }

    return 1;
  }

  int update()
  {
    Utils::Stats::Measure measure(
      _model.state.stats, COUNTER_IMU_FUSION2);

    auto& state = _model.state;
    auto& altitude = state.altitude;
    auto& health = altitude.health;
    const auto& baro = state.baro;

    const uint32_t now = micros();

    if (!_model.baroActive() ||
        !health.baroFresh(now) ||
        !_model.attitudeReady(now) ||
        baro.altitudeBiasSamples != 0 ||
        !std::isfinite(baro.altitudeGround) ||
        !std::isfinite(state.accel.world.z))
    {
      invalidate();
      return 0;
    }

    const uint32_t elapsed = now - _lastUpdate;

    if (!_initialized ||
        elapsed > Utils::AltitudeHealth::ESTIMATE_TIMEOUT_US)
    {
      altitude.height = baro.altitudeGround;
      altitude.vario = 0.f;

      _lastUpdate = now;
      _lastBaro = health.lastBaro;
      _sequence = health.sequence;
      _initialized = true;

      health.acceptEstimate(now);
      return 1;
    }

    if (elapsed == 0) return 0;

    _lastUpdate = now;

    const float dt = elapsed * 0.000001f;

    const float acceleration = std::clamp(
      state.accel.world.z, -30.f, 30.f);

    float height =
      altitude.height +
      altitude.vario * dt +
      0.5f * acceleration * dt * dt;

    float velocity =
      altitude.vario + acceleration * dt;

    if (_sequence != health.sequence)
    {
      const uint32_t baroElapsed =
        health.lastBaro - _lastBaro;

      _lastBaro = health.lastBaro;
      _sequence = health.sequence;

      if (baroElapsed == 0 ||
          baroElapsed >
            Utils::AltitudeHealth::BARO_TIMEOUT_US)
      {
        invalidate();
        return 0;
      }

      const float baroDt = baroElapsed * 0.000001f;

      const float tau = std::clamp(
        _model.config.altHold.baroTau * 0.1f,
        0.5f, 5.f);

      const float residual =
        baro.altitudeGround - height;

      if (!std::isfinite(residual) ||
          std::fabs(residual) > 5.f)
      {
        invalidate();
        return 0;
      }

      const float frequency = 1.f / tau;

      const float heightGain = std::clamp(
        2.f * frequency * baroDt, 0.f, 1.f);

      const float velocityGain =
        frequency * frequency * baroDt;

      height += heightGain * residual;
      velocity += velocityGain * residual;
    }

    if (!std::isfinite(height) ||
        !std::isfinite(velocity) ||
        std::fabs(velocity) > 20.f)
    {
      invalidate();
      return 0;
    }

    altitude.height = height;
    altitude.vario = velocity;

    health.acceptEstimate(now);

    if (_model.config.debug.mode == DEBUG_ALTITUDE)
    {
      state.debug[0] = std::clamp(
        lrintf(baro.altitudeGround * 100.f),
        -32000l, 32000l);

      state.debug[1] = std::clamp(
        lrintf(baro.vario * 100.f),
        -32000l, 32000l);

      state.debug[2] = std::clamp(
        lrintf(height * 100.f),
        -32000l, 32000l);

      state.debug[3] = std::clamp(
        lrintf(velocity * 100.f),
        -32000l, 32000l);
    }

    return 1;
  }

private:
  void invalidate()
  {
    _initialized = false;
    _model.state.altitude.health.estimateValid = false;
  }

  void reset()
  {
    auto& altitude = _model.state.altitude;

    altitude.height = 0.f;
    altitude.vario = 0.f;
    altitude.health.estimateValid = false;
    altitude.command.reset();
    altitude.blend = 0.f;

    _lastUpdate = 0;
    _lastBaro = 0;
    _sequence = 0;
    _initialized = false;
  }

  Model& _model;

  uint32_t _lastUpdate = 0;
  uint32_t _lastBaro = 0;
  uint32_t _sequence = 0;

  bool _initialized = false;
};

} // namespace Espfc::Control
