#pragma once

#include "Utils/HorizontalEstimator.hpp"

#include <cmath>
#include <cstdint>

namespace Espfc::Control {

enum class PositionHoldStatus : uint8_t
{
  DISABLED,
  WAITING_FOR_RELEASE,
  CAPTURED,
  ACTIVE,
  PILOT_OVERRIDE,
  UNAVAILABLE,
  FRAME_CHANGED,
  INVALID_INPUT,
  STALE,
  INVALID_INTERVAL,
  EXCESSIVE_ERROR,
  CAPTURE_TOO_FAST
};

struct PositionHoldInput
{
  Utils::HorizontalVector position;
  Utils::HorizontalVector velocity;

  uint32_t nowUs = 0;
  uint32_t sampleUs = 0;
  uint32_t intervalMs = 0;
  uint32_t frameId = 0;

  float rollStick = 0.0f;
  float pitchStick = 0.0f;

  bool requested = false;
  bool requestValid = false;

  bool armed = false;
  bool angleActive = false;
  bool altitudeActive = false;

  bool navigationReady = false;
  bool headingReady = false;
  bool altitudeReady = false;

  bool receiverReady = false;
  bool failsafe = false;
  bool saturated = false;
};

struct PositionHoldOutput
{
  Utils::HorizontalVector target;
  Utils::HorizontalVector error;
  Utils::HorizontalVector desiredVelocity;
  Utils::HorizontalVector velocityError;
  Utils::HorizontalVector integral;
  Utils::HorizontalVector acceleration;

  uint32_t frameId = 0;

  bool valid = false;
  bool velocityLimited = false;
  bool accelerationLimited = false;
  bool slewLimited = false;
  bool integralFrozen = false;
};

class PositionHold
{
public:
  using Vector = Utils::HorizontalVector;

  static constexpr float POSITION_P = 0.50f;
  static constexpr float VELOCITY_P = 1.00f;
  static constexpr float VELOCITY_I = 0.15f;

  static constexpr float POSITION_DEADBAND_M = 0.50f;

  static constexpr float MAX_VELOCITY_M_S = 2.00f;

  static constexpr float MAX_ACCELERATION_M_S2 =
      1.50f;

  static constexpr float MAX_INTEGRAL_M_S2 =
      0.35f;

  static constexpr float MAX_JERK_M_S3 = 2.00f;

  static constexpr float MAX_ERROR_M = 15.0f;

  static constexpr float CAPTURE_SPEED_M_S = 0.50f;

  static constexpr float PILOT_OVERRIDE = 0.10f;

  static constexpr uint32_t TIMEOUT_US =
      Utils::HorizontalEstimator::TIMEOUT_US;

  static constexpr uint32_t MIN_INTERVAL_MS =
      Utils::HorizontalEstimator::MIN_INTERVAL_MS;

  static constexpr uint32_t MAX_INTERVAL_MS =
      Utils::HorizontalEstimator::MAX_INTERVAL_MS;

  bool update(const PositionHoldInput& input)
  {
    if (!input.requestValid ||
        !input.receiverReady ||
        input.failsafe)
    {
      return block(PositionHoldStatus::UNAVAILABLE);
    }

    if (!input.requested)
    {
      clearController();

      _releaseRequired = false;
      _status = PositionHoldStatus::DISABLED;

      return false;
    }

    if (_releaseRequired)
    {
      _status = PositionHoldStatus::WAITING_FOR_RELEASE;

      return false;
    }

    if (!input.armed ||
        !input.angleActive ||
        !input.altitudeActive ||
        !input.navigationReady ||
        !input.headingReady ||
        !input.altitudeReady)
    {
      return block(PositionHoldStatus::UNAVAILABLE);
    }

    if (!finite(input.position) ||
        !finite(input.velocity) ||
        !std::isfinite(input.rollStick) ||
        !std::isfinite(input.pitchStick) ||
        input.frameId == 0u ||
        std::abs(input.rollStick) > 1.0f ||
        std::abs(input.pitchStick) > 1.0f)
    {
      return block(PositionHoldStatus::INVALID_INPUT);
    }

    constexpr float radius =
        Utils::HorizontalEstimator::MAX_RADIUS_M;

    constexpr float maximumSpeed =
        Utils::HorizontalEstimator::MAX_SPEED_M_S;

    if (normSquared(input.position) >
            radius * radius ||
        normSquared(input.velocity) >
            maximumSpeed * maximumSpeed)
    {
      return block(PositionHoldStatus::INVALID_INPUT);
    }

    if (uint32_t(input.nowUs - input.sampleUs) >=
        TIMEOUT_US)
    {
      return block(PositionHoldStatus::STALE);
    }

    const float stickSquared =
        input.rollStick * input.rollStick +
        input.pitchStick * input.pitchStick;

    if (stickSquared >
        PILOT_OVERRIDE * PILOT_OVERRIDE)
    {
      return block(PositionHoldStatus::PILOT_OVERRIDE);
    }

    if (!_captured)
    {
      return capture(input);
    }

    if (input.frameId != _frameId)
    {
      return block(PositionHoldStatus::FRAME_CHANGED);
    }

    if (input.sampleUs == _lastSampleUs)
    {
      return _output.valid;
    }

    const uint32_t elapsedUs =
        uint32_t(input.sampleUs - _lastSampleUs);

    if (elapsedUs >= TIMEOUT_US ||
        input.intervalMs < MIN_INTERVAL_MS ||
        input.intervalMs >= MAX_INTERVAL_MS)
    {
      return block(PositionHoldStatus::INVALID_INTERVAL);
    }

    const float dt =
        static_cast<float>(input.intervalMs) *
        0.001f;

    const Vector error =
        subtract(_target, input.position);

    const float errorSquared = normSquared(error);

    if (!std::isfinite(errorSquared) ||
        errorSquared > MAX_ERROR_M * MAX_ERROR_M)
    {
      return block(PositionHoldStatus::EXCESSIVE_ERROR);
    }

    const float distance = std::sqrt(errorSquared);

    Vector effectiveError{};

    if (distance > POSITION_DEADBAND_M)
    {
      effectiveError = scale(
          error,
          (distance - POSITION_DEADBAND_M) /
              distance);
    }

    bool velocityLimited = false;

    const Vector desiredVelocity = limit(
        scale(effectiveError, POSITION_P),
        MAX_VELOCITY_M_S,
        velocityLimited);

    const Vector velocityError =
        subtract(desiredVelocity, input.velocity);

    const Vector proportional =
        scale(velocityError, VELOCITY_P);

    Vector candidateIntegral = _integral;

    bool integralFrozen = input.saturated;

    if (!integralFrozen)
    {
      const Vector increment =
          scale(velocityError, VELOCITY_I * dt);

      bool integralLimited = false;

      candidateIntegral = limit(
          add(_integral, increment),
          MAX_INTEGRAL_M_S2,
          integralLimited);

      const Vector candidate =
          add(proportional, candidateIntegral);

      const bool pushingFurther =
          dot(candidate, increment) > 0.0f;

      const bool exceedsAcceleration =
          normSquared(candidate) >
          MAX_ACCELERATION_M_S2 *
              MAX_ACCELERATION_M_S2;

      if (exceedsAcceleration && pushingFurther)
      {
        candidateIntegral = _integral;
        integralFrozen = true;
      }
    }

    bool accelerationLimited = false;

    Vector acceleration = limit(
        add(proportional, candidateIntegral),
        MAX_ACCELERATION_M_S2,
        accelerationLimited);

    bool slewLimited = false;

    const float maximumChange =
        MAX_JERK_M_S3 * dt;

    const Vector limitedChange = limit(
        subtract(acceleration, _acceleration),
        maximumChange,
        slewLimited);

    acceleration = add(
        _acceleration,
        limitedChange);

    if (slewLimited && !integralFrozen)
    {
      const Vector integralChange =
          subtract(candidateIntegral, _integral);

      const Vector unmet =
          subtract(
              add(proportional, candidateIntegral),
              acceleration);

      if (dot(unmet, integralChange) > 0.0f)
      {
        candidateIntegral = _integral;
        integralFrozen = true;

        bool limitedAgain = false;

        const Vector requested = limit(
            add(proportional, candidateIntegral),
            MAX_ACCELERATION_M_S2,
            limitedAgain);

        accelerationLimited =
            accelerationLimited || limitedAgain;

        bool slewAgain = false;

        acceleration = add(
            _acceleration,
            limit(
                subtract(requested, _acceleration),
                maximumChange,
                slewAgain));

        slewLimited = slewAgain;
      }
    }

    if (!finite(error) ||
        !finite(desiredVelocity) ||
        !finite(velocityError) ||
        !finite(candidateIntegral) ||
        !finite(acceleration))
    {
      return block(PositionHoldStatus::INVALID_INPUT);
    }

    _integral = candidateIntegral;
    _acceleration = acceleration;

    _lastSampleUs = input.sampleUs;

    _output.target = _target;
    _output.error = error;
    _output.desiredVelocity = desiredVelocity;
    _output.velocityError = velocityError;
    _output.integral = _integral;
    _output.acceleration = _acceleration;

    _output.frameId = _frameId;

    _output.velocityLimited = velocityLimited;

    _output.accelerationLimited =
        accelerationLimited;

    _output.slewLimited = slewLimited;
    _output.integralFrozen = integralFrozen;

    _output.valid = true;

    _status = PositionHoldStatus::ACTIVE;

    return true;
  }

  void reset()
  {
    clearController();

    _releaseRequired = true;

    _status =
        PositionHoldStatus::WAITING_FOR_RELEASE;
  }

  bool valid(uint32_t nowUs) const
  {
    return _captured &&
           !_releaseRequired &&
           _output.valid &&
           uint32_t(nowUs - _lastSampleUs) <
               TIMEOUT_US;
  }

  bool read(
      uint32_t nowUs,
      PositionHoldOutput& result) const
  {
    result = PositionHoldOutput{};

    if (!valid(nowUs))
    {
      return false;
    }

    result = _output;

    return true;
  }

  PositionHoldStatus status() const
  {
    return _status;
  }

  bool captured() const
  {
    return _captured;
  }

  bool releaseRequired() const
  {
    return _releaseRequired;
  }

private:
  static bool finite(const Vector& value)
  {
    return std::isfinite(value.north) &&
           std::isfinite(value.east);
  }

  static float normSquared(const Vector& value)
  {
    return value.north * value.north +
           value.east * value.east;
  }

  static float dot(
      const Vector& a,
      const Vector& b)
  {
    return a.north * b.north +
           a.east * b.east;
  }

  static Vector add(
      const Vector& a,
      const Vector& b)
  {
    return {
        a.north + b.north,
        a.east + b.east
    };
  }

  static Vector subtract(
      const Vector& a,
      const Vector& b)
  {
    return {
        a.north - b.north,
        a.east - b.east
    };
  }

  static Vector scale(
      const Vector& value,
      float factor)
  {
    return {
        value.north * factor,
        value.east * factor
    };
  }

  static Vector limit(
      const Vector& value,
      float maximum,
      bool& limited)
  {
    const float lengthSquared =
        normSquared(value);

    limited =
        lengthSquared > maximum * maximum;

    if (!limited)
    {
      return value;
    }

    return scale(
        value,
        maximum / std::sqrt(lengthSquared));
  }

  bool capture(const PositionHoldInput& input)
  {
    if (normSquared(input.velocity) >
        CAPTURE_SPEED_M_S * CAPTURE_SPEED_M_S)
    {
      return block(
          PositionHoldStatus::CAPTURE_TOO_FAST);
    }

    if (input.saturated)
    {
      return block(PositionHoldStatus::UNAVAILABLE);
    }

    _target = input.position;

    _frameId = input.frameId;

    _lastSampleUs = input.sampleUs;

    _integral = Vector{};
    _acceleration = Vector{};

    _captured = true;

    _output = PositionHoldOutput{};

    _output.target = _target;
    _output.frameId = _frameId;

    _output.valid = true;

    _status = PositionHoldStatus::CAPTURED;

    return true;
  }

  void clearController()
  {
    _target = Vector{};
    _integral = Vector{};
    _acceleration = Vector{};

    _frameId = 0u;
    _lastSampleUs = 0u;

    _captured = false;

    _output = PositionHoldOutput{};
  }

  bool block(PositionHoldStatus reason)
  {
    clearController();

    _releaseRequired = true;
    _status = reason;

    return false;
  }

  Vector _target;
  Vector _integral;
  Vector _acceleration;

  PositionHoldOutput _output;

  uint32_t _frameId = 0u;
  uint32_t _lastSampleUs = 0u;

  bool _captured = false;

  bool _releaseRequired = true;

  PositionHoldStatus _status =
      PositionHoldStatus::WAITING_FOR_RELEASE;
};

} // namespace Espfc::Control
