#pragma once

#include "Control/PositionHold.hpp"

#include <cmath>
#include <cstdint>

namespace Espfc::Control {

struct PositionAxes
{
  int8_t yawSign = 0;
  int8_t rollSign = 0;
  int8_t pitchSign = 0;

  float headingOffsetRad = 0.0f;

  bool verified = false;

  bool valid() const
  {
    return verified &&
           (yawSign == 1 || yawSign == -1) &&
           (rollSign == 1 || rollSign == -1) &&
           (pitchSign == 1 || pitchSign == -1) &&
           std::isfinite(headingOffsetRad) &&
           std::abs(headingOffsetRad) <=
               3.14159265358979323846f;
  }
};

// Keep disabled until the installed aircraft's
// sensor and correction directions are verified.
inline constexpr PositionAxes POSITION_AXES{};

struct PositionAngles
{
  float roll = 0.0f;
  float pitch = 0.0f;

  bool valid = false;
};

enum class PositionRouteStatus : uint8_t
{
  DISABLED,
  AXES_UNVERIFIED,
  INVALID_SWITCH,
  WAITING_FOR_RELEASE,
  WAITING_FOR_REQUEST,
  PREREQUISITE_LOST,
  CONTROLLER_REJECTED,
  INVALID_TRANSFORM,
  ACTIVE
};

class PositionRoute
{
public:
  static constexpr float GRAVITY_M_S2 =
      9.80665f;

  static constexpr float MAX_TILT_RAD =
      0.13962634015954636f;

  static constexpr uint8_t RELEASE_FRAMES = 3u;

  static bool transform(
      const Utils::HorizontalVector& acceleration,
      float yawRad,
      float configuredLimitRad,
      const PositionAxes& axes,
      PositionAngles& result)
  {
    result = PositionAngles{};

    if (!axes.valid() ||
        !std::isfinite(yawRad) ||
        !std::isfinite(configuredLimitRad) ||
        configuredLimitRad <= 0.0f ||
        configuredLimitRad >= 1.57079632679f ||
        !std::isfinite(acceleration.north) ||
        !std::isfinite(acceleration.east))
    {
      return false;
    }

    const float accelerationSquared =
        acceleration.north * acceleration.north +
        acceleration.east * acceleration.east;

    constexpr float maximum =
        PositionHold::MAX_ACCELERATION_M_S2;

    if (!std::isfinite(accelerationSquared) ||
        accelerationSquared >
            maximum * maximum + 0.0001f)
    {
      return false;
    }

    const float heading =
        static_cast<float>(axes.yawSign) *
            yawRad +
        axes.headingOffsetRad;

    if (!std::isfinite(heading))
    {
      return false;
    }

    const float c = std::cos(heading);
    const float s = std::sin(heading);

    const float forward =
        acceleration.north * c +
        acceleration.east * s;

    const float right =
        -acceleration.north * s +
        acceleration.east * c;

    float roll =
        static_cast<float>(axes.rollSign) *
        std::atan2(right, GRAVITY_M_S2);

    float pitch =
        static_cast<float>(axes.pitchSign) *
        std::atan2(forward, GRAVITY_M_S2);

    if (!std::isfinite(roll) ||
        !std::isfinite(pitch))
    {
      return false;
    }

    const float maximumTilt =
        configuredLimitRad < MAX_TILT_RAD
            ? configuredLimitRad
            : MAX_TILT_RAD;

    const float tiltSquared =
        roll * roll + pitch * pitch;

    if (tiltSquared >
        maximumTilt * maximumTilt)
    {
      const float scale =
          maximumTilt / std::sqrt(tiltSquared);

      roll *= scale;
      pitch *= scale;
    }

    result.roll = roll;
    result.pitch = pitch;
    result.valid = true;

    return true;
  }

  bool update(
      const PositionHoldInput& input,
      uint32_t receiverFrame,
      float yawRad,
      float configuredLimitRad,
      const PositionAxes& axes)
  {
    _angles = PositionAngles{};

    if (!axes.valid())
    {
      return stop(
          PositionRouteStatus::AXES_UNVERIFIED);
    }

    if (!input.requestValid ||
        !input.receiverReady ||
        input.failsafe)
    {
      return stop(
          PositionRouteStatus::INVALID_SWITCH);
    }

    if (!input.requested)
    {
      _controller.reset();

      if (!_releaseFrameSeen ||
          receiverFrame != _lastReleaseFrame)
      {
        _releaseFrameSeen = true;
        _lastReleaseFrame = receiverFrame;

        if (_releaseFrames < RELEASE_FRAMES)
        {
          ++_releaseFrames;
        }
      }

      if (_releaseFrames >= RELEASE_FRAMES)
      {
        _controller.update(input);

        _released = true;

        _status =
            PositionRouteStatus::WAITING_FOR_REQUEST;
      }
      else
      {
        _status =
            PositionRouteStatus::WAITING_FOR_RELEASE;
      }

      return false;
    }

    if (!_released)
    {
      return stop(
          PositionRouteStatus::WAITING_FOR_RELEASE);
    }

    if (!input.armed ||
        !input.angleActive ||
        !input.altitudeActive ||
        !input.navigationReady ||
        !input.headingReady ||
        !input.altitudeReady)
    {
      return stop(
          PositionRouteStatus::PREREQUISITE_LOST);
    }

    if (!_controller.update(input))
    {
      return stop(
          PositionRouteStatus::CONTROLLER_REJECTED);
    }

    PositionHoldOutput output;

    if (!_controller.read(input.nowUs, output) ||
        !output.valid ||
        output.frameId != input.frameId)
    {
      return stop(
          PositionRouteStatus::CONTROLLER_REJECTED);
    }

    if (!transform(
            output.acceleration,
            yawRad,
            configuredLimitRad,
            axes,
            _angles))
    {
      return stop(
          PositionRouteStatus::INVALID_TRANSFORM);
    }

    _status = PositionRouteStatus::ACTIVE;

    return true;
  }

  void reset()
  {
    stop(PositionRouteStatus::DISABLED);
  }

  bool read(
      uint32_t now,
      PositionAngles& result) const
  {
    result = PositionAngles{};

    if (_status != PositionRouteStatus::ACTIVE ||
        !_angles.valid ||
        !_controller.valid(now))
    {
      return false;
    }

    result = _angles;

    return true;
  }

  bool active(uint32_t now) const
  {
    return _status == PositionRouteStatus::ACTIVE &&
           _angles.valid &&
           _controller.valid(now);
  }

  PositionRouteStatus status() const
  {
    return _status;
  }

  bool released() const
  {
    return _released;
  }

  bool diagnostics(
      uint32_t now,
      PositionHoldOutput& output) const
  {
    output = PositionHoldOutput{};

    return active(now) &&
           _controller.read(now, output);
  }

private:
  bool stop(PositionRouteStatus reason)
  {
    _controller.reset();

    _angles = PositionAngles{};

    _released = false;

    _releaseFrames = 0;
    _releaseFrameSeen = false;
    _lastReleaseFrame = 0;

    _status = reason;

    return false;
  }

  PositionHold _controller;

  PositionAngles _angles;

  PositionRouteStatus _status =
      PositionRouteStatus::DISABLED;

  uint32_t _lastReleaseFrame = 0;

  uint8_t _releaseFrames = 0;

  bool _releaseFrameSeen = false;
  bool _released = false;
};

} // namespace Espfc::Control
