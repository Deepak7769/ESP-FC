#pragma once

#include <cmath>
#include <cstdint>

namespace Espfc::Utils {

enum class HorizontalStatus : uint8_t
{
  UNAVAILABLE,
  INITIALIZING,
  READY,
  STALE,
  INVALID_COORDINATES,
  INVALID_VELOCITY,
  INVALID_INTERVAL,
  OUTSIDE_LOCAL_FRAME,
  INNOVATION_REJECTED,
  NUMERIC_ERROR
};

struct HorizontalVector
{
  float north = 0.0f;
  float east = 0.0f;
};

struct HorizontalMeasurement
{
  int32_t latitude = 0;
  int32_t longitude = 0;

  int32_t velocityNorth = 0;
  int32_t velocityEast = 0;

  uint32_t epochMs = 0;
  uint32_t receivedUs = 0;
};

class HorizontalEstimator
{
public:
  static constexpr uint32_t TIMEOUT_US = 500000u;

  static constexpr uint32_t WEEK_MS = 604800000u;

  static constexpr uint32_t MIN_INTERVAL_MS = 20u;
  static constexpr uint32_t MAX_INTERVAL_MS = 500u;

  static constexpr uint8_t REQUIRED_SAMPLES = 3u;

  static constexpr float VELOCITY_TAU_S = 0.25f;
  static constexpr float POSITION_TAU_S = 0.75f;

  static constexpr float MAX_SPEED_M_S = 25.0f;
  static constexpr float MAX_INNOVATION_M = 6.0f;
  static constexpr float MAX_RADIUS_M = 2000.0f;

  static constexpr int32_t MAX_LATITUDE_E7 = 850000000;

  bool update(const HorizontalMeasurement& measurement)
  {
    expire(measurement.receivedUs);

    if (!coordinatesValid(
            measurement.latitude,
            measurement.longitude))
    {
      invalidate(HorizontalStatus::INVALID_COORDINATES);
      return false;
    }

    if (measurement.epochMs >= WEEK_MS)
    {
      invalidate(HorizontalStatus::INVALID_INTERVAL);
      return false;
    }

    const HorizontalVector measuredVelocity{
        static_cast<float>(measurement.velocityNorth) *
            0.001f,
        static_cast<float>(measurement.velocityEast) *
            0.001f
    };

    if (!finite(measuredVelocity) ||
        magnitudeSquared(measuredVelocity) >
            MAX_SPEED_M_S * MAX_SPEED_M_S)
    {
      invalidate(HorizontalStatus::INVALID_VELOCITY);
      return false;
    }

    if (!_initialized)
    {
      return initialize(measurement, measuredVelocity);
    }

    const uint32_t intervalMs =
        elapsedEpochMs(
            measurement.epochMs,
            _lastEpochMs);

    if (intervalMs < MIN_INTERVAL_MS ||
        intervalMs >= MAX_INTERVAL_MS)
    {
      invalidate(HorizontalStatus::INVALID_INTERVAL);
      return false;
    }

    const float dt =
        static_cast<float>(intervalMs) * 0.001f;

    HorizontalVector measuredPosition;

    if (!project(
            measurement.latitude,
            measurement.longitude,
            measuredPosition))
    {
      invalidate(HorizontalStatus::OUTSIDE_LOCAL_FRAME);
      return false;
    }

    const float velocityAlpha =
        dt / (VELOCITY_TAU_S + dt);

    const float positionAlpha =
        dt / (POSITION_TAU_S + dt);

    const HorizontalVector filteredVelocity{
        _velocity.north +
            velocityAlpha *
                (measuredVelocity.north -
                 _velocity.north),

        _velocity.east +
            velocityAlpha *
                (measuredVelocity.east -
                 _velocity.east)
    };

    const HorizontalVector predictedPosition{
        _position.north +
            0.5f *
                (_velocity.north +
                 filteredVelocity.north) *
                dt,

        _position.east +
            0.5f *
                (_velocity.east +
                 filteredVelocity.east) *
                dt
    };

    const HorizontalVector innovation{
        measuredPosition.north -
            predictedPosition.north,

        measuredPosition.east -
            predictedPosition.east
    };

    if (!finite(filteredVelocity) ||
        !finite(predictedPosition) ||
        !finite(innovation))
    {
      invalidate(HorizontalStatus::NUMERIC_ERROR);
      return false;
    }

    const float innovationSquared =
        magnitudeSquared(innovation);

    if (innovationSquared >
        MAX_INNOVATION_M * MAX_INNOVATION_M)
    {
      increment(_innovationRejects);

      invalidate(HorizontalStatus::INNOVATION_REJECTED);

      return false;
    }

    const HorizontalVector correctedPosition{
        predictedPosition.north +
            positionAlpha * innovation.north,

        predictedPosition.east +
            positionAlpha * innovation.east
    };

    if (!finite(correctedPosition))
    {
      invalidate(HorizontalStatus::NUMERIC_ERROR);
      return false;
    }

    if (magnitudeSquared(correctedPosition) >
        MAX_RADIUS_M * MAX_RADIUS_M)
    {
      invalidate(HorizontalStatus::OUTSIDE_LOCAL_FRAME);
      return false;
    }

    _position = correctedPosition;
    _velocity = filteredVelocity;

    _innovationM = std::sqrt(innovationSquared);

    _lastEpochMs = measurement.epochMs;
    _lastUpdateUs = measurement.receivedUs;

    _intervalMs = intervalMs;

    if (_acceptedSamples < REQUIRED_SAMPLES)
    {
      ++_acceptedSamples;
    }

    _status =
        _acceptedSamples >= REQUIRED_SAMPLES
            ? HorizontalStatus::READY
            : HorizontalStatus::INITIALIZING;

    return true;
  }

  void expire(uint32_t now)
  {
    if (_initialized &&
        uint32_t(now - _lastUpdateUs) >= TIMEOUT_US)
    {
      increment(_timeouts);

      invalidate(HorizontalStatus::STALE);
    }
  }

  void invalidate(
      HorizontalStatus reason =
          HorizontalStatus::UNAVAILABLE)
  {
    _initialized = false;
    _acceptedSamples = 0;

    _position = HorizontalVector{};
    _velocity = HorizontalVector{};

    _originLatitude = 0;
    _originLongitude = 0;

    _northScale = 0.0f;
    _eastScale = 0.0f;

    _intervalMs = 0;
    _lastEpochMs = 0;
    _lastUpdateUs = 0;

    _innovationM = 0.0f;

    _status = reason;
  }

  void reset()
  {
    invalidate();

    _innovationRejects = 0;
    _timeouts = 0;
  }

  bool ready(uint32_t now) const
  {
    return _initialized &&
           _status == HorizontalStatus::READY &&
           _acceptedSamples >= REQUIRED_SAMPLES &&
           uint32_t(now - _lastUpdateUs) < TIMEOUT_US &&
           finite(_position) &&
           finite(_velocity);
  }

  bool initialized() const
  {
    return _initialized;
  }

  HorizontalStatus status() const
  {
    return _status;
  }

  const HorizontalVector& position() const
  {
    return _position;
  }

  const HorizontalVector& velocity() const
  {
    return _velocity;
  }

  uint32_t frameId() const
  {
    return _frameId;
  }

  uint8_t acceptedSamples() const
  {
    return _acceptedSamples;
  }

  uint32_t intervalMs() const
  {
    return _intervalMs;
  }

  uint32_t lastUpdateUs() const
  {
    return _lastUpdateUs;
  }

  uint32_t innovationRejects() const
  {
    return _innovationRejects;
  }

  uint32_t timeouts() const
  {
    return _timeouts;
  }

  float innovationM() const
  {
    return _innovationM;
  }

  int32_t originLatitude() const
  {
    return _originLatitude;
  }

  int32_t originLongitude() const
  {
    return _originLongitude;
  }

  bool project(
      int32_t latitude,
      int32_t longitude,
      HorizontalVector& result) const
  {
    if (!_initialized ||
        !coordinatesValid(latitude, longitude))
    {
      return false;
    }

    const int64_t latitudeDelta =
        static_cast<int64_t>(latitude) -
        static_cast<int64_t>(_originLatitude);

    int64_t longitudeDelta =
        static_cast<int64_t>(longitude) -
        static_cast<int64_t>(_originLongitude);

    constexpr int64_t HALF_WORLD_E7 =
        1800000000LL;

    constexpr int64_t FULL_WORLD_E7 =
        3600000000LL;

    if (longitudeDelta > HALF_WORLD_E7)
    {
      longitudeDelta -= FULL_WORLD_E7;
    }
    else if (longitudeDelta < -HALF_WORLD_E7)
    {
      longitudeDelta += FULL_WORLD_E7;
    }

    const HorizontalVector projected{
        static_cast<float>(latitudeDelta) *
            _northScale,

        static_cast<float>(longitudeDelta) *
            _eastScale
    };

    if (!finite(projected) ||
        magnitudeSquared(projected) >
            MAX_RADIUS_M * MAX_RADIUS_M)
    {
      return false;
    }

    result = projected;

    return true;
  }

private:
  static bool coordinatesValid(
      int32_t latitude,
      int32_t longitude)
  {
    return latitude >= -MAX_LATITUDE_E7 &&
           latitude <= MAX_LATITUDE_E7 &&
           longitude >= -1800000000 &&
           longitude <= 1800000000;
  }

  static uint32_t elapsedEpochMs(
      uint32_t current,
      uint32_t previous)
  {
    return current >= previous
        ? current - previous
        : WEEK_MS - previous + current;
  }

  static bool finite(
      const HorizontalVector& value)
  {
    return std::isfinite(value.north) &&
           std::isfinite(value.east);
  }

  static float magnitudeSquared(
      const HorizontalVector& value)
  {
    return value.north * value.north +
           value.east * value.east;
  }

  static void increment(uint32_t& value)
  {
    if (value != UINT32_MAX)
    {
      ++value;
    }
  }

  bool initialize(
      const HorizontalMeasurement& measurement,
      const HorizontalVector& measuredVelocity)
  {
    constexpr float WGS84_A_M = 6378137.0f;

    constexpr float WGS84_E2 =
        0.00669437999014f;

    constexpr float RAD_PER_E7 =
        1.7453292519943296e-9f;

    const float latitudeRad =
        static_cast<float>(measurement.latitude) *
        RAD_PER_E7;

    const float sinLatitude =
        std::sin(latitudeRad);

    const float cosLatitude =
        std::cos(latitudeRad);

    const float denominator =
        1.0f -
        WGS84_E2 *
            sinLatitude *
            sinLatitude;

    if (!std::isfinite(denominator) ||
        denominator <= 0.0f)
    {
      invalidate(HorizontalStatus::NUMERIC_ERROR);
      return false;
    }

    const float root =
        std::sqrt(denominator);

    const float meridianRadius =
        WGS84_A_M *
        (1.0f - WGS84_E2) /
        (denominator * root);

    const float transverseRadius =
        WGS84_A_M / root;

    const float northScale =
        meridianRadius * RAD_PER_E7;

    const float eastScale =
        transverseRadius *
        cosLatitude *
        RAD_PER_E7;

    if (!std::isfinite(northScale) ||
        !std::isfinite(eastScale) ||
        northScale <= 0.0f ||
        eastScale <= 0.0f)
    {
      invalidate(HorizontalStatus::NUMERIC_ERROR);
      return false;
    }

    _originLatitude = measurement.latitude;
    _originLongitude = measurement.longitude;

    _northScale = northScale;
    _eastScale = eastScale;

    _position = HorizontalVector{};
    _velocity = measuredVelocity;

    _lastEpochMs = measurement.epochMs;
    _lastUpdateUs = measurement.receivedUs;

    _intervalMs = 0;
    _innovationM = 0.0f;

    _acceptedSamples = 1u;

    ++_frameId;

    if (_frameId == 0u)
    {
      ++_frameId;
    }

    _initialized = true;

    _status = HorizontalStatus::INITIALIZING;

    return true;
  }

  HorizontalStatus _status =
      HorizontalStatus::UNAVAILABLE;

  HorizontalVector _position;
  HorizontalVector _velocity;

  int32_t _originLatitude = 0;
  int32_t _originLongitude = 0;

  float _northScale = 0.0f;
  float _eastScale = 0.0f;

  float _innovationM = 0.0f;

  uint32_t _lastEpochMs = 0;
  uint32_t _lastUpdateUs = 0;
  uint32_t _intervalMs = 0;

  uint32_t _frameId = 0;
  uint32_t _innovationRejects = 0;
  uint32_t _timeouts = 0;

  uint8_t _acceptedSamples = 0;

  bool _initialized = false;
};

} // namespace Espfc::Utils
