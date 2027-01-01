#include "Telemetry/TelemetryCRSF.hpp"
#include "Hal/Time.hpp"
#include "Utils/Math.hpp"
#include <algorithm>
#include <cmath>

// https://github.com/crsf-wg/crsf/wiki/CRSF_FRAMETYPE_MSP_REQ - not correct
// https://github.com/betaflight/betaflight/blob/2525be9a3369fa666d8ce1485ec5ad344326b085/src/main/telemetry/crsf.c#L664
// https://github.com/betaflight/betaflight/blob/2525be9a3369fa666d8ce1485ec5ad344326b085/src/main/telemetry/msp_shared.c#L46

namespace Espfc {

namespace Telemetry {

int TelemetryCRSF::begin()
{
  return 1;
}

int TelemetryCRSF::process(Stream::ReadWritable& s) const
{
  Rc::CrsfMessage frame{};
  TelemetryState next = CRSF_TELEMETRY_STATE_ATTI;

  const uint32_t now = micros();

  const bool gpsReady = _model.gpsDiagnosticReady(now);

  const bool baroReady =
      _model.baroTelemetryReady(now);

  switch (_current)
  {
    case CRSF_TELEMETRY_STATE_ATTI:
      next = CRSF_TELEMETRY_STATE_BAT;

      if (!std::isfinite(_model.state.attitude.euler.x) ||
          !std::isfinite(_model.state.attitude.euler.y) ||
          !std::isfinite(_model.state.attitude.euler.z))
      {
        _current = next;
        return 0;
      }

      attitude(frame);
      break;

    case CRSF_TELEMETRY_STATE_BAT:
      next = CRSF_TELEMETRY_STATE_FM;

      if (!std::isfinite(_model.state.battery.voltage) ||
          !std::isfinite(_model.state.battery.current) ||
          !std::isfinite(_model.state.battery.percentage))
      {
        _current = next;
        return 0;
      }

      battery(frame);
      break;

    case CRSF_TELEMETRY_STATE_FM:
      flightMode(frame);

      next = gpsReady ? CRSF_TELEMETRY_STATE_GPS
                      : (baroReady ? CRSF_TELEMETRY_STATE_BARO : CRSF_TELEMETRY_STATE_HB);
      break;

    case CRSF_TELEMETRY_STATE_GPS:
      next = baroReady ? CRSF_TELEMETRY_STATE_BARO : CRSF_TELEMETRY_STATE_HB;

      if (!gpsReady)
      {
        _current = next;
        return 0;
      }

      gps(frame);
      break;

    case CRSF_TELEMETRY_STATE_BARO:
      next = CRSF_TELEMETRY_STATE_HB;

      if (!baroReady)
      {
        _current = next;
        return 0;
      }

      vario(frame);
      break;

    case CRSF_TELEMETRY_STATE_GPS_SNAPSHOT:
      next = CRSF_TELEMETRY_STATE_ATTI;

      if (!_gpsSnapshotEnabled)
      {
        _current = next;
        return 0;
      }

      gpsSnapshot(frame, now);
      break;

    default:
      heartbeat(frame);

      next = _gpsSnapshotEnabled
          ? CRSF_TELEMETRY_STATE_GPS_SNAPSHOT
          : CRSF_TELEMETRY_STATE_ATTI;

      break;
  }

  const int frameLength = static_cast<int>(frame.size) + 2;

  if (s.availableForWrite() < frameLength)
  {
    return 0;
  }

  send(frame, s);
  _current = next;

  return 1;
}

int TelemetryCRSF::sendMsp(Stream::ReadWritable& s, Connect::MspResponse resp, uint8_t origin)
{
  size_t size = resp.serialize(_buff, sizeof(_buff));
  if (size < 4) return 0;
  const uint8_t* beg = _buff + 3;        // skip msp header
  const uint8_t* end = _buff + size - 1; // skip crc
  uint8_t version = resp.version == Connect::MSP_V1 ? 1 : 2;
  size_t iter = 0;
  const size_t iterMax = (sizeof(_buff) + Rc::CRSF_MSP_CHUNK_SIZE_MAX - 1) / Rc::CRSF_MSP_CHUNK_SIZE_MAX;
  Rc::CrsfMessage frame;
  do
  {
    beg = Rc::Crsf::encodeMspData(frame, origin, version, _seq++, !iter, beg, end);
    send(frame, s);
    iter++;
  } while (beg != end && iter < iterMax);

  return iter;
}

void TelemetryCRSF::send(const Rc::CrsfMessage& msg, Stream::ReadWritable& s) const
{
  s.write((uint8_t*)&msg, msg.size + 2);
}

int16_t TelemetryCRSF::toAngle(float angle) const
{
  if (angle < -Utils::pi()) angle += Utils::twoPi();
  if (angle > Utils::pi()) angle -= Utils::twoPi();
  return lrintf(angle * 10000);
}

void TelemetryCRSF::attitude(Rc::CrsfMessage& msg) const
{
  msg.prepare(Rc::CRSF_FRAMETYPE_ATTITUDE);

  const int16_t roll = toAngle(_model.state.attitude.euler.x);
  const int16_t pitch = toAngle(_model.state.attitude.euler.y);
  const int16_t yaw = toAngle(_model.state.attitude.euler.z);

  msg.writeU16(Utils::toBigEndian16(static_cast<uint16_t>(pitch)));
  msg.writeU16(Utils::toBigEndian16(static_cast<uint16_t>(roll)));
  msg.writeU16(Utils::toBigEndian16(static_cast<uint16_t>(yaw)));

  msg.finalize();
}

void TelemetryCRSF::battery(Rc::CrsfMessage& msg) const
{
  msg.prepare(Rc::CRSF_FRAMETYPE_BATTERY_SENSOR);

  const auto& battery = _model.state.battery;

  const uint16_t voltage =
      static_cast<uint16_t>(lrintf(std::clamp(battery.voltage, 0.0f, 3200.0f) * 10.0f));

  const uint16_t current =
      static_cast<uint16_t>(lrintf(std::clamp(battery.current, 0.0f, 3200.0f) * 10.0f));

  const uint8_t remaining =
      static_cast<uint8_t>(lrintf(std::clamp(battery.percentage, 0.0f, 100.0f)));

  constexpr uint32_t consumedMah = 0;

  msg.writeU16(Utils::toBigEndian16(voltage));
  msg.writeU16(Utils::toBigEndian16(current));

  msg.writeU8(consumedMah >> 16);
  msg.writeU8(consumedMah >> 8);
  msg.writeU8(consumedMah);
  msg.writeU8(remaining);

  msg.finalize();
}

void TelemetryCRSF::flightMode(Rc::CrsfMessage& msg) const
{
  msg.prepare(Rc::CRSF_FRAMETYPE_FLIGHT_MODE);

  if (_model.armingDisabled()) msg.writeString("!DIS");
  if (_model.isModeActive(MODE_FAILSAFE)) msg.writeString("!FS,");
  if (_model.isModeActive(MODE_ARMED)) msg.writeString("ARM,");
  if (_model.isModeActive(MODE_AIRMODE)) msg.writeString("AIR,");
  if (_model.isModeActive(MODE_ANGLE)) msg.writeString("STAB,");
  msg.writeU8(0);

  msg.finalize();
}

void TelemetryCRSF::gps(Rc::CrsfMessage& msg) const
{
  msg.prepare(Rc::CRSF_FRAMETYPE_GPS);

  const auto& gps = _model.state.gps;

  msg.writeU32(Utils::toBigEndian32(static_cast<uint32_t>(gps.location.raw.lat)));
  msg.writeU32(Utils::toBigEndian32(static_cast<uint32_t>(gps.location.raw.lon)));

  const int32_t speedMmS = std::clamp<int32_t>(gps.velocity.raw.groundSpeed, 0, 1820416);
  const uint16_t speed = static_cast<uint16_t>((speedMmS * 36 + 500) / 1000);

  int32_t heading = gps.velocity.raw.heading % 36000000;

  if (heading < 0)
  {
    heading += 36000000;
  }

  const uint16_t course = static_cast<uint16_t>(((heading + 500) / 1000) % 36000);

  const int32_t heightMm = std::clamp<int32_t>(gps.location.raw.height, -1000000, 64535000);
  const int32_t altitudeM = heightMm >= 0 ? (heightMm + 500) / 1000 : (heightMm - 500) / 1000;
  const uint16_t altitude = static_cast<uint16_t>(altitudeM + 1000);

  msg.writeU16(Utils::toBigEndian16(speed));
  msg.writeU16(Utils::toBigEndian16(course));
  msg.writeU16(Utils::toBigEndian16(altitude));
  msg.writeU8(gps.numSats);

  msg.finalize();
}
GpsSnapshotStatus TelemetryCRSF::gpsSnapshotStatus(
    uint32_t now) const
{
  const auto& gps = _model.state.gps;

  if (!_model.isFeatureActive(FEATURE_GPS))
  {
    return GpsSnapshotStatus::DISABLED;
  }

  if (!gps.present)
  {
    return GpsSnapshotStatus::NO_RECEIVER;
  }

  if (!gps.diagnosticSampleSeen)
  {
    return GpsSnapshotStatus::NO_SAMPLE;
  }

  if (!gps.diagnosticFresh(now))
  {
    return GpsSnapshotStatus::STALE;
  }

  if (gps.diagnosticOutOfOrder)
  {
    return GpsSnapshotStatus::OUT_OF_ORDER;
  }

  if (gps.diagnosticRepeated)
  {
    return GpsSnapshotStatus::REPEATED;
  }

  if (!gps.fix || gps.fixType != 3)
  {
    return GpsSnapshotStatus::NO_FIX;
  }

  if (!gps.diagnosticCoordinatesValid())
  {
    return GpsSnapshotStatus::INVALID_COORDINATES;
  }

  if (!_model.gpsDiagnosticReady(now))
  {
    return GpsSnapshotStatus::NO_SAMPLE;
  }

  return GpsSnapshotStatus::VALID;
}

void TelemetryCRSF::gpsSnapshot(
    Rc::CrsfMessage& msg,
    uint32_t now) const
{
  constexpr uint8_t VERSION = 1;

  const auto& gps = _model.state.gps;
  const auto status = gpsSnapshotStatus(now);

  msg.prepare(
      Rc::CRSF_FRAMETYPE_ESPFC_GPS_SNAPSHOT);

  msg.writeU8(Rc::CRSF_ADDRESS_CRSF_RECEIVER);
  msg.writeU8(Rc::CRSF_ADDRESS_FLIGHT_CONTROLLER);
  msg.writeU8(VERSION);
  msg.writeU8(static_cast<uint8_t>(status));

  if (status != GpsSnapshotStatus::VALID)
  {
    msg.finalize();
    return;
  }

  const uint32_t ageUs =
      uint32_t(now - gps.lastMsgTs);

  const uint16_t ageMs =
      static_cast<uint16_t>(ageUs / 1000u);

  msg.writeU32(
      Utils::toBigEndian32(gps.time));

  msg.writeU16(
      Utils::toBigEndian16(ageMs));

  Rc::CrsfMessage standard{};

  this->gps(standard);

  constexpr size_t GPS_PAYLOAD_SIZE = 15u;

  msg.write(
      standard.payload,
      GPS_PAYLOAD_SIZE);

  msg.finalize();
}

void TelemetryCRSF::vario(Rc::CrsfMessage& msg) const
{
  msg.prepare(Rc::CRSF_FRAMETYPE_BARO_ALTITUDE);

  const float altitude = std::clamp(_model.state.baro.altitudeGround, -1000.0f, 32766.0f);
  const int32_t altitudeDm = lrintf(altitude * 10.0f);

  uint16_t packedAltitude;

  if (altitudeDm < 22768)
  {
    packedAltitude = static_cast<uint16_t>(altitudeDm + 10000);
  }
  else
  {
    packedAltitude = static_cast<uint16_t>(0x8000u | ((altitudeDm + 5) / 10));
  }

  const float speed = _model.state.baro.vario;
  const float magnitude = std::min(std::fabs(speed), 26.0f);
  const int32_t encoded = std::clamp<int32_t>(lrintf(std::log1p(magnitude) / 0.026f), 0, 127);
  const int8_t packedSpeed = static_cast<int8_t>(speed < 0.0f ? -encoded : encoded);

  msg.writeU16(Utils::toBigEndian16(packedAltitude));
  msg.writeU8(static_cast<uint8_t>(packedSpeed));

  msg.finalize();
}

void TelemetryCRSF::heartbeat(Rc::CrsfMessage& msg) const
{
  msg.prepare(Rc::CRSF_FRAMETYPE_HEARTBEAT);

  msg.writeU16(Utils::toBigEndian16(Rc::CRSF_ADDRESS_FLIGHT_CONTROLLER));

  msg.finalize();
}

} // namespace Telemetry

} // namespace Espfc
