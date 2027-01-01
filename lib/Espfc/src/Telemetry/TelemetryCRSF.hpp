#pragma once

#include "Model.hpp"
#include "Rc/Crsf.hpp"
#include "Stream/ReadWritable.hpp"

namespace Espfc {

namespace Telemetry {

enum TelemetryState
{
  CRSF_TELEMETRY_STATE_ATTI,
  CRSF_TELEMETRY_STATE_BAT,
  CRSF_TELEMETRY_STATE_FM,
  CRSF_TELEMETRY_STATE_GPS,
  CRSF_TELEMETRY_STATE_BARO,
  CRSF_TELEMETRY_STATE_HB,
  CRSF_TELEMETRY_STATE_GPS_SNAPSHOT,
};

enum class GpsSnapshotStatus : uint8_t
{
  DISABLED = 0,
  NO_RECEIVER = 1,
  NO_SAMPLE = 2,
  STALE = 3,
  REPEATED = 4,
  OUT_OF_ORDER = 5,
  NO_FIX = 6,
  INVALID_COORDINATES = 7,
  VALID = 8
};

class TelemetryCRSF
{
public:
  TelemetryCRSF(Model& model, bool gpsSnapshotEnabled = false):
      _model(model),
      _gpsSnapshotEnabled(gpsSnapshotEnabled)
  {}

  int begin();
  int process(Stream::ReadWritable& s) const;
  int sendMsp(
      Stream::ReadWritable& s,
      Connect::MspResponse resp,
      uint8_t origin);

  void send(
      const Rc::CrsfMessage& msg,
      Stream::ReadWritable& s) const;

  int16_t toAngle(float angle) const;

  void attitude(Rc::CrsfMessage& msg) const;
  void battery(Rc::CrsfMessage& msg) const;
  void flightMode(Rc::CrsfMessage& msg) const;
  void gps(Rc::CrsfMessage& msg) const;
  void vario(Rc::CrsfMessage& msg) const;
  void heartbeat(Rc::CrsfMessage& msg) const;

  GpsSnapshotStatus gpsSnapshotStatus(
      uint32_t now) const;

  void gpsSnapshot(
      Rc::CrsfMessage& msg,
      uint32_t now) const;

private:
  Model& _model;
  const bool _gpsSnapshotEnabled;

  mutable TelemetryState _current =
      CRSF_TELEMETRY_STATE_ATTI;

  uint8_t _buff[256] = {0};
  uint8_t _seq = 0;
};

} // namespace Telemetry

} // namespace Espfc
