#include "Control/PositionRoute.hpp"
#include "Control/PositionHold.hpp"
#include <limits>
#include "Utils/HorizontalEstimator.hpp"
#include "Control/Actuator.hpp"
// test/test_gps/test_gps.cpp
// Tests for GPS math, UBX/NMEA parsers and GpsSensor message handlers

#include "MockSerialStream.hpp"
#include "Sensor/GpsSensor.hpp"
#include "Telemetry/TelemetryCRSF.hpp"
#include <ArduinoFake.h>
#include <Gps.hpp>
#include <GpsParser.hpp>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <unity.h>

using namespace fakeit;

static constexpr float toRad(float deg)
{
  return deg * (float)M_PI / 180.0f;
}

// ---------------------------------------------------------------------------

void test_distance_north()
{
  // 0.1 degree north from equator ≈ 11130 m (within uint16_t range)
  const auto [distance, bearing] = Gps::calculateDistanceAndBearing(0, 0, 1000000, 0);
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 11130.0f, distance);
}

void test_distance_zero_at_same_position()
{
  const auto [distance, bearing] = Gps::calculateDistanceAndBearing(377490000, -1224194000, 377490000, -1224194000);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, distance);
}

void test_bearing_north()
{
  const auto [distance, bearing] = Gps::calculateDistanceAndBearing(0, 0, 10000000, 0);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, bearing);
}

void test_bearing_east()
{
  const auto [distance, bearing] = Gps::calculateDistanceAndBearing(0, 0, 0, 10000000);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, toRad(90.0f), bearing);
}

void test_bearing_south()
{
  const auto [distance, bearing] = Gps::calculateDistanceAndBearing(0, 0, -10000000, 0);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, toRad(180.0f), bearing);
}

void test_bearing_west()
{
  const auto [distance, bearing] = Gps::calculateDistanceAndBearing(0, 0, 0, -10000000);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, toRad(270.0f), bearing);
}

void test_bearing_northeast()
{
  const auto [distance, bearing] = Gps::calculateDistanceAndBearing(0, 0, 10000000, 10000000);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, toRad(45.0f), bearing);
}

void test_bearing_wraps_360()
{
  // West is 270°, not -90°
  const auto [distance, bearing] = Gps::calculateDistanceAndBearing(0, 0, 0, -5000000);
  TEST_ASSERT_TRUE(bearing >= 0.0f && bearing <= 2.0f * M_PI);
}

// Date line crossing tests
void test_date_line_crossing_east_to_west()
{
  // Home at 179° East, current at -179° (179° West)
  // Actual shortest distance: ~2° (2° * 111300m/deg ≈ 222600m)
  // Without date line handling, would calculate 358° (40067000m) - WRONG!
  const int32_t homeLon = 1790000000; // 179° * 1e7
  const int32_t curLon = -1790000000; // -179° * 1e7
  const auto [distance, bearing] = Gps::calculateDistanceAndBearing(0, homeLon, 0, curLon);

  // Distance should be ~2° (222600m) not 358° (40000000m+)
  TEST_ASSERT_FLOAT_WITHIN(100.0f, 222600.0f, distance);
}

void test_date_line_crossing_west_to_east()
{
  // Home at -179° (179° West), current at 179° East
  // Actual shortest distance: ~2°
  const int32_t homeLon = -1790000000; // -179° * 1e7
  const int32_t curLon = 1790000000;   // 179° * 1e7
  const auto [distance, bearing] = Gps::calculateDistanceAndBearing(0, homeLon, 0, curLon);

  TEST_ASSERT_FLOAT_WITHIN(100.0f, 222600.0f, distance);
}

void test_date_line_crossing_bearing()
{
  // Home at -179° West, current at 179° East
  // Shortest path: 2° west (across date line from 179°W → 179°E going west/backward)
  // Bearing should be ~270° (west)
  const int32_t homeLon = -1790000000;
  const int32_t curLon = 1790000000;
  const auto [distance, bearing] = Gps::calculateDistanceAndBearing(0, homeLon, 0, curLon);

  TEST_ASSERT_FLOAT_WITHIN(0.01f, toRad(270.0f), bearing);
}

// ---------------------------------------------------------------------------
// UBX parser

static void ubxFeed(Gps::UbxParser& parser, Gps::UbxMessage& m, const uint8_t* data, size_t len)
{
  for (size_t i = 0; i < len; i++)
  {
    parser.parse(data[i], m);
  }
}

static size_t ubxBuildFrame(uint8_t* out, uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len)
{
  size_t n = 0;
  out[n++] = Gps::UBX_SYNC0;
  out[n++] = Gps::UBX_SYNC1;
  out[n++] = cls;
  out[n++] = id;
  out[n++] = len & 0xff;
  out[n++] = len >> 8;
  for (uint16_t i = 0; i < len; i++)
  {
    out[n++] = payload[i];
  }
  const uint16_t crc = Gps::ubxChecksum(0, out + 2, n - 2);
  out[n++] = crc & 0xff;
  out[n++] = crc >> 8;
  return n;
}

void test_ubx_parse_ack_ack()
{
  // ACK-ACK for CFG-PRT
  const uint8_t frame[] = {0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x00, 0x0E, 0x37};
  Gps::UbxParser parser;
  Gps::UbxMessage m;

  ubxFeed(parser, m, frame, sizeof(frame));

  TEST_ASSERT_TRUE(m.isReady());
  TEST_ASSERT_TRUE(m.isAck());
  TEST_ASSERT_EQUAL_UINT16(Gps::UBX_ACK_ACK, m.msgId);
  TEST_ASSERT_EQUAL_UINT16(2, m.length);
  TEST_ASSERT_EQUAL_UINT16(2, m.written);
  TEST_ASSERT_EQUAL_HEX8(0x06, m.payload[0]);
  TEST_ASSERT_EQUAL_HEX8(0x00, m.payload[1]);
  TEST_ASSERT_EQUAL_HEX16(0x370E, m.crc);
}

void test_ubx_parse_states()
{
  const uint8_t frame[] = {0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x00, 0x0E, 0x37};
  const Gps::UbxState expected[] = {
      Gps::UBX_STATE_SYNC,    Gps::UBX_STATE_CLASS,   Gps::UBX_STATE_ID,   Gps::UBX_STATE_LEN0, Gps::UBX_STATE_LEN1,
      Gps::UBX_STATE_PAYLOAD, Gps::UBX_STATE_PAYLOAD, Gps::UBX_STATE_CRC0, Gps::UBX_STATE_CRC1, Gps::UBX_STATE_READY,
  };
  Gps::UbxParser parser;
  Gps::UbxMessage m;

  for (size_t i = 0; i < sizeof(frame); i++)
  {
    parser.parse(frame[i], m);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(expected[i], m.status, "state mismatch");
  }
}

void test_ubx_parse_empty_payload()
{
  uint8_t frame[16];
  const size_t len = ubxBuildFrame(frame, Gps::UBX_MON, 0x04, nullptr, 0);
  Gps::UbxParser parser;
  Gps::UbxMessage m;

  ubxFeed(parser, m, frame, len);

  TEST_ASSERT_TRUE(m.isReady());
  TEST_ASSERT_TRUE(m.isResponse(Gps::UBX_MON_VER));
  TEST_ASSERT_EQUAL_UINT16(0, m.length);
}

void test_ubx_parse_skip_garbage_before_sync()
{
  const uint8_t garbage[] = {0x00, 0xFF, 0x62, '$', 0xB5, 0x00};
  const uint8_t frame[] = {0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x00, 0x0E, 0x37};
  Gps::UbxParser parser;
  Gps::UbxMessage m;

  ubxFeed(parser, m, garbage, sizeof(garbage));
  TEST_ASSERT_TRUE(m.isIdle());

  ubxFeed(parser, m, frame, sizeof(frame));
  TEST_ASSERT_TRUE(m.isReady());
  TEST_ASSERT_TRUE(m.isAck());
}

void test_ubx_parse_bad_sync1()
{
  Gps::UbxParser parser;
  Gps::UbxMessage m;

  parser.parse(Gps::UBX_SYNC0, m);
  TEST_ASSERT_EQUAL_UINT8(Gps::UBX_STATE_SYNC, m.status);
  parser.parse(0x00, m);
  TEST_ASSERT_TRUE(m.isIdle());
}

void test_ubx_parse_bad_checksum()
{
  const uint8_t frame[] = {0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x00, 0x0E, 0x38};
  Gps::UbxParser parser;
  Gps::UbxMessage m;

  ubxFeed(parser, m, frame, sizeof(frame));

  TEST_ASSERT_FALSE(m.isReady());
  TEST_ASSERT_TRUE(m.isIdle());
}

void test_ubx_parse_length_too_big()
{
  const uint8_t header[] = {0xB5, 0x62, 0x01, 0x07, 0x01, 0x02};
  Gps::UbxParser parser;
  Gps::UbxMessage m;

  ubxFeed(parser, m, header, sizeof(header));

  TEST_ASSERT_TRUE(m.isIdle());
}

void test_ubx_parse_max_payload()
{
  static uint8_t payload[512];
  static uint8_t frame[512 + 8];
  for (size_t i = 0; i < sizeof(payload); i++) payload[i] = i & 0xff;
  const size_t len = ubxBuildFrame(frame, Gps::UBX_NAV, 0x35, payload, sizeof(payload));
  Gps::UbxParser parser;
  Gps::UbxMessage m;

  ubxFeed(parser, m, frame, len);

  TEST_ASSERT_TRUE(m.isReady());
  TEST_ASSERT_EQUAL_UINT16(512, m.written);
  TEST_ASSERT_EQUAL_HEX8(payload[511], m.payload[511]);
}

void test_ubx_parse_recover_after_bad_checksum()
{
  const uint8_t bad[] = {0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x00, 0x0E, 0x38};
  const uint8_t good[] = {0xB5, 0x62, 0x05, 0x00, 0x02, 0x00, 0x06, 0x01, 0x0E, 0x33};
  Gps::UbxParser parser;
  Gps::UbxMessage m;

  ubxFeed(parser, m, bad, sizeof(bad));
  TEST_ASSERT_TRUE(m.isIdle());

  ubxFeed(parser, m, good, sizeof(good));
  TEST_ASSERT_TRUE(m.isReady());
  TEST_ASSERT_TRUE(m.isNak());
  TEST_ASSERT_EQUAL_UINT16(2, m.written);
  TEST_ASSERT_EQUAL_HEX8(0x06, m.payload[0]);
  TEST_ASSERT_EQUAL_HEX8(0x01, m.payload[1]);
}

void test_ubx_parse_consecutive_frames()
{
  const uint8_t payload[] = {0x01, 0x02, 0x03, 0x04, 0x05};
  uint8_t frame[32];
  const size_t len = ubxBuildFrame(frame, Gps::UBX_NAV, 0x07, payload, sizeof(payload));
  Gps::UbxParser parser;
  Gps::UbxMessage m;

  ubxFeed(parser, m, frame, len);
  TEST_ASSERT_TRUE(m.isReady());
  TEST_ASSERT_EQUAL_UINT16(Gps::UBX_NAV_PVT, m.msgId);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(payload, m.payload, sizeof(payload));

  // without explicit message reset, as after checksum failure
  ubxFeed(parser, m, frame, len);
  TEST_ASSERT_TRUE(m.isReady());
  TEST_ASSERT_EQUAL_UINT16(sizeof(payload), m.written);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(payload, m.payload, sizeof(payload));
}

// ---------------------------------------------------------------------------
// NMEA parser

static void nmeaFeed(Gps::NmeaParser& parser, Gps::NmeaMessage& m, const char* data)
{
  while (*data)
  {
    parser.parse((uint8_t)*data++, m);
  }
}

void test_nmea_parse_sentence()
{
  Gps::NmeaParser parser;
  Gps::NmeaMessage m;

  nmeaFeed(parser, m, "$GNTXT,01,01,01,PF=3E8*59\r\n");

  TEST_ASSERT_TRUE(m.isReady());
  TEST_ASSERT_EQUAL_STRING("GNTXT,01,01,01,PF=3E8*59", m.payload);
  TEST_ASSERT_EQUAL(24, m.length);
}

void test_nmea_parse_states()
{
  Gps::NmeaParser parser;
  Gps::NmeaMessage m;

  parser.parse('x', m);
  TEST_ASSERT_TRUE(m.isIdle());
  parser.parse('$', m);
  TEST_ASSERT_EQUAL_UINT8(Gps::NMEA_STATE_PAYLOAD, m.status);
  parser.parse('A', m);
  TEST_ASSERT_EQUAL_UINT8(Gps::NMEA_STATE_PAYLOAD, m.status);
  parser.parse('\r', m);
  TEST_ASSERT_EQUAL_UINT8(Gps::NMEA_STATE_END, m.status);
  parser.parse('\n', m);
  TEST_ASSERT_TRUE(m.isReady());
  TEST_ASSERT_EQUAL_STRING("A", m.payload);
}

void test_nmea_parse_skip_garbage_before_start()
{
  Gps::NmeaParser parser;
  Gps::NmeaMessage m;

  nmeaFeed(parser, m, "garbage\r\n");
  TEST_ASSERT_TRUE(m.isIdle());
  TEST_ASSERT_EQUAL(0, m.length);

  nmeaFeed(parser, m, "$GPGGA\r\n");
  TEST_ASSERT_TRUE(m.isReady());
  TEST_ASSERT_EQUAL_STRING("GPGGA", m.payload);
}

void test_nmea_parse_lf_only_resets_payload()
{
  Gps::NmeaParser parser;
  Gps::NmeaMessage m;

  nmeaFeed(parser, m, "$GPGSV,1\n");
  TEST_ASSERT_TRUE(m.isIdle());

  nmeaFeed(parser, m, "$GNTXT\r\n");
  TEST_ASSERT_TRUE(m.isReady());
  TEST_ASSERT_EQUAL_STRING("GNTXT", m.payload);
  TEST_ASSERT_EQUAL(5, m.length);
}

void test_nmea_parse_consecutive_sentences()
{
  Gps::NmeaParser parser;
  Gps::NmeaMessage m;

  nmeaFeed(parser, m, "$GPGGA,123\r\n");
  TEST_ASSERT_TRUE(m.isReady());
  TEST_ASSERT_EQUAL_STRING("GPGGA,123", m.payload);

  nmeaFeed(parser, m, "$GPRMC\r\n");
  TEST_ASSERT_TRUE(m.isReady());
  TEST_ASSERT_EQUAL_STRING("GPRMC", m.payload);
}

void test_nmea_parse_payload_overflow()
{
  Gps::NmeaParser parser;
  Gps::NmeaMessage m;

  parser.parse('$', m);
  for (size_t i = 0; i < 600; i++)
  {
    parser.parse('A', m);
  }
  TEST_ASSERT_EQUAL(511, m.length);
  TEST_ASSERT_EQUAL_CHAR('\0', m.payload[511]);

  nmeaFeed(parser, m, "\r\n");
  TEST_ASSERT_TRUE(m.isReady());
}

// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// GpsSensor message handlers, driven through update()

class GpsSensorFixture
{
public:
  GpsSensorFixture(): sensor(model)
  {
    When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
    model.config.featureMask |= Espfc::FEATURE_GPS;
    setMicros();
    sensor.begin(&port, 115200);
    const uint8_t ack[] = {0x06, 0x01};
    feed(Gps::UBX_ACK_ACK, ack, sizeof(ack)); // first message: detect baud -> request version -> wait
  }

  void feed(uint16_t msgId, const uint8_t* payload, uint16_t len)
  {
    uint8_t frame[Gps::UbxMessage::PAYLOAD_SIZE + 8];
    const size_t n = ubxBuildFrame(frame, msgId & 0xff, msgId >> 8, payload, len);
    port.rx.insert(port.rx.end(), frame, frame + n);
    setMicros();
    sensor.update();
  }

  Espfc::Model model;
  MockSerialStream port;
  Espfc::Sensor::GpsSensor sensor;

private:
  void setMicros()
  {
    now += 100000;
    When(Method(ArduinoFake(), micros)).AlwaysReturn(now);
  }

  uint32_t now = 0;
};

static size_t navSatPayload(uint8_t* out, uint8_t numSvs, uint8_t records)
{
  std::memset(out, 0, 8 + 12 * records);
  out[5] = numSvs;
  for (uint8_t i = 0; i < records; i++)
  {
    uint8_t* sv = out + 8 + 12 * i;
    sv[0] = 1;      // gnssId
    sv[1] = 10 + i; // svId
    sv[2] = 30 + i; // cno
  }
  return 8 + 12 * records;
}

void test_gps_sensor_nav_sat_complete()
{
  GpsSensorFixture f;
  uint8_t payload[8 + 12 * 3];
  const size_t len = navSatPayload(payload, 3, 3);
  f.feed(Gps::UBX_NAV_SAT, payload, len);

  TEST_ASSERT_EQUAL_UINT8(3, f.model.state.gps.numCh);
  TEST_ASSERT_EQUAL_UINT8(10, f.model.state.gps.svinfo[0].id);
  TEST_ASSERT_EQUAL_UINT8(12, f.model.state.gps.svinfo[2].id);
  TEST_ASSERT_EQUAL_UINT8(32, f.model.state.gps.svinfo[2].cno);
  TEST_ASSERT_EQUAL_UINT8(0, f.model.state.gps.svinfo[3].id);
}

void test_gps_sensor_nav_sat_fewer_records_than_num_svs()
{
  GpsSensorFixture f;
  uint8_t payload[8 + 12 * 2];
  const size_t len = navSatPayload(payload, 5, 2);
  f.feed(Gps::UBX_NAV_SAT, payload, len);

  TEST_ASSERT_EQUAL_UINT8(2, f.model.state.gps.numCh);
  TEST_ASSERT_EQUAL_UINT8(11, f.model.state.gps.svinfo[1].id);
  TEST_ASSERT_EQUAL_UINT8(0, f.model.state.gps.svinfo[2].id);
  TEST_ASSERT_EQUAL_UINT8(0, f.model.state.gps.svinfo[4].id);
}

void test_gps_sensor_nav_sat_clamped_to_sat_max()
{
  GpsSensorFixture f;
  uint8_t payload[8 + 12 * 40];
  const size_t len = navSatPayload(payload, 40, 40);
  f.feed(Gps::UBX_NAV_SAT, payload, len);

  TEST_ASSERT_EQUAL_UINT8(Espfc::SAT_MAX, f.model.state.gps.numCh);
  TEST_ASSERT_EQUAL_UINT8(10 + Espfc::SAT_MAX - 1, f.model.state.gps.svinfo[Espfc::SAT_MAX - 1].id);
}

void test_gps_sensor_nav_sat_short_header_ignored()
{
  GpsSensorFixture f;
  f.model.state.gps.numCh = 7;
  const uint8_t payload[4] = {0, 0, 0, 0};
  f.feed(Gps::UBX_NAV_SAT, payload, sizeof(payload));

  TEST_ASSERT_EQUAL_UINT8(7, f.model.state.gps.numCh);
}

static size_t cfgValGetPayload(uint8_t* out, size_t keyOffset, uint32_t key, size_t len)
{
  std::memset(out, 0, len);
  out[0] = 1; // version
  out[1] = 0; // layer
  std::memcpy(out + keyOffset, &key, sizeof(key));
  return len;
}

void test_gps_sensor_cfg_val_get_reads_key_after_header()
{
  GpsSensorFixture f;
  uint8_t payload[9];
  const size_t len = cfgValGetPayload(payload, sizeof(Gps::UbxCfgValsetHeader), Gps::CFG_SIGNAL_GPS_L5, sizeof(payload));
  f.feed(Gps::UBX_CFG_VALGET, payload, len);

  TEST_ASSERT_TRUE(f.model.state.gps.support.gpsL5);
}

void test_gps_sensor_cfg_val_get_other_key_is_ignored()
{
  GpsSensorFixture f;
  uint8_t payload[9];
  const size_t len = cfgValGetPayload(payload, sizeof(Gps::UbxCfgValsetHeader), Gps::CFG_SIGNAL_GPS_ENA, sizeof(payload));
  f.feed(Gps::UBX_CFG_VALGET, payload, len);

  TEST_ASSERT_FALSE(f.model.state.gps.support.gpsL5);
}

void test_gps_sensor_cfg_val_get_key_at_wrong_offset_is_ignored()
{
  GpsSensorFixture f;
  uint8_t payload[24];
  // 16 bytes = sizeof(header) * sizeof(uint32_t), the offset used by the old pointer arithmetic
  const size_t len = cfgValGetPayload(payload, 16, Gps::CFG_SIGNAL_GPS_L5, sizeof(payload));
  f.feed(Gps::UBX_CFG_VALGET, payload, len);

  TEST_ASSERT_FALSE(f.model.state.gps.support.gpsL5);
}

void test_gps_sensor_cfg_val_get_short_payload_is_ignored()
{
  GpsSensorFixture f;
  uint8_t payload[6];
  const size_t len = cfgValGetPayload(payload, 0, 0, sizeof(payload));
  f.feed(Gps::UBX_CFG_VALGET, payload, len);

  TEST_ASSERT_FALSE(f.model.state.gps.support.gpsL5);
}

void test_gps_sensor_nav_pvt_complete()
{
  GpsSensorFixture f;
  Gps::UbxNavPvt92 pvt{};
  pvt.fixType = 3;
  pvt.flags.gnssFixOk = 1;
  pvt.numSV = 9;
  uint8_t payload[sizeof(pvt)];
  std::memcpy(payload, &pvt, sizeof(pvt));
  f.feed(Gps::UBX_NAV_PVT, payload, sizeof(payload));

  TEST_ASSERT_TRUE(f.model.state.gps.fix);
  TEST_ASSERT_EQUAL_UINT8(9, f.model.state.gps.numSats);
}

void test_gps_sensor_nav_pvt_short_payload_is_ignored()
{
  GpsSensorFixture f;
  Gps::UbxNavPvt92 pvt{};
  pvt.fixType = 3;
  pvt.flags.gnssFixOk = 1;
  pvt.numSV = 9;
  uint8_t payload[sizeof(pvt)];
  std::memcpy(payload, &pvt, sizeof(pvt));
  f.feed(Gps::UBX_NAV_PVT, payload, sizeof(pvt) - 1);

  TEST_ASSERT_FALSE(f.model.state.gps.fix);
  TEST_ASSERT_EQUAL_UINT8(0, f.model.state.gps.numSats);
}

void test_gps_sensor_mon_ver_detects_hardware()
{
  GpsSensorFixture f;
  uint8_t payload[40] = {};
  std::memcpy(payload + 30, "00080000", 8);
  f.feed(Gps::UBX_MON_VER, payload, sizeof(payload));

  TEST_ASSERT_EQUAL_INT(Espfc::GPS_M8, f.model.state.gps.support.version);
}

void test_gps_sensor_mon_ver_short_payload_is_ignored()
{
  GpsSensorFixture f;
  uint8_t payload[20] = {};
  f.feed(Gps::UBX_MON_VER, payload, sizeof(payload));

  TEST_ASSERT_EQUAL_INT(Espfc::GPS_UNKNOWN, f.model.state.gps.support.version);
}

void test_group13_gps_diagnostic_age()
{
  Espfc::GpsState gps{};

  TEST_ASSERT_FALSE(gps.diagnosticValid(0u));

  gps.present = true;
  gps.fix = true;
  gps.fixType = 3;
  gps.diagnosticSampleSeen = true;
  gps.lastMsgTs = 0u;

  TEST_ASSERT_TRUE(gps.diagnosticValid(0u));
  TEST_ASSERT_TRUE(gps.diagnosticValid(1999999u));
  TEST_ASSERT_FALSE(gps.diagnosticValid(2000000u));

  gps.lastMsgTs = 0xfffffff0u;

  TEST_ASSERT_TRUE(gps.diagnosticValid(0x00000010u));

  gps.diagnosticExpired = true;

  TEST_ASSERT_FALSE(gps.diagnosticValid(0x00000010u));
}

void test_group13_gps_diagnostic_coordinates()
{
  Espfc::GpsState gps{};

  gps.present = true;
  gps.fix = true;
  gps.fixType = 3;
  gps.diagnosticSampleSeen = true;

  TEST_ASSERT_TRUE(gps.diagnosticValid(0u));

  gps.location.raw.lat = 900000001;
  TEST_ASSERT_FALSE(gps.diagnosticValid(0u));

  gps.location.raw.lat = -900000000;
  gps.location.raw.lon = 1800000000;
  TEST_ASSERT_TRUE(gps.diagnosticValid(0u));

  gps.location.raw.lon = -1800000001;
  TEST_ASSERT_FALSE(gps.diagnosticValid(0u));

  gps.location.raw.lon = 0;
  gps.diagnosticInvalidLlh = true;
  TEST_ASSERT_FALSE(gps.diagnosticValid(0u));

  gps.diagnosticInvalidLlh = false;
  gps.fixType = 5;
  TEST_ASSERT_FALSE(gps.diagnosticValid(0u));
}

void test_group13_gps_repeated_measurement()
{
  GpsSensorFixture f;
  Gps::UbxNavPvt92 pvt{};

  pvt.fixType = 3;
  pvt.flags.gnssFixOk = 1;
  pvt.numSV = 9;
  pvt.iTow = 1000;

  uint8_t payload[sizeof(pvt)];

  std::memcpy(payload, &pvt, sizeof(pvt));
  f.feed(Gps::UBX_NAV_PVT, payload, sizeof(payload));

  TEST_ASSERT_TRUE(f.model.state.gps.diagnosticSampleSeen);
  TEST_ASSERT_FALSE(f.model.state.gps.diagnosticRepeated);
  TEST_ASSERT_EQUAL_UINT32(0u, f.model.state.gps.interval);

  f.feed(Gps::UBX_NAV_PVT, payload, sizeof(payload));

  TEST_ASSERT_TRUE(f.model.state.gps.diagnosticRepeated);

  pvt.iTow = 1200;
  pvt.flags3.invalidLlh = 1;

  std::memcpy(payload, &pvt, sizeof(pvt));
  f.feed(Gps::UBX_NAV_PVT, payload, sizeof(payload));

  TEST_ASSERT_FALSE(f.model.state.gps.diagnosticRepeated);
  TEST_ASSERT_TRUE(f.model.state.gps.diagnosticInvalidLlh);
}

void test_group13_gps_feature_disabled()
{
  GpsSensorFixture f;
  auto& gps = f.model.state.gps;

  gps.present = true;
  gps.fix = true;
  gps.fixType = 3;
  gps.diagnosticSampleSeen = true;

  TEST_ASSERT_TRUE(f.model.gpsDiagnosticReady(0u));

  f.model.config.featureMask &= ~Espfc::FEATURE_GPS;

  TEST_ASSERT_FALSE(f.model.gpsDiagnosticReady(0u));
}

void test_group13_gps_diagnostic_reset()
{
  Espfc::GpsState gps{};

  gps.diagnosticSampleSeen = true;
  gps.diagnosticRepeated = true;
  gps.diagnosticInvalidLlh = true;
  gps.diagnosticExpired = true;
  gps.diagnosticUtcValid = true;

  gps.resetDiagnostics();

  TEST_ASSERT_FALSE(gps.diagnosticSampleSeen);
  TEST_ASSERT_FALSE(gps.diagnosticRepeated);
  TEST_ASSERT_FALSE(gps.diagnosticInvalidLlh);
  TEST_ASSERT_FALSE(gps.diagnosticExpired);
  TEST_ASSERT_FALSE(gps.diagnosticUtcValid);
}

void test_group13_m8_protocol_reporting()
{
  GpsSensorFixture f;

  uint8_t payload[70] = {};

  std::memcpy(payload + 30, "00080000", 8);
  std::memcpy(payload + 40, "PROTVER=18.00", 13);

  f.feed(Gps::UBX_MON_VER, payload, sizeof(payload));

  TEST_ASSERT_EQUAL_INT(
      Espfc::GPS_M8,
      f.model.state.gps.support.version);

  TEST_ASSERT_EQUAL_UINT8(
      18,
      f.model.state.gps.support.protVerMajor);
}
static Gps::UbxNavPvt92 group13bGoodPvt()
{
  Gps::UbxNavPvt92 pvt{};

  pvt.iTow = 1000u;

  pvt.fixType = 3;
  pvt.flags.gnssFixOk = 1;

  pvt.numSV = 12;

  pvt.lat = 285000000;
  pvt.lon = 772000000;
  pvt.hSML = 150000;

  pvt.hAcc = 1500u;
  pvt.vAcc = 2500u;
  pvt.sAcc = 200u;

  pvt.velN = 0;
  pvt.velE = 0;
  pvt.velD = 0;
  pvt.gSpeed = 0;

  return pvt;
}

static void group13bFeed(
    GpsSensorFixture& fixture,
    const Gps::UbxNavPvt92& pvt)
{
  uint8_t payload[sizeof(pvt)];

  std::memcpy(payload, &pvt, sizeof(pvt));

  // The existing fixture feeds NAV-PVT while the
  // receiver configuration state machine is waiting.
  fixture.model.state.gps.present = true;

  fixture.feed(
      Gps::UBX_NAV_PVT,
      payload,
      sizeof(payload));
}

static void group13bQualify(
    GpsSensorFixture& fixture,
    Gps::UbxNavPvt92& pvt)
{
  for (uint8_t i = 0;
       i < Espfc::GpsNavigationState::REQUIRED_SAMPLES;
       ++i)
  {
    group13bFeed(fixture, pvt);

    pvt.iTow += 100u;
  }
}

void test_group13b_initial_state()
{
  GpsSensorFixture f;

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(0u));

  TEST_ASSERT_EQUAL_UINT8(
      0u,
      f.model.state.gps.navigation.goodSamples);

  TEST_ASSERT_FALSE(
      f.model.state.gps.navigation.referenceValid);
}

void test_group13b_requires_consecutive_samples()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  for (uint8_t i = 0; i < 4; ++i)
  {
    group13bFeed(f, pvt);

    TEST_ASSERT_FALSE(
        f.model.gpsNavigationReady(
            f.model.state.gps.lastMsgTs));

    pvt.iTow += 100u;
  }

  group13bFeed(f, pvt);

  TEST_ASSERT_TRUE(
      f.model.gpsNavigationReady(
          f.model.state.gps.lastMsgTs));

  TEST_ASSERT_EQUAL_UINT8(
      5u,
      f.model.state.gps.navigation.goodSamples);
}

void test_group13b_navigation_timeout_boundary()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  const uint32_t last = f.model.state.gps.lastMsgTs;

  TEST_ASSERT_TRUE(
      f.model.gpsNavigationReady(last + 499999u));

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(last + 500000u));

  TEST_ASSERT_TRUE(
      f.model.gpsDiagnosticReady(last + 500000u));

  TEST_ASSERT_FALSE(
      f.model.gpsDiagnosticReady(last + 2000000u));
}

void test_group13b_expiry_latches()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  auto& gps = f.model.state.gps;

  const uint32_t last = gps.lastMsgTs;

  gps.navigation.expire(last + 500000u);

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(last));

  TEST_ASSERT_EQUAL_UINT8(
      0u,
      gps.navigation.goodSamples);

  TEST_ASSERT_EQUAL_UINT32(
      1u,
      gps.navigation.staleCount);

  gps.navigation.expire(last + 700000u);

  TEST_ASSERT_EQUAL_UINT32(
      1u,
      gps.navigation.staleCount);
}

void test_group13b_duplicate_does_not_refresh()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  auto& gps = f.model.state.gps;

  const uint32_t previousTime = gps.lastMsgTs;

  const int32_t previousLatitude =
      gps.location.raw.lat;

  pvt.iTow -= 100u;

  pvt.lat += 100000;

  group13bFeed(f, pvt);

  TEST_ASSERT_TRUE(gps.diagnosticRepeated);

  TEST_ASSERT_EQUAL_UINT32(
      previousTime,
      gps.lastMsgTs);

  TEST_ASSERT_EQUAL_INT32(
      previousLatitude,
      gps.location.raw.lat);

  TEST_ASSERT_EQUAL_UINT32(
      1u,
      gps.navigation.duplicateCount);

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(previousTime));

  TEST_ASSERT_FALSE(
      f.model.gpsDiagnosticReady(previousTime));
}

void test_group13b_out_of_order_rejected()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  auto& gps = f.model.state.gps;

  const uint32_t previousEpoch = gps.time;

  const uint32_t previousTime = gps.lastMsgTs;

  pvt.iTow = previousEpoch - 100u;

  group13bFeed(f, pvt);

  TEST_ASSERT_TRUE(gps.diagnosticOutOfOrder);

  TEST_ASSERT_EQUAL_UINT32(
      previousEpoch,
      gps.time);

  TEST_ASSERT_EQUAL_UINT32(
      previousTime,
      gps.lastMsgTs);

  TEST_ASSERT_EQUAL_UINT32(
      1u,
      gps.navigation.outOfOrderCount);

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(previousTime));
}

void test_group13b_invalid_week_time()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  pvt.iTow =
      Espfc::GpsNavigationState::WEEK_MS;

  group13bFeed(f, pvt);

  TEST_ASSERT_FALSE(
      f.model.state.gps.diagnosticSampleSeen);

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(0u));

  TEST_ASSERT_TRUE(
      f.model.state.gps.diagnosticOutOfOrder);
}

void test_group13b_gps_week_rollover()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  const uint32_t epochs[] = {
      604799800u,
      604799900u,
      0u,
      100u,
      200u,
  };

  for (const uint32_t epoch : epochs)
  {
    pvt.iTow = epoch;

    group13bFeed(f, pvt);
  }

  auto& gps = f.model.state.gps;

  TEST_ASSERT_FALSE(gps.diagnosticOutOfOrder);

  TEST_ASSERT_FALSE(gps.diagnosticRepeated);

  TEST_ASSERT_TRUE(
      f.model.gpsNavigationReady(gps.lastMsgTs));

  TEST_ASSERT_EQUAL_UINT32(
      0u,
      gps.navigation.outOfOrderCount);
}

void test_group13b_micros_rollover()
{
  Espfc::GpsNavigationState navigation;

  navigation.status =
      Espfc::GpsNavigationStatus::READY;

  navigation.referenceValid = true;

  navigation.goodSamples =
      Espfc::GpsNavigationState::REQUIRED_SAMPLES;

  navigation.lastGoodUs = 0xfffffff0u;

  TEST_ASSERT_TRUE(
      navigation.ready(0x00000010u));

  navigation.expire(
      uint32_t(navigation.lastGoodUs + 500000u));

  TEST_ASSERT_FALSE(
      navigation.ready(0x00000010u));

  TEST_ASSERT_EQUAL_UINT32(
      1u,
      navigation.staleCount);
}

void test_group13b_horizontal_accuracy_limits()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  pvt.hAcc = 3000u;

  group13bQualify(f, pvt);

  auto& gps = f.model.state.gps;

  TEST_ASSERT_TRUE(
      f.model.gpsNavigationReady(gps.lastMsgTs));

  pvt.hAcc = 3001u;

  group13bFeed(f, pvt);

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(gps.lastMsgTs));

  TEST_ASSERT_TRUE(
      f.model.gpsDiagnosticReady(gps.lastMsgTs));

  TEST_ASSERT_EQUAL_INT(
      static_cast<int>(
          Espfc::GpsNavigationStatus::HORIZONTAL_ACCURACY),
      static_cast<int>(gps.navigation.status));

  pvt.iTow += 100u;
  pvt.hAcc = 0u;

  group13bFeed(f, pvt);

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(gps.lastMsgTs));
}

void test_group13b_speed_accuracy_limits()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  pvt.sAcc = 500u;

  group13bQualify(f, pvt);

  auto& gps = f.model.state.gps;

  TEST_ASSERT_TRUE(
      f.model.gpsNavigationReady(gps.lastMsgTs));

  pvt.sAcc = 501u;

  group13bFeed(f, pvt);

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(gps.lastMsgTs));

  TEST_ASSERT_TRUE(
      f.model.gpsDiagnosticReady(gps.lastMsgTs));

  TEST_ASSERT_EQUAL_INT(
      static_cast<int>(
          Espfc::GpsNavigationStatus::SPEED_ACCURACY),
      static_cast<int>(gps.navigation.status));

  pvt.iTow += 100u;
  pvt.sAcc = 0u;

  group13bFeed(f, pvt);

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(gps.lastMsgTs));
}

void test_group13b_minimum_satellites()
{
  GpsSensorFixture f;

  f.model.config.gps.minSats = 8;

  auto pvt = group13bGoodPvt();

  pvt.numSV = 8;

  group13bQualify(f, pvt);

  auto& gps = f.model.state.gps;

  TEST_ASSERT_TRUE(
      f.model.gpsNavigationReady(gps.lastMsgTs));

  pvt.numSV = 7;

  group13bFeed(f, pvt);

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(gps.lastMsgTs));

  TEST_ASSERT_EQUAL_INT(
      static_cast<int>(
          Espfc::GpsNavigationStatus::INSUFFICIENT_SATELLITES),
      static_cast<int>(gps.navigation.status));
}

void test_group13b_invalid_fix()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  auto& gps = f.model.state.gps;

  pvt.fixType = 2;

  group13bFeed(f, pvt);

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(gps.lastMsgTs));

  pvt.iTow += 100u;
  pvt.fixType = 3;
  pvt.flags.gnssFixOk = 0;

  group13bFeed(f, pvt);

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(gps.lastMsgTs));
}

void test_group13b_invalid_coordinates()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  pvt.lat = 900000001;

  group13bFeed(f, pvt);

  auto& gps = f.model.state.gps;

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(gps.lastMsgTs));

  TEST_ASSERT_EQUAL_INT(
      static_cast<int>(
          Espfc::GpsNavigationStatus::INVALID_COORDINATES),
      static_cast<int>(gps.navigation.status));

  pvt.iTow += 100u;
  pvt.lat = 285000000;
  pvt.flags3.invalidLlh = 1;

  group13bFeed(f, pvt);

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(gps.lastMsgTs));
}

void test_group13b_position_jump()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  auto& gps = f.model.state.gps;

  const int32_t reference =
      gps.navigation.reference.lat;

  // Approximately 111 metres north.
  pvt.lat += 10000;

  group13bFeed(f, pvt);

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(gps.lastMsgTs));

  TEST_ASSERT_EQUAL_UINT32(
      1u,
      gps.navigation.jumpCount);

  TEST_ASSERT_EQUAL_INT32(
      reference,
      gps.navigation.reference.lat);

  TEST_ASSERT_EQUAL_INT(
      static_cast<int>(
          Espfc::GpsNavigationStatus::POSITION_JUMP),
      static_cast<int>(gps.navigation.status));
}

void test_group13b_small_movement_accepted()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  // Approximately 1.1 metres north.
  pvt.lat += 100;

  group13bFeed(f, pvt);

  auto& gps = f.model.state.gps;

  TEST_ASSERT_TRUE(
      f.model.gpsNavigationReady(gps.lastMsgTs));

  TEST_ASSERT_EQUAL_UINT32(
      0u,
      gps.navigation.jumpCount);
}

void test_group13b_date_line_crossing()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  pvt.lat = 0;
  pvt.lon = 1799999950;

  group13bQualify(f, pvt);

  pvt.lon = -1799999950;

  group13bFeed(f, pvt);

  auto& gps = f.model.state.gps;

  TEST_ASSERT_TRUE(
      f.model.gpsNavigationReady(gps.lastMsgTs));

  TEST_ASSERT_EQUAL_UINT32(
      0u,
      gps.navigation.jumpCount);
}

void test_group13b_quality_loss_and_recovery()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  auto& gps = f.model.state.gps;

  pvt.hAcc = 9000u;

  group13bFeed(f, pvt);

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(gps.lastMsgTs));

  TEST_ASSERT_EQUAL_UINT8(
      0u,
      gps.navigation.goodSamples);

  pvt.hAcc = 1500u;

  for (uint8_t i = 0; i < 4; ++i)
  {
    pvt.iTow += 100u;

    group13bFeed(f, pvt);

    TEST_ASSERT_FALSE(
        f.model.gpsNavigationReady(gps.lastMsgTs));
  }

  pvt.iTow += 100u;

  group13bFeed(f, pvt);

  TEST_ASSERT_TRUE(
      f.model.gpsNavigationReady(gps.lastMsgTs));
}

void test_group13b_stale_recovery()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  auto& gps = f.model.state.gps;

  gps.navigation.expire(
      gps.lastMsgTs + 500000u);

  TEST_ASSERT_FALSE(
      gps.navigation.referenceValid);

  group13bFeed(f, pvt);

  TEST_ASSERT_EQUAL_UINT8(
      1u,
      gps.navigation.goodSamples);

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(gps.lastMsgTs));

  for (uint8_t i = 0; i < 4; ++i)
  {
    pvt.iTow += 100u;

    group13bFeed(f, pvt);
  }

  TEST_ASSERT_TRUE(
      f.model.gpsNavigationReady(gps.lastMsgTs));
}

void test_group13b_home_requires_navigation()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bFeed(f, pvt);

  TEST_ASSERT_FALSE(f.model.setGpsHome());

  TEST_ASSERT_FALSE(f.model.setGpsHome(true));

  TEST_ASSERT_FALSE(f.model.state.gps.homeSet);

  pvt.iTow += 100u;

  group13bQualify(f, pvt);

  TEST_ASSERT_TRUE(f.model.setGpsHome());

  auto& gps = f.model.state.gps;

  TEST_ASSERT_TRUE(gps.homeSet);

  TEST_ASSERT_EQUAL_INT32(
      gps.location.raw.lat,
      gps.location.home.lat);

  TEST_ASSERT_EQUAL_INT32(
      gps.location.raw.lon,
      gps.location.home.lon);
}

void test_group13b_home_lock()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  f.model.config.gps.setHomeOnce = 1;

  TEST_ASSERT_TRUE(f.model.setGpsHome());

  auto& gps = f.model.state.gps;

  const int32_t originalHome =
      gps.location.home.lat;

  pvt.lat += 100;

  group13bFeed(f, pvt);

  TEST_ASSERT_FALSE(f.model.setGpsHome(true));

  TEST_ASSERT_EQUAL_INT32(
      originalHome,
      gps.location.home.lat);

  f.model.config.gps.setHomeOnce = 0;

  TEST_ASSERT_TRUE(f.model.setGpsHome());

  TEST_ASSERT_EQUAL_INT32(
      pvt.lat,
      gps.location.home.lat);
}

void test_group13b_stale_home_rejected()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  auto& gps = f.model.state.gps;

  const uint32_t future =
      gps.lastMsgTs + 500000u;

  When(Method(ArduinoFake(), micros))
      .AlwaysReturn(future);

  TEST_ASSERT_FALSE(f.model.setGpsHome());

  TEST_ASSERT_FALSE(f.model.setGpsHome(true));

  TEST_ASSERT_FALSE(gps.homeSet);
}

void test_group13b_feature_disabled()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  auto& gps = f.model.state.gps;

  f.model.config.featureMask &=
      ~Espfc::FEATURE_GPS;

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(gps.lastMsgTs));

  TEST_ASSERT_TRUE(
      f.model.gpsArmingReady(gps.lastMsgTs));

  TEST_ASSERT_FALSE(f.model.setGpsHome(true));

  f.sensor.update();

  TEST_ASSERT_FALSE(gps.diagnosticSampleSeen);

  TEST_ASSERT_FALSE(gps.navigation.epochSeen);

  TEST_ASSERT_FALSE(gps.navigation.referenceValid);
}

void test_group13b_receiver_loss()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  auto& gps = f.model.state.gps;

  gps.present = false;

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(gps.lastMsgTs));

  TEST_ASSERT_FALSE(
      f.model.gpsArmingReady(gps.lastMsgTs));

  TEST_ASSERT_FALSE(
      f.model.setGpsHome(true));
}

void test_group13b_arming_flag()
{
  GpsSensorFixture f;

  Espfc::Control::Actuator actuator(f.model);

  actuator.updateArmingDisabled();

  TEST_ASSERT_TRUE(
      f.model.getArmingDisabled(
          Espfc::ARMING_DISABLED_GPS));

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  actuator.updateArmingDisabled();

  TEST_ASSERT_FALSE(
      f.model.getArmingDisabled(
          Espfc::ARMING_DISABLED_GPS));

  pvt.sAcc = 1000u;

  group13bFeed(f, pvt);

  actuator.updateArmingDisabled();

  TEST_ASSERT_TRUE(
      f.model.getArmingDisabled(
          Espfc::ARMING_DISABLED_GPS));

  f.model.config.featureMask &=
      ~Espfc::FEATURE_GPS;

  actuator.updateArmingDisabled();

  TEST_ASSERT_FALSE(
      f.model.getArmingDisabled(
          Espfc::ARMING_DISABLED_GPS));
}

void test_group13b_navigation_reset()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  auto& gps = f.model.state.gps;

  gps.resetDiagnostics();

  TEST_ASSERT_FALSE(gps.diagnosticSampleSeen);

  TEST_ASSERT_FALSE(gps.diagnosticOutOfOrder);

  TEST_ASSERT_FALSE(gps.navigation.epochSeen);

  TEST_ASSERT_FALSE(gps.navigation.referenceValid);

  TEST_ASSERT_EQUAL_UINT8(
      0u,
      gps.navigation.goodSamples);

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(0u));
}

void test_group13b_recovery_after_duplicate()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  pvt.iTow -= 100u;

  group13bFeed(f, pvt);

  auto& gps = f.model.state.gps;

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(gps.lastMsgTs));

  pvt.iTow += 100u;

  group13bQualify(f, pvt);

  TEST_ASSERT_TRUE(
      f.model.gpsNavigationReady(gps.lastMsgTs));

  TEST_ASSERT_FALSE(gps.diagnosticRepeated);
}

void test_group13b_forward_epoch_jump()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  auto& gps = f.model.state.gps;

  const uint32_t previousEpoch = gps.time;

  pvt.iTow += 10000u;

  group13bFeed(f, pvt);

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(gps.lastMsgTs));

  TEST_ASSERT_EQUAL_UINT32(
      previousEpoch,
      gps.time);

  TEST_ASSERT_EQUAL_INT(
      static_cast<int>(
          Espfc::GpsNavigationStatus::INVALID_TIME),
      static_cast<int>(gps.navigation.status));
}

void test_group13b_jump_recovery()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  const int32_t originalLatitude = pvt.lat;

  pvt.lat += 10000;

  group13bFeed(f, pvt);

  auto& gps = f.model.state.gps;

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(gps.lastMsgTs));

  pvt.lat = originalLatitude;
  pvt.iTow += 100u;

  group13bQualify(f, pvt);

  TEST_ASSERT_TRUE(
      f.model.gpsNavigationReady(gps.lastMsgTs));

  TEST_ASSERT_EQUAL_UINT32(
      1u,
      gps.navigation.jumpCount);
}

void test_group13b_counter_saturation()
{
  uint32_t counter = UINT32_MAX - 1u;

  Espfc::GpsNavigationState::increment(counter);

  TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, counter);

  Espfc::GpsNavigationState::increment(counter);

  TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, counter);
}
static Espfc::Utils::HorizontalMeasurement
group13cMeasurement()
{
  Espfc::Utils::HorizontalMeasurement m;

  m.latitude = 0;
  m.longitude = 0;

  m.velocityNorth = 0;
  m.velocityEast = 0;

  m.epochMs = 1000u;
  m.receivedUs = 1000000u;

  return m;
}

static void group13cAdvance(
    Espfc::Utils::HorizontalMeasurement& m,
    uint32_t intervalMs = 100u)
{
  m.epochMs =
      (m.epochMs + intervalMs) %
      Espfc::Utils::HorizontalEstimator::WEEK_MS;

  m.receivedUs += intervalMs * 1000u;
}

static void group13cQualify(
    Espfc::Utils::HorizontalEstimator& estimator,
    Espfc::Utils::HorizontalMeasurement& m)
{
  for (uint8_t i = 0; i < 3u; ++i)
  {
    TEST_ASSERT_TRUE(estimator.update(m));

    if (i < 2u)
    {
      group13cAdvance(m);
    }
  }
}

void test_group13c_initial_state()
{
  Espfc::Utils::HorizontalEstimator estimator;

  TEST_ASSERT_FALSE(estimator.initialized());
  TEST_ASSERT_FALSE(estimator.ready(0u));

  TEST_ASSERT_EQUAL_UINT32(
      0u,
      estimator.frameId());

  TEST_ASSERT_EQUAL_UINT8(
      0u,
      estimator.acceptedSamples());
}

void test_group13c_origin_initialization()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  m.latitude = 285000000;
  m.longitude = 772000000;

  TEST_ASSERT_TRUE(estimator.update(m));

  TEST_ASSERT_TRUE(estimator.initialized());
  TEST_ASSERT_FALSE(estimator.ready(m.receivedUs));

  TEST_ASSERT_EQUAL_INT32(
      m.latitude,
      estimator.originLatitude());

  TEST_ASSERT_EQUAL_INT32(
      m.longitude,
      estimator.originLongitude());

  TEST_ASSERT_FLOAT_WITHIN(
      0.0001f,
      0.0f,
      estimator.position().north);

  TEST_ASSERT_FLOAT_WITHIN(
      0.0001f,
      0.0f,
      estimator.position().east);

  TEST_ASSERT_EQUAL_UINT32(
      1u,
      estimator.frameId());
}

void test_group13c_qualification()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  TEST_ASSERT_TRUE(estimator.update(m));

  TEST_ASSERT_FALSE(estimator.ready(m.receivedUs));

  group13cAdvance(m);

  TEST_ASSERT_TRUE(estimator.update(m));

  TEST_ASSERT_FALSE(estimator.ready(m.receivedUs));

  group13cAdvance(m);

  TEST_ASSERT_TRUE(estimator.update(m));

  TEST_ASSERT_TRUE(estimator.ready(m.receivedUs));

  TEST_ASSERT_EQUAL_UINT8(
      3u,
      estimator.acceptedSamples());
}

void test_group13c_north_projection()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  TEST_ASSERT_TRUE(estimator.update(m));

  Espfc::Utils::HorizontalVector p;

  TEST_ASSERT_TRUE(
      estimator.project(1000, 0, p));

  TEST_ASSERT_FLOAT_WITHIN(
      0.02f,
      11.0574f,
      p.north);

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      0.0f,
      p.east);
}

void test_group13c_east_projection()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  TEST_ASSERT_TRUE(estimator.update(m));

  Espfc::Utils::HorizontalVector p;

  TEST_ASSERT_TRUE(
      estimator.project(0, 1000, p));

  TEST_ASSERT_FLOAT_WITHIN(
      0.02f,
      11.1319f,
      p.east);

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      0.0f,
      p.north);
}

void test_group13c_south_west_projection()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  TEST_ASSERT_TRUE(estimator.update(m));

  Espfc::Utils::HorizontalVector p;

  TEST_ASSERT_TRUE(
      estimator.project(-1000, -1000, p));

  TEST_ASSERT_TRUE(p.north < 0.0f);
  TEST_ASSERT_TRUE(p.east < 0.0f);
}

void test_group13c_latitude_scaling()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  m.latitude = 600000000;

  TEST_ASSERT_TRUE(estimator.update(m));

  Espfc::Utils::HorizontalVector p;

  TEST_ASSERT_TRUE(
      estimator.project(600000000, 1000, p));

  TEST_ASSERT_FLOAT_WITHIN(
      0.03f,
      5.580f,
      p.east);
}

void test_group13c_date_line_east()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  m.longitude = 1799999950;

  TEST_ASSERT_TRUE(estimator.update(m));

  Espfc::Utils::HorizontalVector p;

  TEST_ASSERT_TRUE(
      estimator.project(0, -1799999950, p));

  TEST_ASSERT_FLOAT_WITHIN(
      0.02f,
      1.1132f,
      p.east);
}

void test_group13c_date_line_west()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  m.longitude = -1799999950;

  TEST_ASSERT_TRUE(estimator.update(m));

  Espfc::Utils::HorizontalVector p;

  TEST_ASSERT_TRUE(
      estimator.project(0, 1799999950, p));

  TEST_ASSERT_FLOAT_WITHIN(
      0.02f,
      -1.1132f,
      p.east);
}

void test_group13c_velocity_units()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  m.velocityNorth = 1500;
  m.velocityEast = -750;

  TEST_ASSERT_TRUE(estimator.update(m));

  TEST_ASSERT_FLOAT_WITHIN(
      0.0001f,
      1.5f,
      estimator.velocity().north);

  TEST_ASSERT_FLOAT_WITHIN(
      0.0001f,
      -0.75f,
      estimator.velocity().east);
}

void test_group13c_velocity_filter()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  TEST_ASSERT_TRUE(estimator.update(m));

  group13cAdvance(m);

  m.velocityNorth = 1000;

  TEST_ASSERT_TRUE(estimator.update(m));

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      0.285714f,
      estimator.velocity().north);
}

void test_group13c_stationary_position()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  for (int i = 0; i < 100; ++i)
  {
    TEST_ASSERT_TRUE(estimator.update(m));

    group13cAdvance(m);
  }

  TEST_ASSERT_TRUE(estimator.ready(m.receivedUs));

  TEST_ASSERT_FLOAT_WITHIN(
      0.0001f,
      0.0f,
      estimator.position().north);

  TEST_ASSERT_FLOAT_WITHIN(
      0.0001f,
      0.0f,
      estimator.position().east);
}

void test_group13c_constant_north_velocity()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  m.velocityNorth = 1000;

  for (int i = 0; i <= 10; ++i)
  {
    m.latitude = i * 9;

    TEST_ASSERT_TRUE(estimator.update(m));

    if (i < 10)
    {
      group13cAdvance(m);
    }
  }

  TEST_ASSERT_TRUE(estimator.ready(m.receivedUs));

  TEST_ASSERT_FLOAT_WITHIN(
      0.03f,
      1.0f,
      estimator.position().north);

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      1.0f,
      estimator.velocity().north);
}

void test_group13c_position_correction()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  TEST_ASSERT_TRUE(estimator.update(m));

  group13cAdvance(m);

  m.latitude = 100;

  TEST_ASSERT_TRUE(estimator.update(m));

  TEST_ASSERT_TRUE(
      estimator.position().north > 0.0f);

  TEST_ASSERT_TRUE(
      estimator.position().north < 1.1058f);

  TEST_ASSERT_FLOAT_WITHIN(
      0.005f,
      0.1301f,
      estimator.position().north);
}

void test_group13c_invalid_latitude()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  m.latitude = 900000001;

  TEST_ASSERT_FALSE(estimator.update(m));

  TEST_ASSERT_FALSE(estimator.initialized());

  TEST_ASSERT_EQUAL_INT(
      static_cast<int>(
          Espfc::Utils::HorizontalStatus::INVALID_COORDINATES),
      static_cast<int>(estimator.status()));
}

void test_group13c_invalid_longitude()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  m.longitude = 1800000001;

  TEST_ASSERT_FALSE(estimator.update(m));

  TEST_ASSERT_FALSE(estimator.initialized());
}

void test_group13c_polar_limit()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  m.latitude = 850000001;

  TEST_ASSERT_FALSE(estimator.update(m));

  m.latitude = -850000001;

  TEST_ASSERT_FALSE(estimator.update(m));

  m.latitude = 850000000;

  TEST_ASSERT_TRUE(estimator.update(m));
}

void test_group13c_excessive_velocity()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  m.velocityNorth = 25001;

  TEST_ASSERT_FALSE(estimator.update(m));

  TEST_ASSERT_EQUAL_INT(
      static_cast<int>(
          Espfc::Utils::HorizontalStatus::INVALID_VELOCITY),
      static_cast<int>(estimator.status()));
}

void test_group13c_diagonal_velocity_limit()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  m.velocityNorth = 20000;
  m.velocityEast = 20000;

  TEST_ASSERT_FALSE(estimator.update(m));

  TEST_ASSERT_FALSE(estimator.ready(m.receivedUs));
}

void test_group13c_duplicate_epoch()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  TEST_ASSERT_TRUE(estimator.update(m));

  m.receivedUs += 100000u;

  TEST_ASSERT_FALSE(estimator.update(m));

  TEST_ASSERT_FALSE(estimator.initialized());

  TEST_ASSERT_EQUAL_INT(
      static_cast<int>(
          Espfc::Utils::HorizontalStatus::INVALID_INTERVAL),
      static_cast<int>(estimator.status()));
}

void test_group13c_backward_epoch()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  TEST_ASSERT_TRUE(estimator.update(m));

  m.epochMs -= 100u;
  m.receivedUs += 100000u;

  TEST_ASSERT_FALSE(estimator.update(m));

  TEST_ASSERT_FALSE(estimator.initialized());
}

void test_group13c_short_interval()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  TEST_ASSERT_TRUE(estimator.update(m));

  group13cAdvance(m, 19u);

  TEST_ASSERT_FALSE(estimator.update(m));
}

void test_group13c_epoch_gap()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  TEST_ASSERT_TRUE(estimator.update(m));

  m.epochMs += 500u;
  m.receivedUs += 100000u;

  TEST_ASSERT_FALSE(estimator.update(m));

  TEST_ASSERT_FALSE(estimator.initialized());
}

void test_group13c_week_rollover()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  m.epochMs = 604799900u;

  TEST_ASSERT_TRUE(estimator.update(m));

  group13cAdvance(m);

  TEST_ASSERT_EQUAL_UINT32(0u, m.epochMs);

  TEST_ASSERT_TRUE(estimator.update(m));

  TEST_ASSERT_EQUAL_UINT32(
      100u,
      estimator.intervalMs());
}

void test_group13c_micros_rollover()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  m.receivedUs = 0xffff0000u;

  group13cQualify(estimator, m);

  TEST_ASSERT_TRUE(estimator.ready(m.receivedUs));

  TEST_ASSERT_FALSE(
      estimator.ready(m.receivedUs + 500000u));
}

void test_group13c_timeout_boundary()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  group13cQualify(estimator, m);

  TEST_ASSERT_TRUE(
      estimator.ready(m.receivedUs + 499999u));

  TEST_ASSERT_FALSE(
      estimator.ready(m.receivedUs + 500000u));

  estimator.expire(m.receivedUs + 500000u);

  TEST_ASSERT_FALSE(estimator.initialized());

  TEST_ASSERT_EQUAL_UINT32(
      1u,
      estimator.timeouts());

  estimator.expire(m.receivedUs + 600000u);

  TEST_ASSERT_EQUAL_UINT32(
      1u,
      estimator.timeouts());
}

void test_group13c_innovation_rejection()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  group13cQualify(estimator, m);

  group13cAdvance(m);

  m.latitude = 1000;

  TEST_ASSERT_FALSE(estimator.update(m));

  TEST_ASSERT_FALSE(estimator.initialized());

  TEST_ASSERT_EQUAL_UINT32(
      1u,
      estimator.innovationRejects());

  TEST_ASSERT_EQUAL_INT(
      static_cast<int>(
          Espfc::Utils::HorizontalStatus::INNOVATION_REJECTED),
      static_cast<int>(estimator.status()));
}

void test_group13c_radius_limit()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  TEST_ASSERT_TRUE(estimator.update(m));

  Espfc::Utils::HorizontalVector result;

  TEST_ASSERT_FALSE(
      estimator.project(200000, 0, result));

  TEST_ASSERT_TRUE(
      estimator.project(100000, 0, result));
}

void test_group13c_new_frame_after_loss()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  group13cQualify(estimator, m);

  const uint32_t previousFrame =
      estimator.frameId();

  estimator.invalidate();

  TEST_ASSERT_FALSE(estimator.ready(m.receivedUs));

  m.latitude += 10000;

  group13cAdvance(m);

  TEST_ASSERT_TRUE(estimator.update(m));

  TEST_ASSERT_TRUE(
      estimator.frameId() != previousFrame);

  TEST_ASSERT_FALSE(estimator.ready(m.receivedUs));

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      0.0f,
      estimator.position().north);
}

void test_group13c_reset_preserves_frame_identity()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  group13cQualify(estimator, m);

  const uint32_t previousFrame =
      estimator.frameId();

  estimator.reset();

  TEST_ASSERT_FALSE(estimator.initialized());

  TEST_ASSERT_EQUAL_UINT32(
      0u,
      estimator.innovationRejects());

  group13cAdvance(m);

  TEST_ASSERT_TRUE(estimator.update(m));

  TEST_ASSERT_TRUE(
      estimator.frameId() != previousFrame);
}

void test_group13c_gps_integration()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  auto& gps = f.model.state.gps;

  TEST_ASSERT_TRUE(
      f.model.gpsNavigationReady(gps.lastMsgTs));

  TEST_ASSERT_FALSE(
      f.model.horizontalEstimateReady(gps.lastMsgTs));

  group13bFeed(f, pvt);

  pvt.iTow += 100u;

  group13bFeed(f, pvt);

  TEST_ASSERT_TRUE(
      f.model.horizontalEstimateReady(gps.lastMsgTs));

  TEST_ASSERT_EQUAL_UINT8(
      3u,
      gps.navigation.horizontal.acceptedSamples());
}

void test_group13c_gps_quality_loss()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  group13bFeed(f, pvt);

  pvt.iTow += 100u;

  group13bFeed(f, pvt);

  auto& gps = f.model.state.gps;

  TEST_ASSERT_TRUE(
      f.model.horizontalEstimateReady(gps.lastMsgTs));

  pvt.iTow += 100u;

  pvt.hAcc = 9000u;

  group13bFeed(f, pvt);

  TEST_ASSERT_FALSE(
      f.model.horizontalEstimateReady(gps.lastMsgTs));

  TEST_ASSERT_FALSE(
      gps.navigation.horizontal.initialized());
}

void test_group13c_gps_duplicate_invalidates()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  group13bFeed(f, pvt);

  pvt.iTow += 100u;

  group13bFeed(f, pvt);

  auto& gps = f.model.state.gps;

  TEST_ASSERT_TRUE(
      f.model.horizontalEstimateReady(gps.lastMsgTs));

  group13bFeed(f, pvt);

  TEST_ASSERT_FALSE(
      f.model.horizontalEstimateReady(gps.lastMsgTs));

  TEST_ASSERT_FALSE(
      gps.navigation.horizontal.initialized());
}

void test_group13c_read_estimate()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  pvt.velN = 1000;
  pvt.velE = -500;
  pvt.gSpeed = 1118;

  group13bQualify(f, pvt);

  group13bFeed(f, pvt);

  pvt.iTow += 100u;

  group13bFeed(f, pvt);

  auto& gps = f.model.state.gps;

  Espfc::Utils::HorizontalVector position;
  Espfc::Utils::HorizontalVector velocity;

  uint32_t frameId = 0;

  TEST_ASSERT_TRUE(
      f.model.readHorizontalEstimate(
          gps.lastMsgTs,
          position,
          velocity,
          frameId));

  TEST_ASSERT_TRUE(frameId != 0u);

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      1.0f,
      velocity.north);

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      -0.5f,
      velocity.east);
}

void test_group13c_read_invalid_clears_output()
{
  GpsSensorFixture f;

  Espfc::Utils::HorizontalVector position{
      10.0f,
      20.0f
  };

  Espfc::Utils::HorizontalVector velocity{
      5.0f,
      -3.0f
  };

  uint32_t frameId = 100u;

  TEST_ASSERT_FALSE(
      f.model.readHorizontalEstimate(
          0u,
          position,
          velocity,
          frameId));

  TEST_ASSERT_EQUAL_UINT32(0u, frameId);

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      0.0f,
      position.north);

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      0.0f,
      position.east);

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      0.0f,
      velocity.north);

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      0.0f,
      velocity.east);
}

void test_group13c_home_independence()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  group13bFeed(f, pvt);

  pvt.iTow += 100u;

  group13bFeed(f, pvt);

  auto& gps = f.model.state.gps;

  const uint32_t frameId =
      gps.navigation.horizontal.frameId();

  const int32_t originLatitude =
      gps.navigation.horizontal.originLatitude();

  const int32_t originLongitude =
      gps.navigation.horizontal.originLongitude();

  TEST_ASSERT_TRUE(f.model.setGpsHome());

  TEST_ASSERT_EQUAL_UINT32(
      frameId,
      gps.navigation.horizontal.frameId());

  TEST_ASSERT_EQUAL_INT32(
      originLatitude,
      gps.navigation.horizontal.originLatitude());

  TEST_ASSERT_EQUAL_INT32(
      originLongitude,
      gps.navigation.horizontal.originLongitude());
}

void test_group13c_feature_disabled()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  group13bFeed(f, pvt);

  pvt.iTow += 100u;

  group13bFeed(f, pvt);

  auto& gps = f.model.state.gps;

  TEST_ASSERT_TRUE(
      f.model.horizontalEstimateReady(gps.lastMsgTs));

  f.model.config.featureMask &=
      ~Espfc::FEATURE_GPS;

  TEST_ASSERT_FALSE(
      f.model.horizontalEstimateReady(gps.lastMsgTs));

  f.sensor.update();

  TEST_ASSERT_FALSE(
      gps.navigation.horizontal.initialized());
}

void test_group13c_five_hz_operation()
{
  Espfc::Utils::HorizontalEstimator estimator;

  auto m = group13cMeasurement();

  m.velocityNorth = 1000;

  for (int i = 0; i <= 5; ++i)
  {
    m.latitude = i * 18;

    TEST_ASSERT_TRUE(estimator.update(m));

    if (i < 5)
    {
      group13cAdvance(m, 200u);
    }
  }

  TEST_ASSERT_TRUE(estimator.ready(m.receivedUs));

  TEST_ASSERT_EQUAL_UINT32(
      200u,
      estimator.intervalMs());

  TEST_ASSERT_FLOAT_WITHIN(
      0.04f,
      1.0f,
      estimator.position().north);
}
static Espfc::Control::PositionHoldInput
group13dInput()
{
  Espfc::Control::PositionHoldInput input;

  input.nowUs = 1000000u;
  input.sampleUs = 1000000u;
  input.intervalMs = 100u;
  input.frameId = 1u;

  input.requestValid = true;
  input.requested = false;

  input.armed = true;
  input.angleActive = true;
  input.altitudeActive = true;

  input.navigationReady = true;
  input.headingReady = true;
  input.altitudeReady = true;

  input.receiverReady = true;

  return input;
}

static void group13dAdvance(
    Espfc::Control::PositionHoldInput& input,
    uint32_t intervalMs = 100u)
{
  input.intervalMs = intervalMs;

  input.sampleUs += intervalMs * 1000u;

  input.nowUs = input.sampleUs;
}

static void group13dCapture(
    Espfc::Control::PositionHold& controller,
    Espfc::Control::PositionHoldInput& input)
{
  input.requested = false;

  TEST_ASSERT_FALSE(controller.update(input));

  input.requested = true;

  TEST_ASSERT_TRUE(controller.update(input));

  TEST_ASSERT_TRUE(controller.captured());
}

static float group13dMagnitude(
    const Espfc::Utils::HorizontalVector& value)
{
  return std::sqrt(
      value.north * value.north +
      value.east * value.east);
}

void test_group13d_initial_state()
{
  Espfc::Control::PositionHold controller;

  TEST_ASSERT_FALSE(controller.captured());

  TEST_ASSERT_TRUE(controller.releaseRequired());

  TEST_ASSERT_FALSE(controller.valid(0u));
}

void test_group13d_boot_request_blocked()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  input.requested = true;

  TEST_ASSERT_FALSE(controller.update(input));

  TEST_ASSERT_TRUE(controller.releaseRequired());

  TEST_ASSERT_FALSE(controller.captured());
}

void test_group13d_capture_position()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  input.position = {15.0f, -7.0f};

  group13dCapture(controller, input);

  Espfc::Control::PositionHoldOutput output;

  TEST_ASSERT_TRUE(
      controller.read(input.nowUs, output));

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f, 15.0f, output.target.north);

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f, -7.0f, output.target.east);

  TEST_ASSERT_EQUAL_UINT32(1u, output.frameId);

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      0.0f,
      group13dMagnitude(output.acceleration));
}

void test_group13d_stationary_zero_output()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  for (int i = 0; i < 100; ++i)
  {
    group13dAdvance(input);

    TEST_ASSERT_TRUE(controller.update(input));
  }

  Espfc::Control::PositionHoldOutput output;

  TEST_ASSERT_TRUE(
      controller.read(input.nowUs, output));

  TEST_ASSERT_FLOAT_WITHIN(
      0.0001f,
      0.0f,
      group13dMagnitude(output.acceleration));

  TEST_ASSERT_FLOAT_WITHIN(
      0.0001f,
      0.0f,
      group13dMagnitude(output.integral));
}

void test_group13d_north_error_direction()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.position.north = 2.5f;

  group13dAdvance(input);

  TEST_ASSERT_TRUE(controller.update(input));

  Espfc::Control::PositionHoldOutput output;

  TEST_ASSERT_TRUE(
      controller.read(input.nowUs, output));

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      -2.5f,
      output.error.north);

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      -1.0f,
      output.desiredVelocity.north);

  TEST_ASSERT_TRUE(output.acceleration.north < 0.0f);
}

void test_group13d_east_error_direction()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.position.east = -2.5f;

  group13dAdvance(input);

  TEST_ASSERT_TRUE(controller.update(input));

  Espfc::Control::PositionHoldOutput output;

  TEST_ASSERT_TRUE(
      controller.read(input.nowUs, output));

  TEST_ASSERT_TRUE(output.error.east > 0.0f);

  TEST_ASSERT_TRUE(output.acceleration.east > 0.0f);
}

void test_group13d_position_deadband()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.position.north = 0.3f;
  input.position.east = 0.3f;

  group13dAdvance(input);

  TEST_ASSERT_TRUE(controller.update(input));

  Espfc::Control::PositionHoldOutput output;

  TEST_ASSERT_TRUE(
      controller.read(input.nowUs, output));

  TEST_ASSERT_FLOAT_WITHIN(
      0.0001f,
      0.0f,
      group13dMagnitude(output.desiredVelocity));
}

void test_group13d_velocity_damping()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.velocity.north = 0.8f;

  group13dAdvance(input);

  TEST_ASSERT_TRUE(controller.update(input));

  Espfc::Control::PositionHoldOutput output;

  TEST_ASSERT_TRUE(
      controller.read(input.nowUs, output));

  TEST_ASSERT_TRUE(output.acceleration.north < 0.0f);
}

void test_group13d_diagonal_velocity_limit()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.position = {8.0f, 8.0f};

  group13dAdvance(input);

  TEST_ASSERT_TRUE(controller.update(input));

  Espfc::Control::PositionHoldOutput output;

  TEST_ASSERT_TRUE(
      controller.read(input.nowUs, output));

  TEST_ASSERT_TRUE(output.velocityLimited);

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      Espfc::Control::PositionHold::MAX_VELOCITY_M_S,
      group13dMagnitude(output.desiredVelocity));
}

void test_group13d_acceleration_limit()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.position = {8.0f, 8.0f};

  Espfc::Control::PositionHoldOutput output;

  for (int i = 0; i < 20; ++i)
  {
    group13dAdvance(input);

    TEST_ASSERT_TRUE(controller.update(input));

    TEST_ASSERT_TRUE(
        controller.read(input.nowUs, output));

    TEST_ASSERT_TRUE(
        group13dMagnitude(output.acceleration) <=
        1.501f);
  }

  TEST_ASSERT_TRUE(output.accelerationLimited);
}

void test_group13d_slew_limit()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.position.north = 5.0f;

  group13dAdvance(input);

  TEST_ASSERT_TRUE(controller.update(input));

  Espfc::Control::PositionHoldOutput output;

  TEST_ASSERT_TRUE(
      controller.read(input.nowUs, output));

  TEST_ASSERT_TRUE(output.slewLimited);

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      0.2f,
      group13dMagnitude(output.acceleration));
}

void test_group13d_integral_accumulates()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.position.north = -0.7f;

  for (int i = 0; i < 20; ++i)
  {
    group13dAdvance(input);

    TEST_ASSERT_TRUE(controller.update(input));
  }

  Espfc::Control::PositionHoldOutput output;

  TEST_ASSERT_TRUE(
      controller.read(input.nowUs, output));

  TEST_ASSERT_TRUE(output.integral.north > 0.0f);
}

void test_group13d_integral_limit()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.position.north = -1.0f;

  for (int i = 0; i < 500; ++i)
  {
    group13dAdvance(input);

    TEST_ASSERT_TRUE(controller.update(input));
  }

  Espfc::Control::PositionHoldOutput output;

  TEST_ASSERT_TRUE(
      controller.read(input.nowUs, output));

  TEST_ASSERT_TRUE(
      group13dMagnitude(output.integral) <=
      0.3501f);

  TEST_ASSERT_TRUE(output.integral.north > 0.30f);
}

void test_group13d_saturation_freezes_integral()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.position.north = -1.0f;

  input.saturated = true;

  for (int i = 0; i < 30; ++i)
  {
    group13dAdvance(input);

    TEST_ASSERT_TRUE(controller.update(input));
  }

  Espfc::Control::PositionHoldOutput output;

  TEST_ASSERT_TRUE(
      controller.read(input.nowUs, output));

  TEST_ASSERT_TRUE(output.integralFrozen);

  TEST_ASSERT_FLOAT_WITHIN(
      0.0001f,
      0.0f,
      group13dMagnitude(output.integral));
}

void test_group13d_duplicate_sample()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.position.north = -0.7f;

  group13dAdvance(input);

  TEST_ASSERT_TRUE(controller.update(input));

  Espfc::Control::PositionHoldOutput before;
  Espfc::Control::PositionHoldOutput after;

  TEST_ASSERT_TRUE(
      controller.read(input.nowUs, before));

  for (int i = 0; i < 100; ++i)
  {
    input.nowUs += 1000u;

    TEST_ASSERT_TRUE(controller.update(input));
  }

  TEST_ASSERT_TRUE(
      controller.read(input.nowUs, after));

  TEST_ASSERT_FLOAT_WITHIN(
      0.00001f,
      before.integral.north,
      after.integral.north);

  TEST_ASSERT_FLOAT_WITHIN(
      0.00001f,
      before.acceleration.north,
      after.acceleration.north);
}

void test_group13d_stale_measurement()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.nowUs += 499999u;

  TEST_ASSERT_TRUE(controller.update(input));

  ++input.nowUs;

  TEST_ASSERT_FALSE(controller.update(input));

  TEST_ASSERT_TRUE(controller.releaseRequired());

  TEST_ASSERT_FALSE(controller.captured());
}

void test_group13d_invalid_interval()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  group13dAdvance(input, 19u);

  TEST_ASSERT_FALSE(controller.update(input));

  TEST_ASSERT_TRUE(controller.releaseRequired());
}

void test_group13d_backward_sample()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.sampleUs -= 100000u;

  TEST_ASSERT_FALSE(controller.update(input));

  TEST_ASSERT_FALSE(controller.captured());
}

void test_group13d_timer_rollover()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  input.nowUs = 0xffff0000u;
  input.sampleUs = input.nowUs;

  group13dCapture(controller, input);

  group13dAdvance(input);

  TEST_ASSERT_TRUE(controller.update(input));

  TEST_ASSERT_TRUE(controller.valid(input.nowUs));
}

void test_group13d_frame_change()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.frameId = 2u;

  group13dAdvance(input);

  TEST_ASSERT_FALSE(controller.update(input));

  TEST_ASSERT_TRUE(controller.releaseRequired());

  TEST_ASSERT_FALSE(controller.captured());

  TEST_ASSERT_EQUAL_INT(
      static_cast<int>(
          Espfc::Control::PositionHoldStatus::FRAME_CHANGED),
      static_cast<int>(controller.status()));
}

void test_group13d_zero_frame_rejected()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  controller.update(input);

  input.requested = true;
  input.frameId = 0u;

  TEST_ASSERT_FALSE(controller.update(input));
}

void test_group13d_excessive_error()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.position.north = 16.0f;

  group13dAdvance(input);

  TEST_ASSERT_FALSE(controller.update(input));

  TEST_ASSERT_TRUE(controller.releaseRequired());
}

void test_group13d_fast_capture_rejected()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  controller.update(input);

  input.requested = true;

  input.velocity.north = 0.6f;

  TEST_ASSERT_FALSE(controller.update(input));

  TEST_ASSERT_FALSE(controller.captured());
}

void test_group13d_saturated_capture_rejected()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  controller.update(input);

  input.requested = true;
  input.saturated = true;

  TEST_ASSERT_FALSE(controller.update(input));

  TEST_ASSERT_FALSE(controller.captured());
}

void test_group13d_pilot_override()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.rollStick = 0.15f;

  TEST_ASSERT_FALSE(controller.update(input));

  TEST_ASSERT_FALSE(controller.captured());

  TEST_ASSERT_TRUE(controller.releaseRequired());
}

void test_group13d_diagonal_override()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.rollStick = 0.08f;
  input.pitchStick = 0.08f;

  TEST_ASSERT_FALSE(controller.update(input));
}

void test_group13d_invalid_stick()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.pitchStick =
      std::numeric_limits<float>::quiet_NaN();

  TEST_ASSERT_FALSE(controller.update(input));

  TEST_ASSERT_TRUE(controller.releaseRequired());
}

void test_group13d_navigation_loss()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.navigationReady = false;

  TEST_ASSERT_FALSE(controller.update(input));

  input.navigationReady = true;

  group13dAdvance(input);

  TEST_ASSERT_FALSE(controller.update(input));

  TEST_ASSERT_TRUE(controller.releaseRequired());
}

void test_group13d_heading_loss()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.headingReady = false;

  TEST_ASSERT_FALSE(controller.update(input));

  TEST_ASSERT_FALSE(controller.captured());
}

void test_group13d_altitude_loss()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.altitudeReady = false;

  TEST_ASSERT_FALSE(controller.update(input));

  TEST_ASSERT_FALSE(controller.captured());
}

void test_group13d_angle_loss()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.angleActive = false;

  TEST_ASSERT_FALSE(controller.update(input));
}

void test_group13d_altitude_mode_loss()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.altitudeActive = false;

  TEST_ASSERT_FALSE(controller.update(input));
}

void test_group13d_disarm_reset()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.armed = false;

  TEST_ASSERT_FALSE(controller.update(input));

  TEST_ASSERT_FALSE(controller.captured());

  TEST_ASSERT_TRUE(controller.releaseRequired());
}

void test_group13d_failsafe()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.failsafe = true;

  TEST_ASSERT_FALSE(controller.update(input));

  TEST_ASSERT_TRUE(controller.releaseRequired());
}

void test_group13d_receiver_loss()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.receiverReady = false;

  TEST_ASSERT_FALSE(controller.update(input));

  TEST_ASSERT_TRUE(controller.releaseRequired());
}

void test_group13d_invalid_release()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.requested = false;
  input.requestValid = false;

  TEST_ASSERT_FALSE(controller.update(input));

  TEST_ASSERT_TRUE(controller.releaseRequired());

  input.requestValid = true;
  input.requested = true;

  TEST_ASSERT_FALSE(controller.update(input));
}

void test_group13d_manual_recovery()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.navigationReady = false;

  TEST_ASSERT_FALSE(controller.update(input));

  input.navigationReady = true;

  input.requested = false;

  TEST_ASSERT_FALSE(controller.update(input));

  TEST_ASSERT_FALSE(controller.releaseRequired());

  input.position = {5.0f, 3.0f};

  input.requested = true;

  group13dAdvance(input);

  TEST_ASSERT_TRUE(controller.update(input));

  Espfc::Control::PositionHoldOutput output;

  TEST_ASSERT_TRUE(
      controller.read(input.nowUs, output));

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      5.0f,
      output.target.north);

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      3.0f,
      output.target.east);
}

void test_group13d_nan_position()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.position.north =
      std::numeric_limits<float>::quiet_NaN();

  TEST_ASSERT_FALSE(controller.update(input));
}

void test_group13d_infinite_velocity()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  input.velocity.east =
      std::numeric_limits<float>::infinity();

  TEST_ASSERT_FALSE(controller.update(input));
}

void test_group13d_invalid_read_clears_values()
{
  Espfc::Control::PositionHold controller;

  Espfc::Control::PositionHoldOutput output;

  output.valid = true;
  output.frameId = 99u;
  output.acceleration = {5.0f, 5.0f};

  TEST_ASSERT_FALSE(controller.read(0u, output));

  TEST_ASSERT_FALSE(output.valid);

  TEST_ASSERT_EQUAL_UINT32(0u, output.frameId);

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      0.0f,
      group13dMagnitude(output.acceleration));
}

void test_group13d_reset()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  group13dCapture(controller, input);

  controller.reset();

  TEST_ASSERT_FALSE(controller.captured());

  TEST_ASSERT_TRUE(controller.releaseRequired());

  TEST_ASSERT_FALSE(controller.valid(input.nowUs));

  TEST_ASSERT_FALSE(controller.update(input));
}

void test_group13d_five_hz()
{
  Espfc::Control::PositionHold controller;

  auto input = group13dInput();

  input.intervalMs = 200u;

  group13dCapture(controller, input);

  input.position.north = 5.0f;

  group13dAdvance(input, 200u);

  TEST_ASSERT_TRUE(controller.update(input));

  Espfc::Control::PositionHoldOutput output;

  TEST_ASSERT_TRUE(
      controller.read(input.nowUs, output));

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      0.4f,
      group13dMagnitude(output.acceleration));
}

void test_group13d_model_disarmed()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  group13bFeed(f, pvt);

  pvt.iTow += 100u;

  group13bFeed(f, pvt);

  const uint32_t now =
      f.model.state.gps.lastMsgTs;

  const auto input =
      f.model.positionHoldInput(
          now,
          true,
          true);

  TEST_ASSERT_TRUE(input.navigationReady);

  TEST_ASSERT_FALSE(input.armed);

  TEST_ASSERT_FALSE(input.altitudeActive);

  Espfc::Control::PositionHold controller;

  TEST_ASSERT_FALSE(controller.update(input));

  TEST_ASSERT_FALSE(controller.captured());
}

void test_group13d_model_gps_loss()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  group13bFeed(f, pvt);

  pvt.iTow += 100u;

  group13bFeed(f, pvt);

  auto& gps = f.model.state.gps;

  const auto valid =
      f.model.positionHoldInput(
          gps.lastMsgTs,
          false,
          true);

  TEST_ASSERT_TRUE(valid.navigationReady);

  pvt.iTow += 100u;
  pvt.hAcc = 9000u;

  group13bFeed(f, pvt);

  const auto invalid =
      f.model.positionHoldInput(
          gps.lastMsgTs,
          false,
          true);

  TEST_ASSERT_FALSE(invalid.navigationReady);

  TEST_ASSERT_EQUAL_UINT32(0u, invalid.frameId);
}

// Synthetic coordinate convention for native tests only.
static Espfc::Control::PositionAxes
group13eTestAxes()
{
  Espfc::Control::PositionAxes axes;

  axes.yawSign = 1;
  axes.rollSign = 1;
  axes.pitchSign = 1;

  axes.headingOffsetRad = 0.0f;
  axes.verified = true;

  return axes;
}

static void group13eRelease(
    Espfc::Control::PositionRoute& route,
    Espfc::Control::PositionHoldInput& input)
{
  const auto axes = group13eTestAxes();

  input.requested = false;

  for (uint32_t frame = 1; frame <= 3; ++frame)
  {
    TEST_ASSERT_FALSE(
        route.update(
            input,
            frame,
            0.0f,
            0.5f,
            axes));
  }

  TEST_ASSERT_TRUE(route.released());
}

static void group13eCapture(
    Espfc::Control::PositionRoute& route,
    Espfc::Control::PositionHoldInput& input)
{
  group13eRelease(route, input);

  input.requested = true;

  TEST_ASSERT_TRUE(
      route.update(
          input,
          4u,
          0.0f,
          0.5f,
          group13eTestAxes()));

  TEST_ASSERT_TRUE(route.active(input.nowUs));
}

void test_group13e_default_axes_locked()
{
  Espfc::Control::PositionRoute route;

  auto input = group13dInput();

  TEST_ASSERT_FALSE(
      Espfc::Control::POSITION_AXES.valid());

  TEST_ASSERT_FALSE(
      route.update(
          input,
          1u,
          0.0f,
          0.5f,
          Espfc::Control::POSITION_AXES));

  TEST_ASSERT_FALSE(route.active(input.nowUs));
}

void test_group13e_invalid_axis_sign()
{
  auto axes = group13eTestAxes();

  axes.rollSign = 0;

  TEST_ASSERT_FALSE(axes.valid());

  axes.rollSign = 1;
  axes.yawSign = 2;

  TEST_ASSERT_FALSE(axes.valid());
}

void test_group13e_invalid_heading_offset()
{
  auto axes = group13eTestAxes();

  axes.headingOffsetRad =
      std::numeric_limits<float>::quiet_NaN();

  TEST_ASSERT_FALSE(axes.valid());
}

void test_group13e_transform_north()
{
  Espfc::Control::PositionAngles angles;

  Espfc::Utils::HorizontalVector acceleration{
      1.0f,
      0.0f
  };

  TEST_ASSERT_TRUE(
      Espfc::Control::PositionRoute::transform(
          acceleration,
          0.0f,
          0.5f,
          group13eTestAxes(),
          angles));

  TEST_ASSERT_TRUE(angles.valid);

  TEST_ASSERT_FLOAT_WITHIN(
      0.0001f,
      0.0f,
      angles.roll);

  TEST_ASSERT_TRUE(angles.pitch > 0.0f);
}

void test_group13e_transform_east()
{
  Espfc::Control::PositionAngles angles;

  Espfc::Utils::HorizontalVector acceleration{
      0.0f,
      1.0f
  };

  TEST_ASSERT_TRUE(
      Espfc::Control::PositionRoute::transform(
          acceleration,
          0.0f,
          0.5f,
          group13eTestAxes(),
          angles));

  TEST_ASSERT_TRUE(angles.roll > 0.0f);

  TEST_ASSERT_FLOAT_WITHIN(
      0.0001f,
      0.0f,
      angles.pitch);
}

void test_group13e_transform_yaw_90()
{
  Espfc::Control::PositionAngles angles;

  Espfc::Utils::HorizontalVector acceleration{
      1.0f,
      0.0f
  };

  TEST_ASSERT_TRUE(
      Espfc::Control::PositionRoute::transform(
          acceleration,
          1.57079632679f,
          0.5f,
          group13eTestAxes(),
          angles));

  TEST_ASSERT_TRUE(angles.roll < 0.0f);

  TEST_ASSERT_FLOAT_WITHIN(
      0.0001f,
      0.0f,
      angles.pitch);
}

void test_group13e_transform_yaw_180()
{
  Espfc::Control::PositionAngles angles;

  Espfc::Utils::HorizontalVector acceleration{
      1.0f,
      0.0f
  };

  TEST_ASSERT_TRUE(
      Espfc::Control::PositionRoute::transform(
          acceleration,
          3.14159265359f,
          0.5f,
          group13eTestAxes(),
          angles));

  TEST_ASSERT_TRUE(angles.pitch < 0.0f);
}

void test_group13e_transform_yaw_negative_90()
{
  Espfc::Control::PositionAngles angles;

  Espfc::Utils::HorizontalVector acceleration{
      1.0f,
      0.0f
  };

  TEST_ASSERT_TRUE(
      Espfc::Control::PositionRoute::transform(
          acceleration,
          -1.57079632679f,
          0.5f,
          group13eTestAxes(),
          angles));

  TEST_ASSERT_TRUE(angles.roll > 0.0f);
}

void test_group13e_heading_offset()
{
  auto axes = group13eTestAxes();

  axes.headingOffsetRad = 1.57079632679f;

  Espfc::Control::PositionAngles angles;

  TEST_ASSERT_TRUE(
      Espfc::Control::PositionRoute::transform(
          {1.0f, 0.0f},
          0.0f,
          0.5f,
          axes,
          angles));

  TEST_ASSERT_TRUE(angles.roll < 0.0f);
}

void test_group13e_angular_limit()
{
  Espfc::Control::PositionAngles angles;

  TEST_ASSERT_TRUE(
      Espfc::Control::PositionRoute::transform(
          {1.0f, 1.0f},
          0.0f,
          0.5f,
          group13eTestAxes(),
          angles));

  const float magnitude = std::sqrt(
      angles.roll * angles.roll +
      angles.pitch * angles.pitch);

  TEST_ASSERT_TRUE(
      magnitude <=
      Espfc::Control::PositionRoute::MAX_TILT_RAD +
          0.0001f);
}

void test_group13e_configured_angle_limit()
{
  Espfc::Control::PositionAngles angles;

  TEST_ASSERT_TRUE(
      Espfc::Control::PositionRoute::transform(
          {1.0f, 1.0f},
          0.0f,
          0.05f,
          group13eTestAxes(),
          angles));

  const float magnitude = std::sqrt(
      angles.roll * angles.roll +
      angles.pitch * angles.pitch);

  TEST_ASSERT_TRUE(magnitude <= 0.0501f);
}

void test_group13e_nan_heading()
{
  Espfc::Control::PositionAngles angles;

  TEST_ASSERT_FALSE(
      Espfc::Control::PositionRoute::transform(
          {1.0f, 0.0f},
          std::numeric_limits<float>::quiet_NaN(),
          0.5f,
          group13eTestAxes(),
          angles));

  TEST_ASSERT_FALSE(angles.valid);
}

void test_group13e_excessive_acceleration()
{
  Espfc::Control::PositionAngles angles;

  TEST_ASSERT_FALSE(
      Espfc::Control::PositionRoute::transform(
          {2.0f, 2.0f},
          0.0f,
          0.5f,
          group13eTestAxes(),
          angles));
}

void test_group13e_switch_release_frames()
{
  Espfc::Control::PositionRoute route;

  auto input = group13dInput();

  for (int i = 0; i < 50; ++i)
  {
    TEST_ASSERT_FALSE(
        route.update(
            input,
            1u,
            0.0f,
            0.5f,
            group13eTestAxes()));
  }

  TEST_ASSERT_FALSE(route.released());

  route.update(
      input, 2u, 0.0f, 0.5f,
      group13eTestAxes());

  TEST_ASSERT_FALSE(route.released());

  route.update(
      input, 3u, 0.0f, 0.5f,
      group13eTestAxes());

  TEST_ASSERT_TRUE(route.released());
}

void test_group13e_capture()
{
  Espfc::Control::PositionRoute route;

  auto input = group13dInput();

  group13eCapture(route, input);

  Espfc::Control::PositionAngles angles;

  TEST_ASSERT_TRUE(
      route.read(input.nowUs, angles));

  TEST_ASSERT_TRUE(angles.valid);

  TEST_ASSERT_FLOAT_WITHIN(
      0.0001f,
      0.0f,
      angles.roll);

  TEST_ASSERT_FLOAT_WITHIN(
      0.0001f,
      0.0f,
      angles.pitch);
}

void test_group13e_controller_route()
{
  Espfc::Control::PositionRoute route;

  auto input = group13dInput();

  group13eCapture(route, input);

  input.position.north = 2.5f;

  group13dAdvance(input);

  TEST_ASSERT_TRUE(
      route.update(
          input, 5u, 0.0f, 0.5f,
          group13eTestAxes()));

  Espfc::Control::PositionAngles angles;

  TEST_ASSERT_TRUE(
      route.read(input.nowUs, angles));

  TEST_ASSERT_TRUE(angles.pitch < 0.0f);
}

void test_group13e_gps_loss_latches()
{
  Espfc::Control::PositionRoute route;

  auto input = group13dInput();

  group13eCapture(route, input);

  input.navigationReady = false;

  TEST_ASSERT_FALSE(
      route.update(
          input, 5u, 0.0f, 0.5f,
          group13eTestAxes()));

  input.navigationReady = true;

  group13dAdvance(input);

  TEST_ASSERT_FALSE(
      route.update(
          input, 6u, 0.0f, 0.5f,
          group13eTestAxes()));

  TEST_ASSERT_FALSE(route.released());
}

void test_group13e_frame_change()
{
  Espfc::Control::PositionRoute route;

  auto input = group13dInput();

  group13eCapture(route, input);

  input.frameId = 2u;

  group13dAdvance(input);

  TEST_ASSERT_FALSE(
      route.update(
          input, 5u, 0.0f, 0.5f,
          group13eTestAxes()));

  TEST_ASSERT_FALSE(route.released());
}

void test_group13e_receiver_loss()
{
  Espfc::Control::PositionRoute route;

  auto input = group13dInput();

  group13eCapture(route, input);

  input.receiverReady = false;

  TEST_ASSERT_FALSE(
      route.update(
          input, 5u, 0.0f, 0.5f,
          group13eTestAxes()));

  TEST_ASSERT_FALSE(route.active(input.nowUs));
}

void test_group13e_heading_loss()
{
  Espfc::Control::PositionRoute route;

  auto input = group13dInput();

  group13eCapture(route, input);

  input.headingReady = false;

  TEST_ASSERT_FALSE(
      route.update(
          input, 5u, 0.0f, 0.5f,
          group13eTestAxes()));
}

void test_group13e_altitude_loss()
{
  Espfc::Control::PositionRoute route;

  auto input = group13dInput();

  group13eCapture(route, input);

  input.altitudeReady = false;

  TEST_ASSERT_FALSE(
      route.update(
          input, 5u, 0.0f, 0.5f,
          group13eTestAxes()));
}

void test_group13e_pilot_override()
{
  Espfc::Control::PositionRoute route;

  auto input = group13dInput();

  group13eCapture(route, input);

  input.pitchStick = 0.2f;

  TEST_ASSERT_FALSE(
      route.update(
          input, 5u, 0.0f, 0.5f,
          group13eTestAxes()));

  TEST_ASSERT_FALSE(route.released());
}

void test_group13e_stale_output()
{
  Espfc::Control::PositionRoute route;

  auto input = group13dInput();

  group13eCapture(route, input);

  Espfc::Control::PositionAngles angles;

  TEST_ASSERT_FALSE(
      route.read(
          input.nowUs + 500000u,
          angles));

  TEST_ASSERT_FALSE(angles.valid);
}

void test_group13e_route_reset()
{
  Espfc::Control::PositionRoute route;

  auto input = group13dInput();

  group13eCapture(route, input);

  route.reset();

  TEST_ASSERT_FALSE(route.active(input.nowUs));

  TEST_ASSERT_FALSE(route.released());

  Espfc::Control::PositionAngles angles;

  TEST_ASSERT_FALSE(
      route.read(input.nowUs, angles));
}

void test_group13e_diagnostics()
{
  Espfc::Control::PositionRoute route;

  auto input = group13dInput();

  input.position = {3.0f, 5.0f};

  group13eCapture(route, input);

  Espfc::Control::PositionHoldOutput output;

  TEST_ASSERT_TRUE(
      route.diagnostics(input.nowUs, output));

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      3.0f,
      output.target.north);

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      5.0f,
      output.target.east);
}

void test_group13e_model_route_locked()
{
  GpsSensorFixture f;

  Espfc::Control::PositionAngles angles;

  TEST_ASSERT_FALSE(
      f.model.updatePositionHold(
          1000000u,
          0.5f,
          angles));

  TEST_ASSERT_FALSE(angles.valid);

  TEST_ASSERT_FALSE(
      f.model.isModeActive(
          Espfc::MODE_POSITION_HOLD));
}
static void prepareGroup15Gps(
    GpsSensorFixture& f)
{
  auto& gps = f.model.state.gps;

  f.model.config.featureMask |= Espfc::FEATURE_GPS;

  gps.present = true;
  gps.diagnosticSampleSeen = true;
  gps.diagnosticRepeated = false;
  gps.diagnosticOutOfOrder = false;
  gps.diagnosticInvalidLlh = false;
  gps.diagnosticExpired = false;

  gps.fix = true;
  gps.fixType = 3;
  gps.numSats = 12;

  gps.lastMsgTs = 1000000u;
  gps.time = 123456u;

  gps.location.raw.lat = 123456789;
  gps.location.raw.lon = -123456789;
  gps.location.raw.height = 125000;

  gps.velocity.raw.groundSpeed = 1000;
  gps.velocity.raw.heading = 9000000;
}

static void test_group15_gps_disabled()
{
  GpsSensorFixture f;
  prepareGroup15Gps(f);

  Espfc::Telemetry::TelemetryCRSF telemetry(
      f.model, true);

  f.model.config.featureMask &= ~Espfc::FEATURE_GPS;

  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(
          Espfc::Telemetry::GpsSnapshotStatus::DISABLED),
      static_cast<uint8_t>(
          telemetry.gpsSnapshotStatus(1000000u)));
}

static void test_group15_no_receiver()
{
  GpsSensorFixture f;
  prepareGroup15Gps(f);

  Espfc::Telemetry::TelemetryCRSF telemetry(
      f.model, true);

  f.model.state.gps.present = false;

  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(
          Espfc::Telemetry::GpsSnapshotStatus::NO_RECEIVER),
      static_cast<uint8_t>(
          telemetry.gpsSnapshotStatus(1000000u)));
}

static void test_group15_no_sample()
{
  GpsSensorFixture f;
  prepareGroup15Gps(f);

  Espfc::Telemetry::TelemetryCRSF telemetry(
      f.model, true);

  f.model.state.gps.diagnosticSampleSeen = false;

  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(
          Espfc::Telemetry::GpsSnapshotStatus::NO_SAMPLE),
      static_cast<uint8_t>(
          telemetry.gpsSnapshotStatus(1000000u)));
}

static void test_group15_valid_sample()
{
  GpsSensorFixture f;
  prepareGroup15Gps(f);

  Espfc::Telemetry::TelemetryCRSF telemetry(
      f.model, true);

  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(
          Espfc::Telemetry::GpsSnapshotStatus::VALID),
      static_cast<uint8_t>(
          telemetry.gpsSnapshotStatus(1100000u)));
}

static void test_group15_stale_boundary()
{
  GpsSensorFixture f;
  prepareGroup15Gps(f);

  Espfc::Telemetry::TelemetryCRSF telemetry(
      f.model, true);

  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(
          Espfc::Telemetry::GpsSnapshotStatus::VALID),
      static_cast<uint8_t>(
          telemetry.gpsSnapshotStatus(2999999u)));

  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(
          Espfc::Telemetry::GpsSnapshotStatus::STALE),
      static_cast<uint8_t>(
          telemetry.gpsSnapshotStatus(3000000u)));
}

static void test_group15_expired_latch()
{
  GpsSensorFixture f;
  prepareGroup15Gps(f);

  Espfc::Telemetry::TelemetryCRSF telemetry(
      f.model, true);

  f.model.state.gps.diagnosticExpired = true;

  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(
          Espfc::Telemetry::GpsSnapshotStatus::STALE),
      static_cast<uint8_t>(
          telemetry.gpsSnapshotStatus(1000001u)));
}

static void test_group15_repeated_sample()
{
  GpsSensorFixture f;
  prepareGroup15Gps(f);

  Espfc::Telemetry::TelemetryCRSF telemetry(
      f.model, true);

  f.model.state.gps.diagnosticRepeated = true;

  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(
          Espfc::Telemetry::GpsSnapshotStatus::REPEATED),
      static_cast<uint8_t>(
          telemetry.gpsSnapshotStatus(1000000u)));
}

static void test_group15_out_of_order()
{
  GpsSensorFixture f;
  prepareGroup15Gps(f);

  Espfc::Telemetry::TelemetryCRSF telemetry(
      f.model, true);

  f.model.state.gps.diagnosticOutOfOrder = true;

  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(
          Espfc::Telemetry::GpsSnapshotStatus::OUT_OF_ORDER),
      static_cast<uint8_t>(
          telemetry.gpsSnapshotStatus(1000000u)));
}

static void test_group15_no_fix()
{
  GpsSensorFixture f;
  prepareGroup15Gps(f);

  Espfc::Telemetry::TelemetryCRSF telemetry(
      f.model, true);

  f.model.state.gps.fix = false;

  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(
          Espfc::Telemetry::GpsSnapshotStatus::NO_FIX),
      static_cast<uint8_t>(
          telemetry.gpsSnapshotStatus(1000000u)));
}

static void test_group15_invalid_coordinates()
{
  GpsSensorFixture f;
  prepareGroup15Gps(f);

  Espfc::Telemetry::TelemetryCRSF telemetry(
      f.model, true);

  f.model.state.gps.location.raw.lat = 900000001;

  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(
          Espfc::Telemetry::GpsSnapshotStatus::
              INVALID_COORDINATES),
      static_cast<uint8_t>(
          telemetry.gpsSnapshotStatus(1000000u)));
}

static void test_group15_time_wraparound()
{
  GpsSensorFixture f;
  prepareGroup15Gps(f);

  Espfc::Telemetry::TelemetryCRSF telemetry(
      f.model, true);

  f.model.state.gps.lastMsgTs = 0xFFFFFF00u;

  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(
          Espfc::Telemetry::GpsSnapshotStatus::VALID),
      static_cast<uint8_t>(
          telemetry.gpsSnapshotStatus(0x00000100u)));
}

static void test_group15_snapshot_encoding()
{
  GpsSensorFixture f;
  prepareGroup15Gps(f);

  Espfc::Telemetry::TelemetryCRSF telemetry(
      f.model, true);

  Espfc::Rc::CrsfMessage frame{};
  Espfc::Rc::CrsfMessage standard{};

  telemetry.gpsSnapshot(frame, 1100000u);
  telemetry.gps(standard);

  TEST_ASSERT_EQUAL_UINT8(
      Espfc::Rc::CRSF_FRAMETYPE_ESPFC_GPS_SNAPSHOT,
      frame.type);

  TEST_ASSERT_EQUAL_UINT8(27u, frame.size);

  TEST_ASSERT_EQUAL_UINT8(
      Espfc::Rc::CRSF_ADDRESS_CRSF_RECEIVER,
      frame.payload[0]);

  TEST_ASSERT_EQUAL_UINT8(
      Espfc::Rc::CRSF_ADDRESS_FLIGHT_CONTROLLER,
      frame.payload[1]);

  TEST_ASSERT_EQUAL_UINT8(1u, frame.payload[2]);

  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(
          Espfc::Telemetry::GpsSnapshotStatus::VALID),
      frame.payload[3]);

  TEST_ASSERT_EQUAL_UINT8(0x00u, frame.payload[4]);
  TEST_ASSERT_EQUAL_UINT8(0x01u, frame.payload[5]);
  TEST_ASSERT_EQUAL_UINT8(0xE2u, frame.payload[6]);
  TEST_ASSERT_EQUAL_UINT8(0x40u, frame.payload[7]);

  TEST_ASSERT_EQUAL_UINT8(0x00u, frame.payload[8]);
  TEST_ASSERT_EQUAL_UINT8(0x64u, frame.payload[9]);

  TEST_ASSERT_EQUAL_UINT8_ARRAY(
      standard.payload,
      frame.payload + 10,
      15u);

  TEST_ASSERT_EQUAL_UINT8(
      frame.crc(),
      frame.payload[frame.size - 2]);
}

static void test_group15_invalid_snapshot_has_no_position()
{
  GpsSensorFixture f;
  prepareGroup15Gps(f);

  Espfc::Telemetry::TelemetryCRSF telemetry(
      f.model, true);

  Espfc::Rc::CrsfMessage frame{};

  f.model.state.gps.fix = false;

  telemetry.gpsSnapshot(frame, 1100000u);

  TEST_ASSERT_EQUAL_UINT8(6u, frame.size);

  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(
          Espfc::Telemetry::GpsSnapshotStatus::NO_FIX),
      frame.payload[3]);

  TEST_ASSERT_EQUAL_UINT8(
      frame.crc(),
      frame.payload[frame.size - 2]);
}

static void test_group15_standard_gps_preserved()
{
  GpsSensorFixture f;
  prepareGroup15Gps(f);

  Espfc::Telemetry::TelemetryCRSF telemetry(
      f.model);

  Espfc::Rc::CrsfMessage frame{};

  telemetry.gps(frame);

  TEST_ASSERT_EQUAL_UINT8(
      Espfc::Rc::CRSF_FRAMETYPE_GPS,
      frame.type);

  TEST_ASSERT_EQUAL_UINT8(17u, frame.size);

  TEST_ASSERT_EQUAL_UINT8(12u, frame.payload[14]);

  TEST_ASSERT_EQUAL_UINT8(
      frame.crc(),
      frame.payload[frame.size - 2]);
}

static void test_group15_default_scheduler_disabled()
{
  GpsSensorFixture f;
  prepareGroup15Gps(f);

  Espfc::Telemetry::TelemetryCRSF telemetry(
      f.model);

  MockSerialStream stream;

  When(Method(ArduinoFake(), micros))
      .AlwaysReturn(1100000u);

  bool sawStandardGps = false;

  for (int i = 0; i < 20; ++i)
  {
    stream.data.clear();

    telemetry.process(stream);

    if (stream.data.size() < 4u)
    {
      continue;
    }

    TEST_ASSERT_TRUE(
        stream.data[2] !=
        Espfc::Rc::CRSF_FRAMETYPE_ESPFC_GPS_SNAPSHOT);

    if (stream.data[2] ==
        Espfc::Rc::CRSF_FRAMETYPE_GPS)
    {
      sawStandardGps = true;
    }
  }

  TEST_ASSERT_TRUE(sawStandardGps);
}

static void test_group15_snapshot_scheduler()
{
  GpsSensorFixture f;
  prepareGroup15Gps(f);

  Espfc::Telemetry::TelemetryCRSF telemetry(
      f.model, true);

  MockSerialStream stream;

  When(Method(ArduinoFake(), micros))
      .AlwaysReturn(1100000u);

  bool sawSnapshot = false;
  bool sawStandardGps = false;

  for (int i = 0; i < 20; ++i)
  {
    stream.data.clear();

    telemetry.process(stream);

    if (stream.data.size() < 4u)
    {
      continue;
    }

    if (stream.data[2] ==
        Espfc::Rc::CRSF_FRAMETYPE_ESPFC_GPS_SNAPSHOT)
    {
      sawSnapshot = true;

      TEST_ASSERT_EQUAL_UINT32(
          29u,
          static_cast<uint32_t>(stream.data.size()));
    }

    if (stream.data[2] ==
        Espfc::Rc::CRSF_FRAMETYPE_GPS)
    {
      sawStandardGps = true;
    }
  }

  TEST_ASSERT_TRUE(sawSnapshot);
  TEST_ASSERT_TRUE(sawStandardGps);
}

static void test_group15_serial_backpressure()
{
  GpsSensorFixture f;
  prepareGroup15Gps(f);

  Espfc::Telemetry::TelemetryCRSF telemetry(
      f.model, true);

  MockSerialStream stream;

  When(Method(ArduinoFake(), micros))
      .AlwaysReturn(1100000u);

  stream.space = 0;

  TEST_ASSERT_EQUAL_INT(
      0,
      telemetry.process(stream));

  TEST_ASSERT_TRUE(stream.data.empty());

  stream.space = 1024;

  TEST_ASSERT_EQUAL_INT(
      1,
      telemetry.process(stream));

  TEST_ASSERT_FALSE(stream.data.empty());
}
static void test_group17_no_home_at_startup()
{
  GpsSensorFixture f;

  const auto& gps = f.model.state.gps;

  TEST_ASSERT_FALSE(gps.homeSet);
  TEST_ASSERT_FALSE(gps.isHomeValid());

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(0u));

  TEST_ASSERT_FALSE(
      f.model.horizontalEstimateReady(0u));
}

static void test_group17_home_rejected_without_fix()
{
  GpsSensorFixture f;

  auto& gps = f.model.state.gps;

  gps.present = true;
  gps.fix = false;
  gps.fixType = 0;

  TEST_ASSERT_FALSE(f.model.setGpsHome());
  TEST_ASSERT_FALSE(f.model.setGpsHome(true));

  TEST_ASSERT_FALSE(gps.homeSet);
  TEST_ASSERT_FALSE(gps.isHomeValid());
}

static void test_group17_stored_home_does_not_restore_navigation()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  TEST_ASSERT_TRUE(f.model.setGpsHome());

  auto& gps = f.model.state.gps;

  TEST_ASSERT_TRUE(gps.homeSet);

  const uint32_t staleTime =
      gps.lastMsgTs + 500000u;

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(staleTime));

  TEST_ASSERT_FALSE(
      f.model.horizontalEstimateReady(staleTime));
}

static void test_group17_fix_loss_invalidates_home_use()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  TEST_ASSERT_TRUE(f.model.setGpsHome());

  auto& gps = f.model.state.gps;

  gps.fix = false;
  gps.fixType = 0;

  TEST_ASSERT_FALSE(gps.isHomeValid());

  TEST_ASSERT_FALSE(
      f.model.gpsDiagnosticReady(gps.lastMsgTs));

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(gps.lastMsgTs));

  TEST_ASSERT_FALSE(
      f.model.horizontalEstimateReady(gps.lastMsgTs));

  TEST_ASSERT_FALSE(f.model.setGpsHome(true));
}

static void test_group17_diagnostic_reset_invalidates_navigation()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  TEST_ASSERT_TRUE(f.model.setGpsHome());

  auto& gps = f.model.state.gps;

  gps.resetDiagnostics();

  TEST_ASSERT_FALSE(gps.present);
  TEST_ASSERT_FALSE(gps.fix);
  TEST_ASSERT_FALSE(gps.isHomeValid());

  TEST_ASSERT_FALSE(
      f.model.gpsDiagnosticReady(0u));

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(0u));

  TEST_ASSERT_FALSE(
      f.model.horizontalEstimateReady(0u));

  TEST_ASSERT_FALSE(f.model.setGpsHome());
  TEST_ASSERT_FALSE(f.model.setGpsHome(true));
}

static void test_group17_disabled_gps_blocks_navigation()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  TEST_ASSERT_TRUE(f.model.setGpsHome());

  const uint32_t now =
      f.model.state.gps.lastMsgTs;

  f.model.config.featureMask &=
      ~Espfc::FEATURE_GPS;

  TEST_ASSERT_FALSE(
      f.model.gpsDiagnosticReady(now));

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(now));

  TEST_ASSERT_FALSE(
      f.model.horizontalEstimateReady(now));

  TEST_ASSERT_FALSE(f.model.setGpsHome(true));
}

static void test_group17_position_axes_remain_locked()
{
  TEST_ASSERT_FALSE(
      Espfc::Control::POSITION_AXES.verified);

  TEST_ASSERT_FALSE(
      Espfc::Control::POSITION_AXES.valid());
}

static void test_group17_navigation_timeout_preserves_home()
{
  GpsSensorFixture f;

  auto pvt = group13bGoodPvt();

  group13bQualify(f, pvt);

  TEST_ASSERT_TRUE(f.model.setGpsHome());

  auto& gps = f.model.state.gps;

  const int32_t originalLatitude =
      gps.location.home.lat;

  const int32_t originalLongitude =
      gps.location.home.lon;

  const uint32_t expired =
      gps.lastMsgTs + 2000000u;

  When(Method(ArduinoFake(), micros))
      .AlwaysReturn(expired);

  TEST_ASSERT_FALSE(
      f.model.gpsDiagnosticReady(expired));

  TEST_ASSERT_FALSE(
      f.model.gpsNavigationReady(expired));

  TEST_ASSERT_FALSE(f.model.setGpsHome(true));

  TEST_ASSERT_EQUAL_INT32(
      originalLatitude,
      gps.location.home.lat);

  TEST_ASSERT_EQUAL_INT32(
      originalLongitude,
      gps.location.home.lon);
}
int main()
{
  UNITY_BEGIN();

  RUN_TEST(test_group17_no_home_at_startup);

  RUN_TEST(
      test_group17_home_rejected_without_fix);

  RUN_TEST(
      test_group17_stored_home_does_not_restore_navigation);

  RUN_TEST(
      test_group17_fix_loss_invalidates_home_use);

  RUN_TEST(
      test_group17_diagnostic_reset_invalidates_navigation);

  RUN_TEST(
      test_group17_disabled_gps_blocks_navigation);

  RUN_TEST(
      test_group17_position_axes_remain_locked);

  RUN_TEST(
      test_group17_navigation_timeout_preserves_home);

  RUN_TEST(test_group15_gps_disabled);
  RUN_TEST(test_group15_no_receiver);
  RUN_TEST(test_group15_no_sample);
  RUN_TEST(test_group15_valid_sample);
  RUN_TEST(test_group15_stale_boundary);
  RUN_TEST(test_group15_expired_latch);
  RUN_TEST(test_group15_repeated_sample);
  RUN_TEST(test_group15_out_of_order);
  RUN_TEST(test_group15_no_fix);
  RUN_TEST(test_group15_invalid_coordinates);
  RUN_TEST(test_group15_time_wraparound);
  RUN_TEST(test_group15_snapshot_encoding);
  RUN_TEST(test_group15_invalid_snapshot_has_no_position);
  RUN_TEST(test_group15_standard_gps_preserved);
  RUN_TEST(test_group15_default_scheduler_disabled);
  RUN_TEST(test_group15_snapshot_scheduler);
  RUN_TEST(test_group15_serial_backpressure);

  RUN_TEST(test_group13e_default_axes_locked);
  RUN_TEST(test_group13e_invalid_axis_sign);
  RUN_TEST(test_group13e_invalid_heading_offset);
  RUN_TEST(test_group13e_transform_north);
  RUN_TEST(test_group13e_transform_east);
  RUN_TEST(test_group13e_transform_yaw_90);
  RUN_TEST(test_group13e_transform_yaw_180);
  RUN_TEST(test_group13e_transform_yaw_negative_90);
  RUN_TEST(test_group13e_heading_offset);
  RUN_TEST(test_group13e_angular_limit);
  RUN_TEST(test_group13e_configured_angle_limit);
  RUN_TEST(test_group13e_nan_heading);
  RUN_TEST(test_group13e_excessive_acceleration);
  RUN_TEST(test_group13e_switch_release_frames);
  RUN_TEST(test_group13e_capture);
  RUN_TEST(test_group13e_controller_route);
  RUN_TEST(test_group13e_gps_loss_latches);
  RUN_TEST(test_group13e_frame_change);
  RUN_TEST(test_group13e_receiver_loss);
  RUN_TEST(test_group13e_heading_loss);
  RUN_TEST(test_group13e_altitude_loss);
  RUN_TEST(test_group13e_pilot_override);
  RUN_TEST(test_group13e_stale_output);
  RUN_TEST(test_group13e_route_reset);
  RUN_TEST(test_group13e_diagnostics);
  RUN_TEST(test_group13e_model_route_locked);
  RUN_TEST(test_group13d_initial_state);
  RUN_TEST(test_group13d_boot_request_blocked);
  RUN_TEST(test_group13d_capture_position);
  RUN_TEST(test_group13d_stationary_zero_output);
  RUN_TEST(test_group13d_north_error_direction);
  RUN_TEST(test_group13d_east_error_direction);
  RUN_TEST(test_group13d_position_deadband);
  RUN_TEST(test_group13d_velocity_damping);
  RUN_TEST(test_group13d_diagonal_velocity_limit);
  RUN_TEST(test_group13d_acceleration_limit);
  RUN_TEST(test_group13d_slew_limit);
  RUN_TEST(test_group13d_integral_accumulates);
  RUN_TEST(test_group13d_integral_limit);
  RUN_TEST(test_group13d_saturation_freezes_integral);
  RUN_TEST(test_group13d_duplicate_sample);
  RUN_TEST(test_group13d_stale_measurement);
  RUN_TEST(test_group13d_invalid_interval);
  RUN_TEST(test_group13d_backward_sample);
  RUN_TEST(test_group13d_timer_rollover);
  RUN_TEST(test_group13d_frame_change);
  RUN_TEST(test_group13d_zero_frame_rejected);
  RUN_TEST(test_group13d_excessive_error);
  RUN_TEST(test_group13d_fast_capture_rejected);
  RUN_TEST(test_group13d_saturated_capture_rejected);
  RUN_TEST(test_group13d_pilot_override);
  RUN_TEST(test_group13d_diagonal_override);
  RUN_TEST(test_group13d_invalid_stick);
  RUN_TEST(test_group13d_navigation_loss);
  RUN_TEST(test_group13d_heading_loss);
  RUN_TEST(test_group13d_altitude_loss);
  RUN_TEST(test_group13d_angle_loss);
  RUN_TEST(test_group13d_altitude_mode_loss);
  RUN_TEST(test_group13d_disarm_reset);
  RUN_TEST(test_group13d_failsafe);
  RUN_TEST(test_group13d_receiver_loss);
  RUN_TEST(test_group13d_invalid_release);
  RUN_TEST(test_group13d_manual_recovery);
  RUN_TEST(test_group13d_nan_position);
  RUN_TEST(test_group13d_infinite_velocity);
  RUN_TEST(test_group13d_invalid_read_clears_values);
  RUN_TEST(test_group13d_reset);
  RUN_TEST(test_group13d_five_hz);
  RUN_TEST(test_group13d_model_disarmed);
  RUN_TEST(test_group13d_model_gps_loss);

  RUN_TEST(test_distance_north);
  RUN_TEST(test_distance_zero_at_same_position);
  RUN_TEST(test_bearing_north);
  RUN_TEST(test_bearing_east);
  RUN_TEST(test_bearing_south);
  RUN_TEST(test_bearing_west);
  RUN_TEST(test_bearing_northeast);
  RUN_TEST(test_bearing_wraps_360);
  RUN_TEST(test_date_line_crossing_east_to_west);
  RUN_TEST(test_date_line_crossing_west_to_east);
  RUN_TEST(test_date_line_crossing_bearing);

  RUN_TEST(test_ubx_parse_ack_ack);
  RUN_TEST(test_ubx_parse_states);
  RUN_TEST(test_ubx_parse_empty_payload);
  RUN_TEST(test_ubx_parse_skip_garbage_before_sync);
  RUN_TEST(test_ubx_parse_bad_sync1);
  RUN_TEST(test_ubx_parse_bad_checksum);
  RUN_TEST(test_ubx_parse_length_too_big);
  RUN_TEST(test_ubx_parse_max_payload);
  RUN_TEST(test_ubx_parse_recover_after_bad_checksum);
  RUN_TEST(test_ubx_parse_consecutive_frames);

  RUN_TEST(test_nmea_parse_sentence);
  RUN_TEST(test_nmea_parse_states);
  RUN_TEST(test_nmea_parse_skip_garbage_before_start);
  RUN_TEST(test_nmea_parse_lf_only_resets_payload);
  RUN_TEST(test_nmea_parse_consecutive_sentences);
  RUN_TEST(test_nmea_parse_payload_overflow);

  RUN_TEST(test_gps_sensor_nav_sat_complete);
  RUN_TEST(test_gps_sensor_nav_sat_fewer_records_than_num_svs);
  RUN_TEST(test_gps_sensor_nav_sat_clamped_to_sat_max);
  RUN_TEST(test_gps_sensor_nav_sat_short_header_ignored);
  RUN_TEST(test_gps_sensor_cfg_val_get_reads_key_after_header);
  RUN_TEST(test_gps_sensor_cfg_val_get_other_key_is_ignored);
  RUN_TEST(test_gps_sensor_cfg_val_get_key_at_wrong_offset_is_ignored);
  RUN_TEST(test_gps_sensor_cfg_val_get_short_payload_is_ignored);
  RUN_TEST(test_gps_sensor_nav_pvt_complete);
  RUN_TEST(test_group13_gps_diagnostic_age);
  RUN_TEST(test_group13_gps_diagnostic_coordinates);
  RUN_TEST(test_group13_gps_repeated_measurement);
  RUN_TEST(test_group13_gps_feature_disabled);
  RUN_TEST(test_group13_gps_diagnostic_reset);
  RUN_TEST(test_group13_m8_protocol_reporting);
  RUN_TEST(test_group13b_initial_state);
  RUN_TEST(test_group13b_requires_consecutive_samples);
  RUN_TEST(test_group13b_navigation_timeout_boundary);
  RUN_TEST(test_group13b_expiry_latches);
  RUN_TEST(test_group13b_duplicate_does_not_refresh);
  RUN_TEST(test_group13b_out_of_order_rejected);
  RUN_TEST(test_group13b_invalid_week_time);
  RUN_TEST(test_group13b_gps_week_rollover);
  RUN_TEST(test_group13b_micros_rollover);
  RUN_TEST(test_group13b_horizontal_accuracy_limits);
  RUN_TEST(test_group13b_speed_accuracy_limits);
  RUN_TEST(test_group13b_minimum_satellites);
  RUN_TEST(test_group13b_invalid_fix);
  RUN_TEST(test_group13b_invalid_coordinates);
  RUN_TEST(test_group13b_position_jump);
  RUN_TEST(test_group13b_small_movement_accepted);
  RUN_TEST(test_group13b_date_line_crossing);
  RUN_TEST(test_group13b_quality_loss_and_recovery);
  RUN_TEST(test_group13b_stale_recovery);
  RUN_TEST(test_group13b_home_requires_navigation);
  RUN_TEST(test_group13b_home_lock);
  RUN_TEST(test_group13b_stale_home_rejected);
  RUN_TEST(test_group13b_feature_disabled);
  RUN_TEST(test_group13b_receiver_loss);
  RUN_TEST(test_group13b_arming_flag);
  RUN_TEST(test_group13b_navigation_reset);
  RUN_TEST(test_group13b_recovery_after_duplicate);
  RUN_TEST(test_group13b_forward_epoch_jump);
  RUN_TEST(test_group13b_jump_recovery);
  RUN_TEST(test_group13b_counter_saturation);
  RUN_TEST(test_group13c_initial_state);
  RUN_TEST(test_group13c_origin_initialization);
  RUN_TEST(test_group13c_qualification);
  RUN_TEST(test_group13c_north_projection);
  RUN_TEST(test_group13c_east_projection);
  RUN_TEST(test_group13c_south_west_projection);
  RUN_TEST(test_group13c_latitude_scaling);
  RUN_TEST(test_group13c_date_line_east);
  RUN_TEST(test_group13c_date_line_west);
  RUN_TEST(test_group13c_velocity_units);
  RUN_TEST(test_group13c_velocity_filter);
  RUN_TEST(test_group13c_stationary_position);
  RUN_TEST(test_group13c_constant_north_velocity);
  RUN_TEST(test_group13c_position_correction);
  RUN_TEST(test_group13c_invalid_latitude);
  RUN_TEST(test_group13c_invalid_longitude);
  RUN_TEST(test_group13c_polar_limit);
  RUN_TEST(test_group13c_excessive_velocity);
  RUN_TEST(test_group13c_diagonal_velocity_limit);
  RUN_TEST(test_group13c_duplicate_epoch);
  RUN_TEST(test_group13c_backward_epoch);
  RUN_TEST(test_group13c_short_interval);
  RUN_TEST(test_group13c_epoch_gap);
  RUN_TEST(test_group13c_week_rollover);
  RUN_TEST(test_group13c_micros_rollover);
  RUN_TEST(test_group13c_timeout_boundary);
  RUN_TEST(test_group13c_innovation_rejection);
  RUN_TEST(test_group13c_radius_limit);
  RUN_TEST(test_group13c_new_frame_after_loss);
  RUN_TEST(test_group13c_reset_preserves_frame_identity);
  RUN_TEST(test_group13c_gps_integration);
  RUN_TEST(test_group13c_gps_quality_loss);
  RUN_TEST(test_group13c_gps_duplicate_invalidates);
  RUN_TEST(test_group13c_read_estimate);
  RUN_TEST(test_group13c_read_invalid_clears_output);
  RUN_TEST(test_group13c_home_independence);
  RUN_TEST(test_group13c_feature_disabled);
  RUN_TEST(test_group13c_five_hz_operation);
  RUN_TEST(test_gps_sensor_nav_pvt_short_payload_is_ignored);
  RUN_TEST(test_gps_sensor_mon_ver_detects_hardware);
  RUN_TEST(test_gps_sensor_mon_ver_short_payload_is_ignored);

  return UNITY_END();
}
