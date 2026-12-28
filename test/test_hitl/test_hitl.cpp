#include "Simulation/HitlProtocol.hpp"
#include "Simulation/HitlSession.hpp"
#include "Simulation/HitlPid.hpp"

#include <unity.h>
#include <cstdint>

using namespace Espfc::Simulation;
using Espfc::FC_PID_ALT;
using Espfc::FC_PID_ITEM_COUNT;
using Espfc::FC_PID_PITCH;
using Espfc::FC_PID_POS;
using Espfc::FC_PID_ROLL;
using Espfc::PidConfig;

static SensorFrame makeSensor(
    uint32_t sequence = 0,
    uint32_t time = 0)
{
  SensorFrame frame{};

  frame.magic = SENSOR_MAGIC;
  frame.version = PROTOCOL_VERSION;
  frame.validity = REQUIRED_VALIDITY;
  frame.sequence = sequence;
  frame.simulationTimeUs = time;

  frame.accel[2] = 2048;
  frame.mag[0] = 250;
  frame.mag[2] = 400;

  frame.pressurePa = 101325;
  frame.temperatureCentiC = 2500;

  frame.rc[0] = 1500;
  frame.rc[1] = 1500;
  frame.rc[2] = 1000;
  frame.rc[3] = 1500;
  frame.rc[4] = 1000;
  frame.rc[5] = 1000;

  frame.crc = sensorCrc(frame);

  return frame;
}

static HitlSession::Result feed(
    HitlSession& session,
    const SensorFrame& input,
    uint32_t now,
    SensorFrame& output)
{
  const auto* data =
      reinterpret_cast<const uint8_t*>(&input);

  auto result = HitlSession::Result::Pending;

  for (size_t i = 0; i < sizeof(input); ++i)
  {
    result = session.push(data[i], now, output);

    if (result == HitlSession::Result::Fault)
    {
      return result;
    }
  }

  return result;
}

void test_packet_sizes()
{
  TEST_ASSERT_EQUAL_UINT32(50, sizeof(SensorFrame));
  TEST_ASSERT_EQUAL_UINT32(22, sizeof(MotorFrame));
}

void test_crc_reference()
{
  const uint8_t data[] = {
      '1', '2', '3', '4', '5',
      '6', '7', '8', '9'
  };

  TEST_ASSERT_EQUAL_HEX16(
      0x29B1,
      crc16(data, sizeof(data)));
}

void test_valid_sensor()
{
  auto frame = makeSensor();

  TEST_ASSERT_TRUE(validSensorFrame(frame));
}

void test_corrupted_sensor()
{
  auto frame = makeSensor();

  frame.gyro[0] = 100;

  TEST_ASSERT_FALSE(validSensorFrame(frame));
}

void test_bad_version()
{
  auto frame = makeSensor();

  frame.version = 2;
  frame.crc = sensorCrc(frame);

  TEST_ASSERT_FALSE(validSensorFrame(frame));
}

void test_missing_sensor_validity()
{
  auto frame = makeSensor();

  frame.validity &= ~SENSOR_VALID_GYRO;
  frame.crc = sensorCrc(frame);

  TEST_ASSERT_FALSE(validSensorFrame(frame));
}

void test_invalid_pressure()
{
  auto frame = makeSensor();

  frame.pressurePa = 120000;
  frame.crc = sensorCrc(frame);

  TEST_ASSERT_FALSE(validSensorFrame(frame));
}

void test_invalid_temperature()
{
  auto frame = makeSensor();

  frame.temperatureCentiC = 9000;
  frame.crc = sensorCrc(frame);

  TEST_ASSERT_FALSE(validSensorFrame(frame));
}

void test_invalid_receiver()
{
  auto frame = makeSensor();

  frame.rc[2] = 3000;
  frame.crc = sensorCrc(frame);

  TEST_ASSERT_FALSE(validSensorFrame(frame));
}

void test_zero_magnetic_vector()
{
  auto frame = makeSensor();

  frame.mag[0] = 0;
  frame.mag[1] = 0;
  frame.mag[2] = 0;
  frame.crc = sensorCrc(frame);

  TEST_ASSERT_FALSE(validSensorFrame(frame));
}

void test_startup_rejects_armed_switch()
{
  HitlSession session;
  SensorFrame result{};

  auto frame = makeSensor();

  frame.rc[4] = 2000;
  frame.crc = sensorCrc(frame);

  TEST_ASSERT_TRUE(
      feed(session, frame, 1000, result) ==
      HitlSession::Result::Rejected);

  TEST_ASSERT_TRUE(
      session.state() == HitlSession::State::Waiting);
}

void test_startup_rejects_high_throttle()
{
  HitlSession session;
  SensorFrame result{};

  auto frame = makeSensor();

  frame.rc[2] = 1500;
  frame.crc = sensorCrc(frame);

  TEST_ASSERT_TRUE(
      feed(session, frame, 1000, result) ==
      HitlSession::Result::Rejected);
}

void test_normal_sequence()
{
  HitlSession session;
  SensorFrame result{};

  TEST_ASSERT_TRUE(
      feed(session, makeSensor(), 1000, result) ==
      HitlSession::Result::Accepted);

  TEST_ASSERT_TRUE(
      feed(session,
           makeSensor(1, 4000),
           5000,
           result) ==
      HitlSession::Result::Accepted);

  TEST_ASSERT_EQUAL_UINT32(1, result.sequence);
}

void test_duplicate_sequence_fault()
{
  HitlSession session;
  SensorFrame result{};

  feed(session, makeSensor(), 1000, result);

  TEST_ASSERT_TRUE(
      feed(session, makeSensor(), 5000, result) ==
      HitlSession::Result::Fault);
}

void test_missing_sequence_fault()
{
  HitlSession session;
  SensorFrame result{};

  feed(session, makeSensor(), 1000, result);

  TEST_ASSERT_TRUE(
      feed(session,
           makeSensor(2, 8000),
           5000,
           result) ==
      HitlSession::Result::Fault);
}

void test_wrong_simulation_time()
{
  HitlSession session;
  SensorFrame result{};

  feed(session, makeSensor(), 1000, result);

  TEST_ASSERT_TRUE(
      feed(session,
           makeSensor(1, 8000),
           5000,
           result) ==
      HitlSession::Result::Fault);
}

void test_excessively_fast_frame()
{
  HitlSession session;
  SensorFrame result{};

  feed(session, makeSensor(), 1000, result);

  TEST_ASSERT_TRUE(
      feed(session,
           makeSensor(1, 4000),
           2000,
           result) ==
      HitlSession::Result::Fault);
}

void test_timeout_boundary()
{
  HitlSession session;
  SensorFrame result{};

  feed(session, makeSensor(), 1000, result);

  TEST_ASSERT_FALSE(session.expired(12999));
  TEST_ASSERT_TRUE(session.expired(13000));
}

void test_timer_rollover()
{
  HitlSession session;
  SensorFrame result{};

  constexpr uint32_t start = 0xFFFFFF00u;

  feed(session, makeSensor(), start, result);

  TEST_ASSERT_FALSE(session.expired(start + 4000u));

  TEST_ASSERT_TRUE(
      session.expired(start + TIMEOUT_US));
}

void test_fault_is_latched()
{
  HitlSession session;
  SensorFrame result{};

  feed(session, makeSensor(), 1000, result);

  session.fault();

  TEST_ASSERT_TRUE(
      feed(session,
           makeSensor(1, 4000),
           5000,
           result) ==
      HitlSession::Result::Fault);

  TEST_ASSERT_TRUE(
      session.state() == HitlSession::State::Fault);
}

void test_corruption_during_running_faults()
{
  HitlSession session;
  SensorFrame result{};

  feed(session, makeSensor(), 1000, result);

  auto frame = makeSensor(1, 4000);
  frame.crc ^= 1;

  TEST_ASSERT_TRUE(
      feed(session, frame, 5000, result) ==
      HitlSession::Result::Fault);
}

void test_parser_skips_noise()
{
  HitlSession session;
  SensorFrame output{};

  session.push(0xFF, 1000, output);
  session.push(0x31, 1000, output);
  session.push(0x00, 1000, output);

  TEST_ASSERT_TRUE(
      feed(session, makeSensor(), 1000, output) ==
      HitlSession::Result::Accepted);
}

void test_fault_motor_output()
{
  const auto frame = stoppedFrame(10, 5000, true);

  TEST_ASSERT_TRUE(validMotorFrame(frame));
  TEST_ASSERT_EQUAL_UINT8(FLAG_FAULT, frame.flags);

  for (size_t i = 0; i < 4; ++i)
  {
    TEST_ASSERT_EQUAL_UINT16(1000, frame.motorUs[i]);
  }
}

void test_disarmed_motor_rejects_thrust()
{
  auto frame = stoppedFrame(1, 4000, false);

  frame.flags = FLAG_VALID;
  frame.motorUs[0] = 1500;
  frame.crc = motorCrc(frame);

  TEST_ASSERT_FALSE(validMotorFrame(frame));
}

void test_motor_rejects_conflicting_flags()
{
  auto frame = stoppedFrame(1, 4000, false);

  frame.flags = FLAG_VALID | FLAG_ARMED | FLAG_FAULT;
  frame.crc = motorCrc(frame);

  TEST_ASSERT_FALSE(validMotorFrame(frame));
}

void test_armed_motor_range()
{
  auto frame = stoppedFrame(1, 4000, false);

  frame.flags = FLAG_VALID | FLAG_ARMED;
  frame.motorUs[0] = 1500;
  frame.crc = motorCrc(frame);

  TEST_ASSERT_TRUE(validMotorFrame(frame));

  frame.motorUs[0] = 2100;
  frame.crc = motorCrc(frame);

  TEST_ASSERT_FALSE(validMotorFrame(frame));
}

static PidFrame makePidRequest()
{
  PidFrame request{};

  request.magic = PID_MAGIC;
  request.version = PID_VERSION;
  request.command = PID_APPLY;

  request.gains[FC_PID_ROLL][0] = 45;
  request.gains[FC_PID_ROLL][1] = 80;
  request.gains[FC_PID_ROLL][2] = 24;

  request.crc = pidCrc(request);

  return request;
}

void test_hitl_pid_packet_size()
{
  TEST_ASSERT_EQUAL_UINT32(
      36,
      sizeof(PidFrame));
}

void test_hitl_pid_valid()
{
  const auto request = makePidRequest();

  TEST_ASSERT_TRUE(
      validPidFrame(request));
}

void test_hitl_pid_bad_crc()
{
  auto request = makePidRequest();

  request.gains[0][0] ^= 1;

  TEST_ASSERT_FALSE(
      validPidFrame(request));
}

void test_hitl_pid_bad_range()
{
  auto request = makePidRequest();

  request.gains[0][0] = 251;

  request.crc = pidCrc(request);

  TEST_ASSERT_FALSE(
      validPidFrame(request));
}

void test_hitl_pid_apply()
{
  PidConfig gains[FC_PID_ITEM_COUNT]{};

  gains[FC_PID_ROLL].F = 88;

  auto request = makePidRequest();

  TEST_ASSERT_TRUE(
      applyPid(gains, request));

  TEST_ASSERT_EQUAL_UINT8(
      45,
      gains[FC_PID_ROLL].P);

  TEST_ASSERT_EQUAL_UINT8(
      80,
      gains[FC_PID_ROLL].I);

  TEST_ASSERT_EQUAL_UINT8(
      24,
      gains[FC_PID_ROLL].D);

  TEST_ASSERT_EQUAL_INT16(
      88,
      gains[FC_PID_ROLL].F);
}

void test_hitl_pid_readonly_rejected()
{
  PidConfig gains[FC_PID_ITEM_COUNT]{};

  auto request = makePidRequest();

  request.gains[FC_PID_POS][0] = 50;

  request.crc = pidCrc(request);

  TEST_ASSERT_FALSE(
      applyPid(gains, request));

  TEST_ASSERT_EQUAL_UINT8(
      0,
      gains[FC_PID_ROLL].P);
}

void test_hitl_pid_altitude_i_rejected()
{
  PidConfig gains[FC_PID_ITEM_COUNT]{};

  auto request = makePidRequest();

  request.gains[FC_PID_ALT][1] = 10;

  request.crc = pidCrc(request);

  TEST_ASSERT_FALSE(
      applyPid(gains, request));
}

void test_hitl_pid_readback()
{
  PidConfig gains[FC_PID_ITEM_COUNT]{};

  gains[FC_PID_PITCH].P = 47;
  gains[FC_PID_PITCH].I = 84;
  gains[FC_PID_PITCH].D = 27;

  PidFrame response{};

  exportPid(gains, response);

  TEST_ASSERT_EQUAL_UINT8(
      PID_RESPONSE,
      response.command);

  TEST_ASSERT_EQUAL_UINT8(
      47,
      response.gains[FC_PID_PITCH][0]);

  TEST_ASSERT_EQUAL_UINT16(
      pidCrc(response),
      response.crc);
}

int main(int argc, char** argv)
{
  UNITY_BEGIN();

  RUN_TEST(test_packet_sizes);
  RUN_TEST(test_crc_reference);
  RUN_TEST(test_valid_sensor);
  RUN_TEST(test_corrupted_sensor);
  RUN_TEST(test_bad_version);
  RUN_TEST(test_missing_sensor_validity);
  RUN_TEST(test_invalid_pressure);
  RUN_TEST(test_invalid_temperature);
  RUN_TEST(test_invalid_receiver);
  RUN_TEST(test_zero_magnetic_vector);
  RUN_TEST(test_startup_rejects_armed_switch);
  RUN_TEST(test_startup_rejects_high_throttle);
  RUN_TEST(test_normal_sequence);
  RUN_TEST(test_duplicate_sequence_fault);
  RUN_TEST(test_missing_sequence_fault);
  RUN_TEST(test_wrong_simulation_time);
  RUN_TEST(test_excessively_fast_frame);
  RUN_TEST(test_timeout_boundary);
  RUN_TEST(test_timer_rollover);
  RUN_TEST(test_fault_is_latched);
  RUN_TEST(test_corruption_during_running_faults);
  RUN_TEST(test_parser_skips_noise);
  RUN_TEST(test_fault_motor_output);
  RUN_TEST(test_disarmed_motor_rejects_thrust);
  RUN_TEST(test_motor_rejects_conflicting_flags);
  RUN_TEST(test_armed_motor_range);
  RUN_TEST(test_hitl_pid_packet_size);
  RUN_TEST(test_hitl_pid_valid);
  RUN_TEST(test_hitl_pid_bad_crc);
  RUN_TEST(test_hitl_pid_bad_range);
  RUN_TEST(test_hitl_pid_apply);
  RUN_TEST(test_hitl_pid_readonly_rejected);
  RUN_TEST(test_hitl_pid_altitude_i_rejected);
  RUN_TEST(test_hitl_pid_readback);

  return UNITY_END();
}
