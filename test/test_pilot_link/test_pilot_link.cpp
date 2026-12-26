#include "Rc/PilotCrsf.hpp"
#include "Rc/PilotReceiver.hpp"
#include "Rc/PilotTransmitter.hpp"

#include <unity.h>

using namespace Espfc::Rc::PilotLink;

static StickCalibration calibration()
{
  const AxisCalibration axis{100, 2000, 3900, 20, false};

  return {axis, axis, axis, axis};
}

static StickSamples neutral()
{
  StickSamples raw{};

  raw.roll = 2000;
  raw.pitch = 2000;
  raw.throttle = 100;
  raw.yaw = 2000;

  return raw;
}

void test_pilot_axis_endpoints()
{
  const auto axis = calibration().roll;
  uint16_t output = 0;

  TEST_ASSERT_TRUE(axis.convert(100, output));
  TEST_ASSERT_EQUAL_UINT16(1000, output);

  TEST_ASSERT_TRUE(axis.convert(2000, output));
  TEST_ASSERT_EQUAL_UINT16(1500, output);

  TEST_ASSERT_TRUE(axis.convert(3900, output));
  TEST_ASSERT_EQUAL_UINT16(2000, output);
}

void test_pilot_invalid_calibration()
{
  AxisCalibration axis{};
  uint16_t output = 0;

  TEST_ASSERT_FALSE(axis.convert(2000, output));

  axis = {100, 2000, 3900, 2000, false};

  TEST_ASSERT_FALSE(axis.valid());
}

void test_pilot_arm_high_at_startup()
{
  PilotTransmitter tx(calibration());
  auto raw = neutral();
  Controls controls{};

  raw.arm = true;

  TEST_ASSERT_TRUE(tx.sample(raw, controls));
  TEST_ASSERT_FALSE(controls.flags & ARM);

  raw.arm = false;
  TEST_ASSERT_TRUE(tx.sample(raw, controls));

  raw.arm = true;
  TEST_ASSERT_TRUE(tx.sample(raw, controls));
  TEST_ASSERT_TRUE(controls.flags & ARM);
}

void test_pilot_high_throttle_arm_rejected()
{
  PilotTransmitter tx(calibration());
  auto raw = neutral();
  Controls controls{};

  TEST_ASSERT_TRUE(tx.sample(raw, controls));

  raw.arm = true;
  raw.throttle = 2000;

  TEST_ASSERT_TRUE(tx.sample(raw, controls));
  TEST_ASSERT_FALSE(controls.flags & ARM);

  raw.throttle = 100;

  TEST_ASSERT_TRUE(tx.sample(raw, controls));
  TEST_ASSERT_FALSE(controls.flags & ARM);
}

void test_pilot_emergency_overrides_arm()
{
  PilotTransmitter tx(calibration());
  auto raw = neutral();
  Controls controls{};

  TEST_ASSERT_TRUE(tx.sample(raw, controls));

  raw.arm = true;
  TEST_ASSERT_TRUE(tx.sample(raw, controls));
  TEST_ASSERT_TRUE(controls.flags & ARM);

  raw.emergency = true;

  TEST_ASSERT_TRUE(tx.sample(raw, controls));
  TEST_ASSERT_TRUE(controls.flags & EMERGENCY);
  TEST_ASSERT_FALSE(controls.flags & ARM);
  TEST_ASSERT_EQUAL_UINT16(1000, controls.throttle);
}

void test_pilot_command_roundtrip()
{
  Controls source{};
  source.roll = 1750;
  source.pitch = 1250;
  source.throttle = 1300;
  source.yaw = 1600;
  source.flags = ARM | ANGLE;

  Command packet{};
  Controls result{};
  uint64_t token = 0;

  TEST_ASSERT_TRUE(makeCommand(123, source, packet));

  TEST_ASSERT_TRUE(
      readCommand(packet.data(), packet.size(), token, result));

  TEST_ASSERT_TRUE(token == 123);
  TEST_ASSERT_EQUAL_UINT16(source.roll, result.roll);
  TEST_ASSERT_EQUAL_UINT16(source.pitch, result.pitch);
  TEST_ASSERT_EQUAL_UINT16(source.throttle, result.throttle);
  TEST_ASSERT_EQUAL_UINT16(source.yaw, result.yaw);
  TEST_ASSERT_EQUAL_UINT8(source.flags, result.flags);
}

void test_pilot_corrupted_packet_rejected()
{
  Controls controls{};
  Command packet{};
  uint64_t token = 0;

  TEST_ASSERT_TRUE(makeCommand(123, controls, packet));

  packet[12] ^= 0x01;

  TEST_ASSERT_FALSE(
      readCommand(packet.data(), packet.size(), token, controls));

  TEST_ASSERT_FALSE(
      readCommand(packet.data(), packet.size() - 1, token, controls));
}

void test_pilot_duplicate_rejected()
{
  PilotReceiver receiver;
  Poll poll{};
  Command packet{};
  Controls controls{};
  uint64_t token = 0;

  TEST_ASSERT_TRUE(receiver.begin(100, 50000, 200000));
  TEST_ASSERT_TRUE(receiver.request(1000, poll));

  TEST_ASSERT_TRUE(
      readPoll(poll.data(), poll.size(), token));

  TEST_ASSERT_TRUE(makeCommand(token, controls, packet));

  TEST_ASSERT_TRUE(
      receiver.receive(packet.data(), packet.size(), 2000, controls));

  TEST_ASSERT_FALSE(
      receiver.receive(packet.data(), packet.size(), 3000, controls));

  TEST_ASSERT_EQUAL_UINT32(1, receiver.statistics().accepted);
}

void test_pilot_late_reply_rejected()
{
  PilotReceiver receiver;
  Poll poll{};
  Command packet{};
  Controls controls{};
  uint64_t token = 0;

  TEST_ASSERT_TRUE(receiver.begin(100, 50000, 200000));
  TEST_ASSERT_TRUE(receiver.request(1000, poll));
  TEST_ASSERT_TRUE(readPoll(poll.data(), poll.size(), token));
  TEST_ASSERT_TRUE(makeCommand(token, controls, packet));

  TEST_ASSERT_FALSE(
      receiver.receive(packet.data(), packet.size(), 51000, controls));

  TEST_ASSERT_FALSE(receiver.connected(51000));
  TEST_ASSERT_EQUAL_UINT32(1, receiver.statistics().expired);
}

void test_pilot_timer_rollover()
{
  PilotReceiver receiver;
  Poll poll{};
  Command packet{};
  Controls controls{};
  uint64_t token = 0;

  const uint32_t start = 0u - 10000u;

  TEST_ASSERT_TRUE(receiver.begin(100, 50000, 200000));
  TEST_ASSERT_TRUE(receiver.request(start, poll));
  TEST_ASSERT_TRUE(readPoll(poll.data(), poll.size(), token));
  TEST_ASSERT_TRUE(makeCommand(token, controls, packet));

  TEST_ASSERT_TRUE(
      receiver.receive(packet.data(), packet.size(), 1000, controls));

  TEST_ASSERT_TRUE(receiver.connected(200999));
  TEST_ASSERT_FALSE(receiver.connected(201000));
}

void test_pilot_crsf_frame_format()
{
  Controls controls{};

  const auto frame = makeCrsfFrame(controls);

  TEST_ASSERT_EQUAL_UINT8(0xc8, frame[0]);
  TEST_ASSERT_EQUAL_UINT8(24, frame[1]);
  TEST_ASSERT_EQUAL_UINT8(0x16, frame[2]);

  TEST_ASSERT_EQUAL_UINT8(
      crsfCrc(frame.data() + 2, 23),
      frame[25]);

  TEST_ASSERT_EQUAL_UINT16(192, channelTicks(1000));
  TEST_ASSERT_EQUAL_UINT16(992, channelTicks(1500));
  TEST_ASSERT_EQUAL_UINT16(1792, channelTicks(2000));
}

int main(int argc, char** argv)
{
  UNITY_BEGIN();

  RUN_TEST(test_pilot_axis_endpoints);
  RUN_TEST(test_pilot_invalid_calibration);
  RUN_TEST(test_pilot_arm_high_at_startup);
  RUN_TEST(test_pilot_high_throttle_arm_rejected);
  RUN_TEST(test_pilot_emergency_overrides_arm);
  RUN_TEST(test_pilot_command_roundtrip);
  RUN_TEST(test_pilot_corrupted_packet_rejected);
  RUN_TEST(test_pilot_duplicate_rejected);
  RUN_TEST(test_pilot_late_reply_rejected);
  RUN_TEST(test_pilot_timer_rollover);
  RUN_TEST(test_pilot_crsf_frame_format);

  return UNITY_END();
}
