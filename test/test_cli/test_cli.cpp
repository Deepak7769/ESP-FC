#include "Utils/HorizontalEstimator.hpp"
#include <Connect/Cli.hpp>
#include <Hal/Ble.hpp>
#include <Stream/Printer.hpp>
#include <ArduinoFake.h>
#include <cstring>
#include <string>
#include <unity.h>

using namespace fakeit;

using Cli = Espfc::Connect::Cli;
using CliCmd = Espfc::CliCmd;
using Model = Espfc::Model;

class StreamMock : public Espfc::Stream::Writable
{
public:
  StreamMock(): _buffer("") {}
  size_t write(uint8_t c) override
  {
    _buffer += static_cast<char>(c);
    return 1;
  }
  size_t write(const uint8_t* buffer, size_t size) override
  {
    _buffer.append(reinterpret_cast<const char*>(buffer), size);
    return size;
  }
  int availableForWrite() override
  {
    return 0;
  }
  void flush() override
  {
    _buffer.clear();
  }
  bool isTxFifoEmpty() override
  {
    return true;
  }
  const char* c_str() const
  {
    return _buffer.c_str();
  }
  std::string str() const
  {
    return _buffer;
  }

private:
  std::string _buffer;
};

static StreamMock stream;
static Espfc::Stream::Printer printer{stream};

void setUp(void)
{
  ArduinoFakeReset();
  When(Method(ArduinoFake(), millis)).AlwaysReturn(1000UL);
  stream.flush();
}

void tearDown(void)
{
  stream.flush();
}

void test_cli_init()
{
  Model model;
  Cli cli{model};
  TEST_ASSERT_FALSE(cli._active);
  TEST_ASSERT_FALSE(cli._interactive);
  TEST_ASSERT_NOT_NULL(cli._params);
}

void test_cli_not_enter_interactive()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('h', cmd, printer);
  TEST_ASSERT_FALSE(cli._active);
  TEST_ASSERT_FALSE(cli._interactive);

  TEST_ASSERT_EQUAL(0, cmd.index);
  TEST_ASSERT_EQUAL(0, cmd.buff[cmd.index]);
}

void test_cli_enter_leave_non_interactive()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process(0x02, cmd, printer);
  TEST_ASSERT_TRUE(cli._active);
  TEST_ASSERT_FALSE(cli._interactive);

  cli.process(0x03, cmd, printer);
  TEST_ASSERT_FALSE(cli._active);
  TEST_ASSERT_FALSE(cli._interactive);

  auto result = stream.str();
  TEST_ASSERT_EQUAL(2, result.length());
  TEST_ASSERT_EQUAL(0x02, result[0]);
  TEST_ASSERT_EQUAL(0x03, result[1]);
}

void test_cli_configurator_handshake()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);
  TEST_ASSERT_TRUE(cli._active);
  TEST_ASSERT_TRUE(cli._interactive);

  TEST_ASSERT_EQUAL(0, cmd.index);
  TEST_ASSERT_EQUAL(0, cmd.buff[cmd.index]);

  auto result = stream.str();
  TEST_ASSERT_NOT_EQUAL(0, result.length());
  TEST_ASSERT_TRUE(result.find("Entering CLI Mode") != std::string::npos);

  stream.flush();

  // CTRL-D (0x04) is used to exit CLI mode
  cli.process(0x04, cmd, printer);
  TEST_ASSERT_FALSE(cli._active);
  TEST_ASSERT_FALSE(cli._interactive);

  result = stream.str();
  TEST_ASSERT_NOT_EQUAL(0, result.length());
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("leaving CLI mode"));
}

void test_cli_process_comment()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);

  for (char c : std::string("command # comment"))
  {
    cli.process(c, cmd, printer);
  }

  TEST_ASSERT_EQUAL(17, cmd.index);
  TEST_ASSERT_EQUAL(0, cmd.buff[cmd.index]);
  TEST_ASSERT_EQUAL_STRING("command # comment", cmd.buff);
  TEST_ASSERT_EQUAL(8, std::string{cmd.buff}.find("# comment"));

  TEST_ASSERT_TRUE(cli._active);
  TEST_ASSERT_TRUE(cli._interactive);

  cli.process('\n', cmd, printer);

  auto result = stream.str();
  TEST_ASSERT_NOT_EQUAL(0, result.length());
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("# command # comment"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("unknown command: command"));
}

void test_cli_overflow()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);

  for (size_t i = 0; i < sizeof(cmd.buff) + 2; ++i)
  {
    cli.process('a', cmd, printer);
  }

  TEST_ASSERT_EQUAL(sizeof(cmd.buff) - 1, cmd.index);
  TEST_ASSERT_EQUAL_STRING(std::string(sizeof(cmd.buff) - 1, 'a').c_str(), cmd.buff);
  TEST_ASSERT_EQUAL(0, cmd.buff[cmd.index]);
}

void test_cli_process_help()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);

  for (char c : std::string("help"))
  {
    cli.process(c, cmd, printer);
  }

  TEST_ASSERT_EQUAL(4, cmd.index);
  TEST_ASSERT_EQUAL_STRING("help", cmd.buff);
  TEST_ASSERT_EQUAL(0, cmd.buff[cmd.index]);

  cli.process('\n', cmd, printer);

  auto result = stream.str();
  TEST_ASSERT_NOT_EQUAL(0, result.length());
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("# help"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("available commands"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("defaults"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("reboot"));
}

void test_cli_process_help_non_interactive()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  for (char c : std::string("\02help\n\03"))
  {
    cli.process(c, cmd, printer);
  }

  auto result = stream.str();
  TEST_ASSERT_NOT_EQUAL(0, result.length());
  TEST_ASSERT_EQUAL(0x02, result[0]);
  TEST_ASSERT_EQUAL(0x03, result[result.length() - 1]);
  TEST_ASSERT_EQUAL(1, result.find("# help"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("available commands"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("defaults"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("reboot"));
}

void test_cli_get_mixer_type()
{
  Model model;
  model.config.mixer.type = 0;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);

  for (char c : std::string("get mixer_type\n"))
  {
    cli.process(c, cmd, printer);
  }

  auto result = stream.str();
  TEST_ASSERT_NOT_EQUAL(0, result.length());
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("set mixer_type NONE"));
}

void test_cli_set_mixer_type()
{
  Model model;
  model.config.mixer.type = 0;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);

  for (char c : std::string("set mixer_type QUADX\n"))
  {
    cli.process(c, cmd, printer);
  }

  TEST_ASSERT_EQUAL(Espfc::FC_MIXER_QUADX, model.config.mixer.type);
}

void test_cli_bf_get_mag_calibration()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);

  for (char c : std::string("get mag_calibration\n"))
  {
    cli.process(c, cmd, printer);
  }

  auto result = stream.str();
  TEST_ASSERT_NOT_EQUAL(0, result.length());
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("mag_calibration ="));
}

void test_cli_bf_sensor_hardware()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);

  for (char c : std::string("sensor_hardware\n"))
  {
    cli.process(c, cmd, printer);
  }

  auto result = stream.str();
  TEST_ASSERT_NOT_EQUAL(0, result.length());
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("gyro: NONE,"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("acc: NONE,"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("baro: AUTO,"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("mag: AUTO,"));
}

void test_cli_ble_status()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);

  auto runBle = [&]() {
    stream.flush();
    for (char c : std::string("ble\n"))
    {
      cli.process(c, cmd, printer);
    }
    return stream.str();
  };

  auto result = runBle();
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("   MAC: "));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("STATUS: OFF"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("   MTU: "));

  Hal::Ble::begin("esp-fc-test");
  Hal::Ble::setEnabled(false);
  TEST_ASSERT_NOT_EQUAL(std::string::npos, runBle().find("STATUS: PAUSED"));

  Hal::Ble::setEnabled(true);
  Hal::Ble::setConnected(false);
  TEST_ASSERT_NOT_EQUAL(std::string::npos, runBle().find("STATUS: ADVERTISING"));

  Hal::Ble::setConnected(true);
  TEST_ASSERT_NOT_EQUAL(std::string::npos, runBle().find("STATUS: CONNECTED"));
}

static void fill(CliCmd& cmd, const char* s)
{
  std::strncpy(cmd.buff, s, sizeof(cmd.buff) - 1);
  cmd.index = std::strlen(cmd.buff);
}

void test_cli_parse_empty()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.parse(cmd);
  TEST_ASSERT_NULL(cmd.args[0]);
}

void test_cli_parse_single()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  fill(cmd, "help");
  cli.parse(cmd);
  TEST_ASSERT_EQUAL_STRING("help", cmd.args[0]);
  TEST_ASSERT_NULL(cmd.args[1]);
}

void test_cli_parse_multiple_args()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  fill(cmd, "set mixer_type QUADX");
  cli.parse(cmd);
  TEST_ASSERT_EQUAL_STRING("set", cmd.args[0]);
  TEST_ASSERT_EQUAL_STRING("mixer_type", cmd.args[1]);
  TEST_ASSERT_EQUAL_STRING("QUADX", cmd.args[2]);
  TEST_ASSERT_NULL(cmd.args[3]);
}

void test_cli_parse_whitespace()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  fill(cmd, "  get \t  mixer_type\t ");
  cli.parse(cmd);
  TEST_ASSERT_EQUAL_STRING("get", cmd.args[0]);
  TEST_ASSERT_EQUAL_STRING("mixer_type", cmd.args[1]);
  TEST_ASSERT_NULL(cmd.args[2]);
}

void test_cli_parse_comment()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  fill(cmd, "get foo # bar baz");
  cli.parse(cmd);
  TEST_ASSERT_EQUAL_STRING("get", cmd.args[0]);
  TEST_ASSERT_EQUAL_STRING("foo", cmd.args[1]);
  TEST_ASSERT_NULL(cmd.args[2]);
}

void test_cli_parse_comment_only()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  fill(cmd, "# comment");
  cli.parse(cmd);
  TEST_ASSERT_NULL(cmd.args[0]);
}

void test_cli_parse_max_args()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  fill(cmd, "a0 a1 a2 a3 a4 a5 a6 a7 a8 a9 a10 a11 a12 a13");
  cli.parse(cmd);
  for (size_t i = 0; i < Espfc::CLI_ARGS_SIZE; ++i)
  {
    TEST_ASSERT_NOT_NULL(cmd.args[i]);
    TEST_ASSERT_EQUAL_STRING(("a" + std::to_string(i)).c_str(), cmd.args[i]);
  }
}

void test_cli_backspace_removes_last_char()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);
  for (char c : std::string("helx"))
  {
    cli.process(c, cmd, printer);
  }

  TEST_ASSERT_FALSE(cli.process('\b', cmd, printer));
  TEST_ASSERT_EQUAL(3, cmd.index);
  TEST_ASSERT_EQUAL_STRING("hel", cmd.buff);
  TEST_ASSERT_EQUAL(0, cmd.buff[3]);
}

void test_cli_backspace_empty_buffer()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);
  cli.process('\b', cmd, printer);
  cli.process('\b', cmd, printer);

  TEST_ASSERT_EQUAL(0, cmd.index);
  TEST_ASSERT_EQUAL(0, cmd.buff[0]);
}

void test_cli_backspace_multiple()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);
  for (char c : std::string("abc\b\b\b\b"))
  {
    cli.process(c, cmd, printer);
  }

  TEST_ASSERT_EQUAL(0, cmd.index);
  TEST_ASSERT_EQUAL_STRING("", cmd.buff);

  cli.process('x', cmd, printer);
  TEST_ASSERT_EQUAL(1, cmd.index);
  TEST_ASSERT_EQUAL_STRING("x", cmd.buff);
}

void test_cli_backspace_then_execute()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);
  stream.flush();
  for (char c : std::string("helpx\b\n"))
  {
    cli.process(c, cmd, printer);
  }

  auto result = stream.str();
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("# help"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("available commands"));
  TEST_ASSERT_EQUAL(0, cmd.index);
  TEST_ASSERT_EQUAL(0, cmd.buff[0]);
}

void test_cli_backspace_inactive()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  TEST_ASSERT_FALSE(cli.process('\b', cmd, printer));
  TEST_ASSERT_FALSE(cli._active);
  TEST_ASSERT_FALSE(cli._interactive);
  TEST_ASSERT_EQUAL(0, cmd.index);
  TEST_ASSERT_EQUAL(0, cmd.buff[0]);
  TEST_ASSERT_EQUAL(0, stream.str().length());
}

void test_cli_param_type_size()
{
  TEST_ASSERT_EQUAL_UINT32(
      1,
      sizeof(Cli::ParamType));
}

void test_cli_param_memory_budget()
{
  if (sizeof(void*) == 4)
  {
    TEST_ASSERT_TRUE(sizeof(Cli::Param) <= 16);
  }
  else
  {
    TEST_ASSERT_TRUE(sizeof(Cli::Param) <= 32);
  }
}

void test_cli_param_copy_preserves_length()
{
  char buffer[33] = {};

  Cli::Param original(
      "wifi_ssid",
      Cli::PARAM_STRING,
      buffer,
      nullptr,
      32);

  Cli::Param copy(original);

  TEST_ASSERT_EQUAL_UINT16(32, copy.maxLen);

  TEST_ASSERT_EQUAL_INT(
      Cli::PARAM_STRING,
      copy.type);

  TEST_ASSERT_EQUAL_PTR(
      original.addr,
      copy.addr);

  TEST_ASSERT_EQUAL_STRING(
      "wifi_ssid",
      copy.name);
}

void test_cli_param_bitmask_copy()
{
  int32_t value = 0;

  Cli::Param original(
      "feature_test",
      &value,
      static_cast<uint8_t>(27));

  Cli::Param copy(original);

  TEST_ASSERT_EQUAL_INT(
      Cli::PARAM_BITMASK,
      copy.type);

  TEST_ASSERT_EQUAL_UINT16(
      27,
      copy.maxLen);
}

void test_cli_health_initial()
{
  Model model;

  Cli cli{model};

  cli.printSensorHealth(printer, 1000);

  const auto text = stream.str();

  TEST_ASSERT_TRUE(
      text.find("Gyro control ready: NO") !=
      std::string::npos);

  TEST_ASSERT_TRUE(
      text.find("Controller age (us): N/A") !=
      std::string::npos);

  TEST_ASSERT_TRUE(
      text.find("Attitude ready: NO") !=
      std::string::npos);
}

void test_cli_health_fresh_controller()
{
  Model model;

  model.state.loopTimer.setInterval(1000);

  auto& health = model.state.gyro.health;

  health.configured = true;
  health.observe(true, 1000, 1000, false);
  health.used(1100);

  Cli cli{model};

  cli.printSensorHealth(printer, 1200);

  const auto text = stream.str();

  TEST_ASSERT_TRUE(
      text.find("Gyro control ready: YES") !=
      std::string::npos);

  TEST_ASSERT_TRUE(
      text.find("Controller age (us): 100") !=
      std::string::npos);

  TEST_ASSERT_TRUE(
      text.find("Controller deadline (us): 3000") !=
      std::string::npos);
}

void test_cli_health_stale_controller()
{
  Model model;

  model.state.loopTimer.setInterval(1000);

  auto& health = model.state.gyro.health;

  health.configured = true;
  health.observe(true, 1000, 1000, false);
  health.used(1000);

  Cli cli{model};

  cli.printSensorHealth(printer, 4000);

  const auto text = stream.str();

  TEST_ASSERT_TRUE(
      text.find("Gyro control ready: NO") !=
      std::string::npos);

  TEST_ASSERT_TRUE(
      text.find("Controller age (us): 3000") !=
      std::string::npos);
}

void test_cli_health_accel_failures()
{
  Model model;

  model.state.accel.timer.setInterval(2000);

  auto& health = model.state.accel.health;

  health.observe(true, 1000);
  health.observe(false, 3000);

  Cli cli{model};

  cli.printSensorHealth(printer, 3100);

  const auto text = stream.str();

  TEST_ASSERT_TRUE(
      text.find("Accelerometer read failures: 1") !=
      std::string::npos);

  TEST_ASSERT_TRUE(
      text.find("Accelerometer age (us): 2100") !=
      std::string::npos);

  TEST_ASSERT_TRUE(
      text.find("Accelerometer deadline (us): 10000") !=
      std::string::npos);
}

void test_cli_health_recovered_controller()
{
  Model model;

  model.state.loopTimer.setInterval(1000);

  auto& health = model.state.gyro.health;

  health.configured = true;

  health.observe(true, 1000, 1000, false);
  health.used(1000);

  health.observe(true, 6000, 1000, false);

  TEST_ASSERT_TRUE(
      health.acceptControl(6100, 1000, false));

  Cli cli{model};

  cli.printSensorHealth(printer, 6200);

  const auto text = stream.str();

  TEST_ASSERT_TRUE(
      text.find("Gyro control ready: YES") !=
      std::string::npos);
}

void test_cli_level_limits_follow_model()
{
  Model first;
  Model second;
  Cli a{first};
  Cli b{second};
  CliCmd ca;
  CliCmd cb;
  a.process('#', ca, printer);
  b.process('#', cb, printer);
  for (char c : std::string("set pid_level_angle_limit 35\n")) a.process(c, ca, printer);
  for (char c : std::string("set pid_level_angle_limit 40\n")) b.process(c, cb, printer);
  TEST_ASSERT_EQUAL_INT(35, first.config.level.angleLimit);
  TEST_ASSERT_EQUAL_INT(40, second.config.level.angleLimit);
  for (char c : std::string("set pid_level_angle_limit 311\n")) b.process(c, cb, printer);
  TEST_ASSERT_EQUAL_INT(40, second.config.level.angleLimit);
  second.updateModes(1u << Espfc::MODE_ARMED);
  for (char c : std::string("set pid_level_angle_limit 50\n")) b.process(c, cb, printer);
  TEST_ASSERT_EQUAL_INT(40, second.config.level.angleLimit);
}

void test_cli_group12_resources()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);
  stream.flush();

  for (char c : std::string("resources\n"))
  {
    cli.process(c, cmd, printer);
  }

  const auto result = stream.str();

  TEST_ASSERT_NOT_EQUAL(
      std::string::npos,
      result.find("Resource diagnostics"));

  TEST_ASSERT_NOT_EQUAL(
      std::string::npos,
      result.find("Free heap (bytes): "));

  TEST_ASSERT_NOT_EQUAL(
      std::string::npos,
      result.find("CPU load estimate (%): "));

  TEST_ASSERT_NOT_EQUAL(
      std::string::npos,
      result.find("Last PID scheduler period (us): N/A"));

  TEST_ASSERT_NOT_EQUAL(
      std::string::npos,
      result.find("Telemetry load (%): "));
  TEST_ASSERT_NOT_EQUAL(
      std::string::npos,
      result.find("GPS processing load (%): "));

  TEST_ASSERT_NOT_EQUAL(
      std::string::npos,
      result.find("GPS processing frequency (Hz): "));

  TEST_ASSERT_NOT_EQUAL(
      std::string::npos,
      result.find("Mean GPS processing (us): N/A"));

  TEST_ASSERT_NOT_EQUAL(
      std::string::npos,
      result.find("Battery measurements: N/A"));
}

void test_cli_group12_observed_loop_period()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  model.state.loopTimer.setInterval(1000u);
  model.state.loopTimer.update(1000u);
  model.state.loopTimer.update(2012u);

  cli.process('#', cmd, printer);
  stream.flush();

  for (char c : std::string("resources\n"))
  {
    cli.process(c, cmd, printer);
  }

  const auto result = stream.str();

  TEST_ASSERT_NOT_EQUAL(
      std::string::npos,
      result.find("PID target period (us): 1000"));

  TEST_ASSERT_NOT_EQUAL(
      std::string::npos,
      result.find("Last PID scheduler period (us): 1012"));
}

void test_cli_group13_gps_diagnostics()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(3000000UL);

  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);

  auto readGps = [&]()
  {
    stream.flush();

    for (char c : std::string("gps\n"))
    {
      cli.process(c, cmd, printer);
    }

    return stream.str();
  };

  model.config.featureMask &= ~Espfc::FEATURE_GPS;

  TEST_ASSERT_TRUE(
      readGps().find("DISABLED") != std::string::npos);

  model.config.featureMask |= Espfc::FEATURE_GPS;

  auto& gps = model.state.gps;

  gps.present = true;
  gps.support.version = Espfc::GPS_M8;
  gps.support.protVerMajor = 18;

  TEST_ASSERT_TRUE(
      readGps().find("NO POSITION SAMPLE") != std::string::npos);

  gps.diagnosticSampleSeen = true;
  gps.fix = true;
  gps.fixType = 3;
  gps.lastMsgTs = 1000000u;

  TEST_ASSERT_TRUE(
      readGps().find("STALE") != std::string::npos);

  gps.lastMsgTs = 2999900u;
  gps.interval = 0;
  gps.homeSet = true;
  gps.distanceToHome = 10.0f;

  const auto result = readGps();

  TEST_ASSERT_TRUE(
      result.find("Detected family: M8") != std::string::npos);

  TEST_ASSERT_TRUE(
      result.find("Protocol major: 18") != std::string::npos);

  TEST_ASSERT_TRUE(
      result.find("CURRENT 3D FIX") != std::string::npos);

  TEST_ASSERT_TRUE(
      result.find("Rate: N/A") != std::string::npos);

  TEST_ASSERT_TRUE(
      result.find("Time: N/A") != std::string::npos);

  TEST_ASSERT_TRUE(
      result.find("Dist: 10.00 m") != std::string::npos);

  TEST_ASSERT_TRUE(
      result.find("Position Hold: AXES UNVERIFIED") !=
      std::string::npos);
}
void test_cli_group13b_navigation_status()
{
  When(Method(ArduinoFake(), micros))
      .AlwaysReturn(3000000UL);

  Model model;

  Cli cli{model};

  CliCmd cmd;

  cli.process('#', cmd, printer);

  auto readGps = [&]()
  {
    stream.flush();

    for (char c : std::string("gps\n"))
    {
      cli.process(c, cmd, printer);
    }

    return stream.str();
  };

  model.config.featureMask |= Espfc::FEATURE_GPS;

  auto& gps = model.state.gps;

  gps.present = true;
  gps.fix = true;
  gps.fixType = 3;
  gps.numSats = 12;

  gps.diagnosticSampleSeen = true;
  gps.lastMsgTs = 2999000u;

  gps.accuracy.horizontal = 1500u;
  gps.accuracy.speed = 200u;

  gps.navigation.referenceValid = true;

  gps.navigation.lastGoodUs = 2999000u;

  gps.navigation.goodSamples = 2u;

  gps.navigation.status =
      Espfc::GpsNavigationStatus::RECOVERING;

  TEST_ASSERT_TRUE(
      readGps().find("Navigation: RECOVERING") !=
          std::string::npos);

  gps.navigation.goodSamples =
      Espfc::GpsNavigationState::REQUIRED_SAMPLES;

  gps.navigation.status =
      Espfc::GpsNavigationStatus::READY;

  const auto ready = readGps();

  TEST_ASSERT_TRUE(
      ready.find("Navigation: READY") !=
          std::string::npos);

  TEST_ASSERT_TRUE(
      ready.find("Horizontal accuracy (mm): 1500") !=
          std::string::npos);

  TEST_ASSERT_TRUE(
      ready.find("Speed accuracy (mm/s): 200") !=
          std::string::npos);

  gps.navigation.status =
      Espfc::GpsNavigationStatus::POSITION_JUMP;

  gps.navigation.goodSamples = 0u;

  TEST_ASSERT_TRUE(
      readGps().find("Navigation: POSITION JUMP") !=
          std::string::npos);

  gps.lastMsgTs = 2400000u;

  TEST_ASSERT_TRUE(
      readGps().find("Navigation: STALE") !=
          std::string::npos);

  model.config.featureMask &= ~Espfc::FEATURE_GPS;

  TEST_ASSERT_TRUE(
      readGps().find("Navigation: DISABLED") !=
          std::string::npos);
}

void test_cli_group13b_reject_invalid_home()
{
  When(Method(ArduinoFake(), micros))
      .AlwaysReturn(3000000UL);

  Model model;

  Cli cli{model};

  CliCmd cmd;

  cli.process('#', cmd, printer);

  model.config.featureMask |= Espfc::FEATURE_GPS;

  auto& gps = model.state.gps;

  gps.present = true;
  gps.fix = true;
  gps.fixType = 3;
  gps.numSats = 12;

  gps.diagnosticSampleSeen = true;
  gps.lastMsgTs = 1000000u;

  stream.flush();

  for (char c : std::string("gps set_home\n"))
  {
    cli.process(c, cmd, printer);
  }

  const auto result = stream.str();

  TEST_ASSERT_FALSE(gps.homeSet);

  TEST_ASSERT_TRUE(
      result.find("Home unchanged") !=
          std::string::npos);

  TEST_ASSERT_TRUE(
      result.find("Home position set") ==
          std::string::npos);
}
void test_cli_group13c_horizontal_unavailable()
{
  When(Method(ArduinoFake(), micros))
      .AlwaysReturn(3000000UL);

  Model model;

  Cli cli{model};

  CliCmd cmd;

  cli.process('#', cmd, printer);

  model.config.featureMask |= Espfc::FEATURE_GPS;

  stream.flush();

  for (char c : std::string("gps\n"))
  {
    cli.process(c, cmd, printer);
  }

  const auto result = stream.str();

  TEST_ASSERT_TRUE(
      result.find(
          "Horizontal estimator: GPS UNAVAILABLE") !=
      std::string::npos);

  TEST_ASSERT_TRUE(
      result.find(
          "Horizontal estimate: N/A") !=
      std::string::npos);
}

void test_cli_group13c_horizontal_ready()
{
  When(Method(ArduinoFake(), micros))
      .AlwaysReturn(3000000UL);

  Model model;

  Cli cli{model};

  CliCmd cmd;

  cli.process('#', cmd, printer);

  model.config.featureMask |= Espfc::FEATURE_GPS;

  auto& gps = model.state.gps;

  gps.present = true;
  gps.fix = true;
  gps.fixType = 3;
  gps.numSats = 12;

  gps.diagnosticSampleSeen = true;
  gps.lastMsgTs = 2999000u;

  gps.accuracy.horizontal = 1500u;
  gps.accuracy.speed = 200u;

  gps.navigation.referenceValid = true;
  gps.navigation.lastGoodUs = 2999000u;

  gps.navigation.goodSamples =
      Espfc::GpsNavigationState::REQUIRED_SAMPLES;

  gps.navigation.status =
      Espfc::GpsNavigationStatus::READY;

  Espfc::Utils::HorizontalMeasurement measurement;

  measurement.latitude = 285000000;
  measurement.longitude = 772000000;

  measurement.velocityNorth = 1000;
  measurement.velocityEast = -500;

  measurement.epochMs = 1000u;
  measurement.receivedUs = 2799000u;

  for (uint8_t i = 0; i < 3u; ++i)
  {
    TEST_ASSERT_TRUE(
        gps.navigation.horizontal.update(
            measurement));

    measurement.epochMs += 100u;
    measurement.receivedUs += 100000u;
  }

  stream.flush();

  for (char c : std::string("gps\n"))
  {
    cli.process(c, cmd, printer);
  }

  const auto result = stream.str();

  TEST_ASSERT_TRUE(
      result.find("Horizontal estimator: READY") !=
          std::string::npos);

  TEST_ASSERT_TRUE(
      result.find("Horizontal frame ID: 1") !=
          std::string::npos);

  TEST_ASSERT_TRUE(
      result.find("North velocity (m/s): 1.000") !=
          std::string::npos);

  TEST_ASSERT_TRUE(
      result.find("East velocity (m/s): -0.500") !=
          std::string::npos);

  TEST_ASSERT_TRUE(
      result.find("Horizontal interval (ms): 100") !=
          std::string::npos);

  TEST_ASSERT_TRUE(
      result.find("Position Hold: AXES UNVERIFIED") !=
          std::string::npos);
}
void test_group14_cli_position_diagnostics()
{
  When(Method(ArduinoFake(), micros))
      .AlwaysReturn(3000000UL);

  Model model;

  Cli cli{model};

  CliCmd cmd;

  cli.process('#', cmd, printer);

  stream.flush();

  for (char c : std::string("gps\n"))
  {
    cli.process(c, cmd, printer);
  }

  const auto result = stream.str();

  TEST_ASSERT_TRUE(
      result.find("Position Hold: AXES UNVERIFIED") !=
          std::string::npos);

  TEST_ASSERT_TRUE(
      result.find("Position target: N/A") !=
          std::string::npos);

  TEST_ASSERT_TRUE(
      result.find("Position switch: UNAVAILABLE") !=
          std::string::npos);
}

void test_group14_cli_position_condition()
{
  Model model;

  Cli cli{model};

  CliCmd cmd;

  cli.process('#', cmd, printer);

  stream.flush();

  for (char c :
       std::string("set mode_4 12 7 1700 2100 0 0\n"))
  {
    cli.process(c, cmd, printer);
  }

  TEST_ASSERT_EQUAL_UINT8(
      Espfc::MODE_POSITION_HOLD,
      model.config.conditions[4].id);

  TEST_ASSERT_EQUAL_INT(
      1700,
      model.config.conditions[4].min);

  TEST_ASSERT_EQUAL_INT(
      2100,
      model.config.conditions[4].max);
}

void test_group14_cli_invalid_position_condition()
{
  Model model;

  Cli cli{model};

  CliCmd cmd;

  cli.process('#', cmd, printer);

  const auto previous =
      model.config.conditions[4];

  stream.flush();

  for (char c :
       std::string("set mode_4 12 7 1900 1500 0 0\n"))
  {
    cli.process(c, cmd, printer);
  }

  TEST_ASSERT_EQUAL_UINT8(
      previous.id,
      model.config.conditions[4].id);

  TEST_ASSERT_EQUAL_INT(
      previous.min,
      model.config.conditions[4].min);

  TEST_ASSERT_EQUAL_INT(
      previous.max,
      model.config.conditions[4].max);
}
int main(int argc, char** argv)
{
  UNITY_BEGIN();
  RUN_TEST(test_group14_cli_position_diagnostics);
  RUN_TEST(test_group14_cli_position_condition);
  RUN_TEST(test_group14_cli_invalid_position_condition);
  RUN_TEST(test_cli_group13c_horizontal_unavailable);
  RUN_TEST(test_cli_group13c_horizontal_ready);
  RUN_TEST(test_cli_group12_resources);
  RUN_TEST(test_cli_group12_observed_loop_period);
  RUN_TEST(test_cli_group13_gps_diagnostics);
  RUN_TEST(test_cli_group13b_navigation_status);
  RUN_TEST(test_cli_group13b_reject_invalid_home);
  RUN_TEST(test_cli_level_limits_follow_model);
  RUN_TEST(test_cli_health_initial);
  RUN_TEST(test_cli_health_fresh_controller);
  RUN_TEST(test_cli_health_stale_controller);
  RUN_TEST(test_cli_health_accel_failures);
  RUN_TEST(test_cli_health_recovered_controller);
  RUN_TEST(test_cli_param_type_size);
  RUN_TEST(test_cli_param_memory_budget);
  RUN_TEST(test_cli_param_copy_preserves_length);
  RUN_TEST(test_cli_param_bitmask_copy);
  RUN_TEST(test_cli_init);
  RUN_TEST(test_cli_not_enter_interactive);
  RUN_TEST(test_cli_enter_leave_non_interactive);
  RUN_TEST(test_cli_configurator_handshake);
  RUN_TEST(test_cli_process_comment);
  RUN_TEST(test_cli_overflow);
  RUN_TEST(test_cli_process_help);
  RUN_TEST(test_cli_process_help_non_interactive);
  RUN_TEST(test_cli_get_mixer_type);
  RUN_TEST(test_cli_set_mixer_type);
  RUN_TEST(test_cli_bf_get_mag_calibration);
  RUN_TEST(test_cli_bf_sensor_hardware);
  RUN_TEST(test_cli_ble_status);
  RUN_TEST(test_cli_parse_empty);
  RUN_TEST(test_cli_parse_single);
  RUN_TEST(test_cli_parse_multiple_args);
  RUN_TEST(test_cli_parse_whitespace);
  RUN_TEST(test_cli_parse_comment);
  RUN_TEST(test_cli_parse_comment_only);
  RUN_TEST(test_cli_parse_max_args);
  RUN_TEST(test_cli_backspace_removes_last_char);
  RUN_TEST(test_cli_backspace_empty_buffer);
  RUN_TEST(test_cli_backspace_multiple);
  RUN_TEST(test_cli_backspace_then_execute);
  RUN_TEST(test_cli_backspace_inactive);
  return UNITY_END();
}