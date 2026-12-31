#include "Control/Pid.hpp"
#include "Control/Fusion.hpp"
#include "Sensor/AccelSensor.hpp"
#include "Utils/AltitudeHold.hpp"
#include <cmath>
#include <limits>
#include "Control/Actuator.hpp"
#include "Control/Controller.hpp"
#include "Model.hpp"
#include "Output/Mixer.hpp"
#include <ArduinoFake.h>
#include <Gps.hpp>
#include <unity.h>

using namespace fakeit;
using namespace Espfc;
using Espfc::Control::Actuator;
using Espfc::Control::Controller;
using Espfc::Control::Rates;

/*void setUp(void)
{
  ArduinoFakeReset();
}*/

// void tearDown(void) {
// // clean stuff up here
// }

void test_model_gyro_init_1k_256dlpf()
{
  Model model;
  model.state.gyro.clock = 8000;
  model.config.gyro.dlpf = GYRO_DLPF_256;
  model.config.loopSync = 1;
  model.config.mixerSync = 1;
  model.begin();

  TEST_ASSERT_EQUAL_INT32(8000, model.state.gyro.clock);
  TEST_ASSERT_EQUAL_INT32(2000, model.state.gyro.rate);
  TEST_ASSERT_EQUAL_INT32(2000, model.state.gyro.timer.rate);
  TEST_ASSERT_EQUAL_INT32(2000, model.state.loopRate);
  TEST_ASSERT_EQUAL_INT32(2000, model.state.loopTimer.rate);
  TEST_ASSERT_EQUAL_INT32(2000, model.state.mixer.timer.rate);
}

void test_model_gyro_init_1k_188dlpf()
{
  Model model;
  model.state.gyro.clock = 1000;
  model.config.gyro.dlpf = GYRO_DLPF_188;
  model.config.loopSync = 2;
  model.config.mixerSync = 2;
  model.begin();

  TEST_ASSERT_EQUAL_INT32(1000, model.state.gyro.clock);
  TEST_ASSERT_EQUAL_INT32(1000, model.state.gyro.rate);
  TEST_ASSERT_EQUAL_INT32(1000, model.state.gyro.timer.rate);
  TEST_ASSERT_EQUAL_INT32(500, model.state.loopRate);
  TEST_ASSERT_EQUAL_INT32(500, model.state.loopTimer.rate);
  TEST_ASSERT_EQUAL_INT32(250, model.state.mixer.timer.rate);
}

void test_model_begin_zero_mixer_sync_and_telemetry_interval()
{
  Model model;
  model.state.gyro.clock = 1000;
  model.config.loopSync = 2;
  model.config.mixerSync = 0;
  model.config.telemetryInterval = 0;
  model.begin();

  TEST_ASSERT_GREATER_OR_EQUAL_INT8(1, model.config.mixerSync);
  TEST_ASSERT_EQUAL_INT32(10, model.config.telemetryInterval);
  TEST_ASSERT_EQUAL_UINT32(10000, model.state.telemetryTimer.interval);
  TEST_ASSERT_EQUAL_INT32(500, model.state.mixer.timer.rate);
}

void test_model_begin_negative_telemetry_interval()
{
  Model model;
  model.state.gyro.clock = 1000;
  model.config.telemetryInterval = -5;
  model.begin();

  TEST_ASSERT_EQUAL_INT32(10, model.config.telemetryInterval);
  TEST_ASSERT_EQUAL_UINT32(10000, model.state.telemetryTimer.interval);
}

void test_model_inner_pid_init()
{
  Model model;
  model.state.gyro.clock = 1000;
  model.config.gyro.dlpf = GYRO_DLPF_256;
  model.config.loopSync = 1;
  model.config.mixerSync = 1;
  model.config.mixer.type = FC_MIXER_QUADX;
  model.config.pid[FC_PID_ROLL] = {.P = 100u, .I = 100u, .D = 100u, .F = 100};
  model.config.pid[FC_PID_PITCH] = {.P = 100u, .I = 100u, .D = 100u, .F = 100};
  model.config.pid[FC_PID_YAW] = {.P = 100u, .I = 100u, .D = 100u, .F = 100};
  model.begin();

  Control::Controller controller(model);
  controller.begin();

  TEST_ASSERT_FLOAT_WITHIN(0.1f, 1000.0f, model.state.innerPid[FC_PID_ROLL].rate);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.1835f, model.state.innerPid[FC_PID_ROLL].Kp);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 1.4002f, model.state.innerPid[FC_PID_ROLL].Ki);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0030f, model.state.innerPid[FC_PID_ROLL].Kd);
  TEST_ASSERT_FLOAT_WITHIN(0.000001f, 0.000788f, model.state.innerPid[FC_PID_ROLL].Kf);

  TEST_ASSERT_FLOAT_WITHIN(0.1f, 1000.0f, model.state.innerPid[FC_PID_PITCH].rate);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.1835f, model.state.innerPid[FC_PID_PITCH].Kp);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 1.4002f, model.state.innerPid[FC_PID_PITCH].Ki);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0030f, model.state.innerPid[FC_PID_PITCH].Kd);
  TEST_ASSERT_FLOAT_WITHIN(0.000001f, 0.000788f, model.state.innerPid[FC_PID_PITCH].Kf);

  TEST_ASSERT_FLOAT_WITHIN(0.1f, 1000.0f, model.state.innerPid[FC_PID_YAW].rate);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.1835f, model.state.innerPid[FC_PID_YAW].Kp);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 1.4002f, model.state.innerPid[FC_PID_YAW].Ki);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0030f, model.state.innerPid[FC_PID_YAW].Kd);
  TEST_ASSERT_FLOAT_WITHIN(0.000001f, 0.000788f, model.state.innerPid[FC_PID_YAW].Kf);
}

void test_model_outer_pid_init()
{
  Model model;
  model.state.gyro.clock = 8000;
  model.config.gyro.dlpf = GYRO_DLPF_256;
  model.config.loopSync = 1;
  model.config.mixerSync = 1;
  model.config.mixer.type = FC_MIXER_QUADX;
  model.config.pid[FC_PID_LEVEL] = {.P = 100u, .I = 100u, .D = 100u, .F = 100};
  model.begin();

  Control::Controller controller(model);
  controller.begin();

  TEST_ASSERT_FLOAT_WITHIN(0.1f, 2000.0f, model.state.outerPid[FC_PID_ROLL].rate);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 10.0f, model.state.outerPid[FC_PID_ROLL].Kp);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 10.0f, model.state.outerPid[FC_PID_ROLL].Ki);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.1f, model.state.outerPid[FC_PID_ROLL].Kd);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.1f, model.state.outerPid[FC_PID_ROLL].Kf);

  TEST_ASSERT_FLOAT_WITHIN(0.1f, 2000.0f, model.state.outerPid[FC_PID_PITCH].rate);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 10.0f, model.state.outerPid[FC_PID_PITCH].Kp);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 10.0f, model.state.outerPid[FC_PID_PITCH].Ki);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.1f, model.state.outerPid[FC_PID_PITCH].Kd);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.1f, model.state.outerPid[FC_PID_PITCH].Kf);
}

void test_controller_rates()
{
  Model model;
  model.state.gyro.clock = 8000;
  model.config.gyro.dlpf = GYRO_DLPF_256;
  model.config.loopSync = 8;
  model.config.mixerSync = 1;
  model.config.mixer.type = FC_MIXER_QUADX;

  model.config.input.rateType = RATES_TYPE_BETAFLIGHT;
  model.config.input.rate[AXIS_ROLL] = 70;
  model.config.input.expo[AXIS_ROLL] = 0;
  model.config.input.superRate[AXIS_ROLL] = 80;
  model.config.input.rateLimit[AXIS_ROLL] = 1998;

  model.config.input.rate[AXIS_PITCH] = 70;
  model.config.input.expo[AXIS_PITCH] = 0;
  model.config.input.superRate[AXIS_PITCH] = 80;
  model.config.input.rateLimit[AXIS_PITCH] = 1998;

  model.config.input.rate[AXIS_YAW] = 120;
  model.config.input.expo[AXIS_YAW] = 0;
  model.config.input.superRate[AXIS_YAW] = 50;
  model.config.input.rateLimit[AXIS_YAW] = 1998;

  model.begin();

  Controller controller(model);
  controller.begin();

  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, controller.calculateSetpointRate(AXIS_ROLL, 0.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.76f, controller.calculateSetpointRate(AXIS_ROLL, 0.25f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.04f, controller.calculateSetpointRate(AXIS_ROLL, 0.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 4.58f, controller.calculateSetpointRate(AXIS_ROLL, 0.75f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 6.49f, controller.calculateSetpointRate(AXIS_ROLL, 0.85f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 11.92f, controller.calculateSetpointRate(AXIS_ROLL, 1.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 11.92f, controller.calculateSetpointRate(AXIS_ROLL, 1.1f));

  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, controller.calculateSetpointRate(AXIS_PITCH, 0.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -2.04f, controller.calculateSetpointRate(AXIS_PITCH, -0.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -11.92f, controller.calculateSetpointRate(AXIS_PITCH, -1.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.04f, controller.calculateSetpointRate(AXIS_PITCH, 0.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 11.92f, controller.calculateSetpointRate(AXIS_PITCH, 1.0f));

  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, controller.calculateSetpointRate(AXIS_YAW, 0.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -1.48f, controller.calculateSetpointRate(AXIS_YAW, 0.3f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -3.59f, controller.calculateSetpointRate(AXIS_YAW, 0.6f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -8.29f, controller.calculateSetpointRate(AXIS_YAW, 1.0f));
}

void test_controller_rates_limit()
{
  Model model;
  model.state.gyro.clock = 8000;
  model.config.gyro.dlpf = GYRO_DLPF_256;
  model.config.loopSync = 8;
  model.config.mixerSync = 1;
  model.config.mixer.type = FC_MIXER_QUADX;

  model.config.input.rateType = RATES_TYPE_BETAFLIGHT;
  model.config.input.rate[AXIS_ROLL] = 70;
  model.config.input.expo[AXIS_ROLL] = 0;
  model.config.input.superRate[AXIS_ROLL] = 80;
  model.config.input.rateLimit[AXIS_ROLL] = 500;

  model.config.input.rate[AXIS_PITCH] = 70;
  model.config.input.expo[AXIS_PITCH] = 0;
  model.config.input.superRate[AXIS_PITCH] = 80;
  model.config.input.rateLimit[AXIS_PITCH] = 500;

  model.config.input.rate[AXIS_YAW] = 120;
  model.config.input.expo[AXIS_YAW] = 0;
  model.config.input.superRate[AXIS_YAW] = 50;
  model.config.input.rateLimit[AXIS_YAW] = 400;

  model.begin();

  Controller controller(model);
  controller.begin();

  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, controller.calculateSetpointRate(AXIS_ROLL, 0.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.03f, controller.calculateSetpointRate(AXIS_ROLL, 0.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 8.73f, controller.calculateSetpointRate(AXIS_ROLL, 1.0f));

  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, controller.calculateSetpointRate(AXIS_PITCH, 0.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.03f, controller.calculateSetpointRate(AXIS_PITCH, 0.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -2.03f, controller.calculateSetpointRate(AXIS_PITCH, -0.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 8.73f, controller.calculateSetpointRate(AXIS_PITCH, 1.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -8.73f, controller.calculateSetpointRate(AXIS_PITCH, -1.0f));

  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, controller.calculateSetpointRate(AXIS_YAW, 0.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -2.79f, controller.calculateSetpointRate(AXIS_YAW, 0.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -6.98f, controller.calculateSetpointRate(AXIS_YAW, 1.0f));
}

static void setHealthyTestAccel(Model& model);

void test_controller_angle_mode_does_not_latch_fterm_scale()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  Model model;
  model.state.gyro.clock = 1000;
  model.config.gyro.dlpf = GYRO_DLPF_256;
  model.config.loopSync = 1;
  model.config.mixerSync = 1;
  model.config.mixer.type = FC_MIXER_QUADX;
  model.config.pid[FC_PID_ROLL] = {.P = 0u, .I = 0u, .D = 0u, .F = 100};
  model.config.input.filterDerivative = {FILTER_NONE, 0};
  model.begin();

  Controller controller(model);
  controller.begin();

  setHealthyTestAccel(model);
  When(Method(ArduinoFake(), micros)).AlwaysReturn(1100UL);
  model.state.input.ch[AXIS_ROLL] = 1.f;
  model.updateModes(1 << MODE_ANGLE);
  controller.update();

  TEST_ASSERT_TRUE(model.isModeActive(MODE_ANGLE));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, model.state.innerPid[AXIS_ROLL].fScale);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, model.state.innerPid[AXIS_ROLL].fTerm);

  model.clearMode(MODE_ANGLE);
  model.state.input.ch[AXIS_ROLL] = 0.f;
  controller.update();

  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, model.state.innerPid[AXIS_ROLL].fScale);
  TEST_ASSERT_TRUE(model.state.innerPid[AXIS_ROLL].fTerm < -0.001f || model.state.innerPid[AXIS_ROLL].fTerm > 0.001f);
}

void test_rates_betaflight()
{
  InputConfig config;
  config.rateType = RATES_TYPE_BETAFLIGHT;

  config.rate[AXIS_ROLL] = config.rate[AXIS_PITCH] = config.rate[AXIS_YAW] = 70;
  config.expo[AXIS_ROLL] = config.expo[AXIS_PITCH] = config.expo[AXIS_YAW] = 0;
  config.superRate[AXIS_ROLL] = config.superRate[AXIS_PITCH] = config.superRate[AXIS_YAW] = 80;
  config.rateLimit[AXIS_ROLL] = config.rateLimit[AXIS_PITCH] = config.rateLimit[AXIS_YAW] = 1998;

  Rates rates;
  rates.begin(config);

  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, rates.getSetpoint(AXIS_ROLL, 0.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.03f, rates.getSetpoint(AXIS_ROLL, 0.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 11.92f, rates.getSetpoint(AXIS_ROLL, 1.0f));

  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, rates.getSetpoint(AXIS_PITCH, 0.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.03f, rates.getSetpoint(AXIS_PITCH, 0.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -2.03f, rates.getSetpoint(AXIS_PITCH, -0.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 11.92f, rates.getSetpoint(AXIS_PITCH, 1.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -11.92f, rates.getSetpoint(AXIS_PITCH, -1.0f));

  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, rates.getSetpoint(AXIS_YAW, 0.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.03f, rates.getSetpoint(AXIS_YAW, 0.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 11.92f, rates.getSetpoint(AXIS_YAW, 1.0f));
}

void test_rates_betaflight_expo()
{
  InputConfig config;
  config.rateType = RATES_TYPE_BETAFLIGHT;

  config.rate[AXIS_ROLL] = 70;
  config.expo[AXIS_ROLL] = 10;
  config.superRate[AXIS_ROLL] = 80;
  config.rateLimit[AXIS_ROLL] = 1998;

  Rates rates;
  rates.begin(config);

  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, rates.getSetpoint(AXIS_ROLL, 0.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.24f, rates.getSetpoint(AXIS_ROLL, 0.1f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.52f, rates.getSetpoint(AXIS_ROLL, 0.2f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.87f, rates.getSetpoint(AXIS_ROLL, 0.3f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.30f, rates.getSetpoint(AXIS_ROLL, 0.4f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.86f, rates.getSetpoint(AXIS_ROLL, 0.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.60f, rates.getSetpoint(AXIS_ROLL, 0.6f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 3.63f, rates.getSetpoint(AXIS_ROLL, 0.7f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 5.16f, rates.getSetpoint(AXIS_ROLL, 0.8f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 7.64f, rates.getSetpoint(AXIS_ROLL, 0.9f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 11.90f, rates.getSetpoint(AXIS_ROLL, 1.0f));
}

void test_rates_raceflight()
{
  InputConfig config;
  config.rateType = RATES_TYPE_RACEFLIGHT;

  config.rate[AXIS_ROLL] = 70;
  config.expo[AXIS_ROLL] = 0;
  config.superRate[AXIS_ROLL] = 80;
  config.rateLimit[AXIS_ROLL] = 1998;

  Rates rates;
  rates.begin(config);

  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, rates.getSetpoint(AXIS_ROLL, 0.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.83f, rates.getSetpoint(AXIS_ROLL, 0.2f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 6.45f, rates.getSetpoint(AXIS_ROLL, 0.4f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 8.55f, rates.getSetpoint(AXIS_ROLL, 0.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 10.85f, rates.getSetpoint(AXIS_ROLL, 0.6f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 16.03f, rates.getSetpoint(AXIS_ROLL, 0.8f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 21.83f, rates.getSetpoint(AXIS_ROLL, 1.0f));

  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, rates.getSetpoint(AXIS_ROLL, 0.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -8.55f, rates.getSetpoint(AXIS_ROLL, -0.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -21.83f, rates.getSetpoint(AXIS_ROLL, -1.0f));
}

void test_rates_raceflight_expo()
{
  InputConfig config;
  config.rateType = RATES_TYPE_RACEFLIGHT;

  config.rate[AXIS_ROLL] = 70;
  config.expo[AXIS_ROLL] = 20;
  config.superRate[AXIS_ROLL] = 80;
  config.rateLimit[AXIS_ROLL] = 1998;

  Rates rates;
  rates.begin(config);

  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, rates.getSetpoint(AXIS_ROLL, 0.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.29f, rates.getSetpoint(AXIS_ROLL, 0.2f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 5.36f, rates.getSetpoint(AXIS_ROLL, 0.4f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 7.27f, rates.getSetpoint(AXIS_ROLL, 0.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 9.46f, rates.getSetpoint(AXIS_ROLL, 0.6f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 14.87f, rates.getSetpoint(AXIS_ROLL, 0.8f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 21.79f, rates.getSetpoint(AXIS_ROLL, 1.0f));

  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, rates.getSetpoint(AXIS_ROLL, 0.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -7.27f, rates.getSetpoint(AXIS_ROLL, -0.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -21.79f, rates.getSetpoint(AXIS_ROLL, -1.0f));
}

void test_rates_kiss()
{
  InputConfig config;
  config.rateType = RATES_TYPE_KISS;

  config.rate[AXIS_ROLL] = 70;
  config.expo[AXIS_ROLL] = 0;
  config.superRate[AXIS_ROLL] = 80;
  config.rateLimit[AXIS_ROLL] = 1998;

  Rates rates;
  rates.begin(config);

  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, rates.getSetpoint(AXIS_ROLL, 0.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.59f, rates.getSetpoint(AXIS_ROLL, 0.2f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.43f, rates.getSetpoint(AXIS_ROLL, 0.4f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.04f, rates.getSetpoint(AXIS_ROLL, 0.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.81f, rates.getSetpoint(AXIS_ROLL, 0.6f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 5.43f, rates.getSetpoint(AXIS_ROLL, 0.8f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 11.92f, rates.getSetpoint(AXIS_ROLL, 1.0f));

  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, rates.getSetpoint(AXIS_ROLL, 0.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -2.04f, rates.getSetpoint(AXIS_ROLL, -0.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -11.92f, rates.getSetpoint(AXIS_ROLL, -1.0f));
}

void test_rates_kiss_expo()
{
  InputConfig config;
  config.rateType = RATES_TYPE_KISS;

  config.rate[AXIS_ROLL] = 70;
  config.expo[AXIS_ROLL] = 20;
  config.superRate[AXIS_ROLL] = 80;
  config.rateLimit[AXIS_ROLL] = 1998;

  Rates rates;
  rates.begin(config);

  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, rates.getSetpoint(AXIS_ROLL, 0.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.47f, rates.getSetpoint(AXIS_ROLL, 0.2f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.20f, rates.getSetpoint(AXIS_ROLL, 0.4f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.73f, rates.getSetpoint(AXIS_ROLL, 0.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.46f, rates.getSetpoint(AXIS_ROLL, 0.6f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 5.04f, rates.getSetpoint(AXIS_ROLL, 0.8f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 11.89f, rates.getSetpoint(AXIS_ROLL, 1.0f));

  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, rates.getSetpoint(AXIS_ROLL, 0.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -1.73f, rates.getSetpoint(AXIS_ROLL, -0.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -11.89f, rates.getSetpoint(AXIS_ROLL, -1.0f));
}

void test_actuator_arming_gyro_motor_calbration()
{
  Model model;
  // model.begin();

  Actuator actuator(model);
  actuator.begin();

  TEST_ASSERT_EQUAL_UINT32(0, model.state.mode.armingDisabledFlags);

  actuator.updateArmingDisabled();

  TEST_ASSERT_EQUAL_UINT32(ARMING_DISABLED_NO_GYRO | ARMING_DISABLED_MOTOR_PROTOCOL,
                           model.state.mode.armingDisabledFlags);
}

static void setHealthyTestGyro(Model& model)
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(1100UL);

  model.state.gyro.present = true;
  model.config.gyro.dev = GYRO_AUTO;

  model.state.loopTimer.setInterval(2000);

  auto& health = model.state.gyro.health;

  health.configured = true;
  health.observe(true, 1000, 2000, false);
  health.used(1000);
}

void test_actuator_arming_failsafe()
{
  Model model;
  setHealthyTestGyro(model);
  model.config.output.protocol = Hal::ESC_PROTOCOL_DSHOT150;
  model.state.failsafe.phase = FC_FAILSAFE_RX_LOSS_DETECTED;
  model.state.gyro.calibrationState = CALIBRATION_UPDATE;
  model.state.input.rxFailSafe = true;
  model.state.input.rxLoss = true;

  // model.begin();

  Actuator actuator(model);
  actuator.begin();

  TEST_ASSERT_EQUAL_UINT32(0, model.state.mode.armingDisabledFlags);

  actuator.updateArmingDisabled();

  TEST_ASSERT_EQUAL_UINT32(ARMING_DISABLED_RX_FAILSAFE | ARMING_DISABLED_FAILSAFE | ARMING_DISABLED_CALIBRATING,
                           model.state.mode.armingDisabledFlags);
}

void test_actuator_arming_throttle()
{
  Model model;
  model.config.output.protocol = Hal::ESC_PROTOCOL_DSHOT150;
  model.config.input.minCheck = 1050;
  model.state.input.us[AXIS_THRUST] = 1100;
  setHealthyTestGyro(model);

  // model.begin();

  Actuator actuator(model);
  actuator.begin();

  TEST_ASSERT_EQUAL_UINT32(0, model.state.mode.armingDisabledFlags);

  actuator.updateArmingDisabled();

  TEST_ASSERT_EQUAL_UINT32(ARMING_DISABLED_THROTTLE, model.state.mode.armingDisabledFlags);
}

void test_mixer_throttle_limit_none()
{
  Model model;
  Output::Mixer mixer(model);

  TEST_ASSERT_FLOAT_WITHIN(0.001f, -1.0f, mixer.limitThrust(-1.0f, THROTTLE_LIMIT_TYPE_NONE, 100));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, mixer.limitThrust(0.0f, THROTTLE_LIMIT_TYPE_NONE, 100));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, mixer.limitThrust(0.5f, THROTTLE_LIMIT_TYPE_NONE, 100));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, mixer.limitThrust(1.0f, THROTTLE_LIMIT_TYPE_NONE, 100));
}

void test_mixer_throttle_limit_scale()
{
  Model model;
  Output::Mixer mixer(model);

  TEST_ASSERT_FLOAT_WITHIN(0.001f, -1.0f, mixer.limitThrust(-1.0f, THROTTLE_LIMIT_TYPE_SCALE, 100));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, mixer.limitThrust(0.0f, THROTTLE_LIMIT_TYPE_SCALE, 100));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, mixer.limitThrust(0.5f, THROTTLE_LIMIT_TYPE_SCALE, 100));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, mixer.limitThrust(1.0f, THROTTLE_LIMIT_TYPE_SCALE, 100));

  TEST_ASSERT_FLOAT_WITHIN(0.001f, -1.0f, mixer.limitThrust(-1.0f, THROTTLE_LIMIT_TYPE_SCALE, 0));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, mixer.limitThrust(0.0f, THROTTLE_LIMIT_TYPE_SCALE, 0));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, mixer.limitThrust(0.5f, THROTTLE_LIMIT_TYPE_SCALE, 0));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, mixer.limitThrust(1.0f, THROTTLE_LIMIT_TYPE_SCALE, 0));

  TEST_ASSERT_FLOAT_WITHIN(0.001f, -1.0f, mixer.limitThrust(-1.0f, THROTTLE_LIMIT_TYPE_SCALE, 110));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, mixer.limitThrust(0.0f, THROTTLE_LIMIT_TYPE_SCALE, 110));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, mixer.limitThrust(0.5f, THROTTLE_LIMIT_TYPE_SCALE, 110));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, mixer.limitThrust(1.0f, THROTTLE_LIMIT_TYPE_SCALE, 110));

  TEST_ASSERT_FLOAT_WITHIN(0.001f, -1.00f, mixer.limitThrust(-1.0f, THROTTLE_LIMIT_TYPE_SCALE, 80));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, -0.20f, mixer.limitThrust(0.0f, THROTTLE_LIMIT_TYPE_SCALE, 80));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.20f, mixer.limitThrust(0.5f, THROTTLE_LIMIT_TYPE_SCALE, 80));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.60f, mixer.limitThrust(1.0f, THROTTLE_LIMIT_TYPE_SCALE, 80));
}

void test_mixer_throttle_limit_clip()
{
  Model model;
  Output::Mixer mixer(model);

  TEST_ASSERT_FLOAT_WITHIN(0.001f, -1.0f, mixer.limitThrust(-1.0f, THROTTLE_LIMIT_TYPE_CLIP, 100));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, mixer.limitThrust(0.0f, THROTTLE_LIMIT_TYPE_CLIP, 100));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, mixer.limitThrust(0.5f, THROTTLE_LIMIT_TYPE_CLIP, 100));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, mixer.limitThrust(1.0f, THROTTLE_LIMIT_TYPE_CLIP, 100));

  TEST_ASSERT_FLOAT_WITHIN(0.001f, -1.0f, mixer.limitThrust(-1.0f, THROTTLE_LIMIT_TYPE_CLIP, 0));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, mixer.limitThrust(0.0f, THROTTLE_LIMIT_TYPE_CLIP, 0));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, mixer.limitThrust(0.5f, THROTTLE_LIMIT_TYPE_CLIP, 0));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, mixer.limitThrust(1.0f, THROTTLE_LIMIT_TYPE_CLIP, 0));

  TEST_ASSERT_FLOAT_WITHIN(0.001f, -1.0f, mixer.limitThrust(-1.0f, THROTTLE_LIMIT_TYPE_CLIP, 110));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, mixer.limitThrust(0.0f, THROTTLE_LIMIT_TYPE_CLIP, 110));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, mixer.limitThrust(0.5f, THROTTLE_LIMIT_TYPE_CLIP, 110));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, mixer.limitThrust(1.0f, THROTTLE_LIMIT_TYPE_CLIP, 110));

  TEST_ASSERT_FLOAT_WITHIN(0.001f, -1.00f, mixer.limitThrust(-1.0f, THROTTLE_LIMIT_TYPE_CLIP, 80));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.00f, mixer.limitThrust(0.0f, THROTTLE_LIMIT_TYPE_CLIP, 80));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.50f, mixer.limitThrust(0.5f, THROTTLE_LIMIT_TYPE_CLIP, 80));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.60f, mixer.limitThrust(1.0f, THROTTLE_LIMIT_TYPE_CLIP, 80));
}

void test_mixer_output_limit_motor()
{
  Model model;
  Output::Mixer mixer(model);
  OutputChannelConfig motor = {.servo = false};

  TEST_ASSERT_FLOAT_WITHIN(0.001f, -1.0f, mixer.limitOutput(-1.0f, motor, 100));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, mixer.limitOutput(0.0f, motor, 100));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, mixer.limitOutput(0.5f, motor, 100));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, mixer.limitOutput(1.0f, motor, 100));

  TEST_ASSERT_FLOAT_WITHIN(0.001f, -1.0f, mixer.limitOutput(-1.0f, motor, 120));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, mixer.limitOutput(0.0f, motor, 120));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, mixer.limitOutput(0.5f, motor, 120));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, mixer.limitOutput(1.0f, motor, 120));

  TEST_ASSERT_FLOAT_WITHIN(0.001f, -1.0f, mixer.limitOutput(-1.0f, motor, 0));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, mixer.limitOutput(0.0f, motor, 0));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, mixer.limitOutput(0.5f, motor, 0));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, mixer.limitOutput(1.0f, motor, 0));

  TEST_ASSERT_FLOAT_WITHIN(0.001f, -1.0f, mixer.limitOutput(-1.0f, motor, 80));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, mixer.limitOutput(0.0f, motor, 80));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, mixer.limitOutput(0.5f, motor, 80));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.6f, mixer.limitOutput(1.0f, motor, 80));
}

void test_mixer_output_limit_servo()
{
  Model model;
  Output::Mixer mixer(model);
  OutputChannelConfig servo = {.servo = true};

  TEST_ASSERT_FLOAT_WITHIN(0.001f, -1.0f, mixer.limitOutput(-1.0f, servo, 100));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, mixer.limitOutput(0.0f, servo, 100));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, mixer.limitOutput(0.5f, servo, 100));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, mixer.limitOutput(1.0f, servo, 100));

  TEST_ASSERT_FLOAT_WITHIN(0.001f, -1.0f, mixer.limitOutput(-1.0f, servo, 120));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, mixer.limitOutput(0.0f, servo, 120));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, mixer.limitOutput(0.5f, servo, 120));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, mixer.limitOutput(1.0f, servo, 120));

  TEST_ASSERT_FLOAT_WITHIN(0.001f, -1.0f, mixer.limitOutput(-1.0f, servo, 0));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, mixer.limitOutput(0.0f, servo, 0));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, mixer.limitOutput(0.5f, servo, 0));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, mixer.limitOutput(1.0f, servo, 0));

  TEST_ASSERT_FLOAT_WITHIN(0.001f, -0.8f, mixer.limitOutput(-1.0f, servo, 80));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, mixer.limitOutput(0.0f, servo, 80));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, mixer.limitOutput(0.5f, servo, 80));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.8f, mixer.limitOutput(1.0f, servo, 80));
}

void test_actuator_blocks_uninitialized_gyro()
{
  Model model;

  model.state.gyro.present = true;
  model.config.output.protocol = Hal::ESC_PROTOCOL_PWM;

  Actuator actuator(model);

  actuator.begin();
  actuator.updateArmingDisabled();

  TEST_ASSERT_TRUE(
      model.getArmingDisabled(ARMING_DISABLED_NO_GYRO));
}

void test_actuator_blocks_gyro_fault()
{
  Model model;

  setHealthyTestGyro(model);

  model.config.output.protocol = Hal::ESC_PROTOCOL_PWM;
  model.state.gyro.health.fault = true;

  Actuator actuator(model);

  actuator.begin();
  actuator.updateArmingDisabled();

  TEST_ASSERT_TRUE(
      model.getArmingDisabled(ARMING_DISABLED_NO_GYRO));

  TEST_ASSERT_FALSE(
      actuator.canActivateMode(MODE_ARMED));
}

void test_actuator_preserves_reboot_required()
{
  Model model;

  setHealthyTestGyro(model);

  model.config.output.protocol = Hal::ESC_PROTOCOL_PWM;
  model.setRebootRequired();

  Actuator actuator(model);

  actuator.begin();
  actuator.updateArmingDisabled();

  TEST_ASSERT_TRUE(
      model.getArmingDisabled(ARMING_DISABLED_REBOOT_REQUIRED));
}

void test_mixer_safe_output_ignores_motor_test()
{
  Model model;

  model.config.output.minCommand = 1000;

  for (size_t i = 0; i < OUTPUT_CHANNELS; ++i)
  {
    model.config.output.channel[i].servo = false;

    model.state.output.disarmed[i] = 1700;
    model.state.output.us[i] = 1700;
  }

  Output::Mixer mixer(model);

  mixer.writeSafeOutput();

  for (size_t i = 0; i < OUTPUT_CHANNELS; ++i)
  {
    TEST_ASSERT_EQUAL_INT16(1000, model.state.output.us[i]);

    TEST_ASSERT_EQUAL_INT16(
        1000,
        model.state.output.disarmed[i]);
  }
}

void test_actuator_blocks_stale_gyro_sample()
{
  Model model;

  setHealthyTestGyro(model);

  model.config.output.protocol = Hal::ESC_PROTOCOL_PWM;

  model.state.gyro.health.used(6500);

  When(Method(ArduinoFake(), micros)).AlwaysReturn(7000UL);

  Actuator actuator(model);

  actuator.begin();
  actuator.updateArmingDisabled();

  TEST_ASSERT_TRUE(
      model.getArmingDisabled(ARMING_DISABLED_NO_GYRO));

  TEST_ASSERT_FALSE(
      actuator.canActivateMode(MODE_ARMED));

  TEST_ASSERT_FALSE(model.state.gyro.health.fault);
}

void test_actuator_blocks_stale_control()
{
  Model model;

  setHealthyTestGyro(model);

  model.config.output.protocol = Hal::ESC_PROTOCOL_PWM;

  model.state.gyro.health.observe(
      true,
      6500,
      2000,
      false);

  When(Method(ArduinoFake(), micros)).AlwaysReturn(7000UL);

  Actuator actuator(model);

  actuator.begin();
  actuator.updateArmingDisabled();

  TEST_ASSERT_TRUE(
      model.getArmingDisabled(ARMING_DISABLED_NO_GYRO));

  TEST_ASSERT_FALSE(
      actuator.canActivateMode(MODE_ARMED));
}

void test_actuator_blocks_zero_control_period()
{
  Model model;

  setHealthyTestGyro(model);

  model.config.output.protocol = Hal::ESC_PROTOCOL_PWM;
  model.state.loopTimer.interval = 0;

  Actuator actuator(model);

  actuator.begin();
  actuator.updateArmingDisabled();

  TEST_ASSERT_TRUE(
      model.getArmingDisabled(ARMING_DISABLED_NO_GYRO));

  TEST_ASSERT_FALSE(
      actuator.canActivateMode(MODE_ARMED));
}

void test_actuator_fresh_control_clears_gyro_inhibit()
{
  Model model;

  setHealthyTestGyro(model);

  model.config.output.protocol = Hal::ESC_PROTOCOL_PWM;

  Actuator actuator(model);

  actuator.begin();

  When(Method(ArduinoFake(), micros)).AlwaysReturn(7000UL);

  actuator.updateArmingDisabled();

  TEST_ASSERT_TRUE(
      model.getArmingDisabled(ARMING_DISABLED_NO_GYRO));

  auto& health = model.state.gyro.health;

  health.observe(true, 7100, 2000, false);

  TEST_ASSERT_TRUE(
      health.acceptControl(7200, 2000, false));

  When(Method(ArduinoFake(), micros)).AlwaysReturn(7300UL);

  actuator.updateArmingDisabled();

  TEST_ASSERT_FALSE(
      model.getArmingDisabled(ARMING_DISABLED_NO_GYRO));

  TEST_ASSERT_FALSE(model.isModeActive(MODE_ARMED));
}

void test_mixer_rejects_stale_armed_control()
{
  Model model;

  setHealthyTestGyro(model);

  model.config.output.minCommand = 1000;
  model.config.output.protocol = Hal::ESC_PROTOCOL_PWM;

  model.updateModes(1u << MODE_ARMED);

  for (size_t i = 0; i < OUTPUT_CHANNELS; ++i)
  {
    model.config.output.channel[i].servo = false;

    model.state.output.disarmed[i] = 1700;
    model.state.output.us[i] = 1700;
  }

  When(Method(ArduinoFake(), micros)).AlwaysReturn(7000UL);

  Output::Mixer mixer(model);

  TEST_ASSERT_EQUAL_INT(0, mixer.update());

  TEST_ASSERT_TRUE(model.state.gyro.health.fault);

  TEST_ASSERT_EQUAL_UINT32(
      1,
      model.state.gyro.health.rejected);

  for (size_t i = 0; i < OUTPUT_CHANNELS; ++i)
  {
    TEST_ASSERT_EQUAL_INT16(
        1000,
        model.state.output.us[i]);

    TEST_ASSERT_EQUAL_INT16(
        1000,
        model.state.output.disarmed[i]);
  }
}

void test_mixer_final_write_rejects_stale_control()
{
  Model model;

  setHealthyTestGyro(model);

  model.config.output.minCommand = 1000;

  model.updateModes(1u << MODE_ARMED);

  for (size_t i = 0; i < OUTPUT_CHANNELS; ++i)
  {
    model.config.output.channel[i].servo = false;
    model.state.output.disarmed[i] = 1800;
    model.state.output.us[i] = 1800;
  }

  float outputs[OUTPUT_CHANNELS] = {};

  When(Method(ArduinoFake(), micros)).AlwaysReturn(7000UL);

  Output::Mixer mixer(model);

  mixer.writeOutput(
      model.state.currentMixer,
      outputs);

  TEST_ASSERT_TRUE(model.state.gyro.health.fault);

  TEST_ASSERT_EQUAL_UINT32(
      1,
      model.state.gyro.health.rejected);

  for (size_t i = 0; i < OUTPUT_CHANNELS; ++i)
  {
    TEST_ASSERT_EQUAL_INT16(
        1000,
        model.state.output.us[i]);

    TEST_ASSERT_EQUAL_INT16(
        1000,
        model.state.output.disarmed[i]);
  }
}

void test_mixer_latched_fault_overrides_motor_test()
{
  Model model;

  setHealthyTestGyro(model);

  model.config.output.minCommand = 1000;
  model.state.gyro.health.fault = true;

  for (size_t i = 0; i < OUTPUT_CHANNELS; ++i)
  {
    model.config.output.channel[i].servo = false;
    model.state.output.disarmed[i] = 1900;
    model.state.output.us[i] = 1900;
  }

  Output::Mixer mixer(model);

  TEST_ASSERT_EQUAL_INT(0, mixer.update());

  for (size_t i = 0; i < OUTPUT_CHANNELS; ++i)
  {
    TEST_ASSERT_EQUAL_INT16(
        1000,
        model.state.output.us[i]);
  }

  TEST_ASSERT_TRUE(model.state.gyro.health.fault);
}

static void setHealthyTestAccel(Model& model)
{
  model.state.accel.present = true;
  model.config.accel.dev = GYRO_AUTO;

  model.config.fusion.mode = FUSION_MAHONY;

  model.state.accel.timer.setInterval(1000);

  model.state.accel.calibrationState =
      CALIBRATION_IDLE;

  model.state.accel.health.observe(true, 1000);
  model.state.accel.health.markFusion(1000);
  model.state.accel.health.aligned = true;

  model.state.attitude.euler.x = 0.0f;
  model.state.attitude.euler.y = 0.0f;
  model.state.attitude.euler.z = 0.0f;
}

void test_attitude_ready_fresh()
{
  Model model;

  setHealthyTestAccel(model);

  TEST_ASSERT_TRUE(model.attitudeReady(1100));
}

void test_attitude_rejects_missing_accel()
{
  Model model;

  setHealthyTestAccel(model);

  model.state.accel.present = false;

  TEST_ASSERT_FALSE(model.attitudeReady(1100));
}

void test_attitude_rejects_stale_accel()
{
  Model model;

  setHealthyTestAccel(model);

  TEST_ASSERT_FALSE(model.attitudeReady(6000));
}

void test_attitude_rejects_disabled_fusion()
{
  Model model;

  setHealthyTestAccel(model);

  model.config.fusion.mode = FUSION_NONE;

  TEST_ASSERT_FALSE(model.attitudeReady(1100));
}

void test_attitude_rejects_invalid_angle()
{
  Model model;

  setHealthyTestAccel(model);

  model.state.attitude.euler.x =
      std::numeric_limits<float>::quiet_NaN();

  TEST_ASSERT_FALSE(model.attitudeReady(1100));
}

void test_attitude_rejects_calibration()
{
  Model model;

  setHealthyTestAccel(model);

  model.state.accel.calibrationState =
      CALIBRATION_UPDATE;

  TEST_ASSERT_FALSE(model.attitudeReady(1100));
}

void test_angle_activation_rejects_stale_attitude()
{
  Model model;

  setHealthyTestGyro(model);
  setHealthyTestAccel(model);

  When(Method(ArduinoFake(), micros))
      .AlwaysReturn(6000UL);

  Actuator actuator(model);

  actuator.begin();

  TEST_ASSERT_FALSE(
      actuator.canActivateMode(MODE_ANGLE));
}

void test_angle_activation_accepts_fresh_attitude()
{
  Model model;

  setHealthyTestGyro(model);
  setHealthyTestAccel(model);

  When(Method(ArduinoFake(), micros))
      .AlwaysReturn(1100UL);

  Actuator actuator(model);

  actuator.begin();

  TEST_ASSERT_TRUE(
      actuator.canActivateMode(MODE_ANGLE));
}

void test_group11_mode_ids_preserved()
{
  TEST_ASSERT_EQUAL(0, MODE_ARMED);
  TEST_ASSERT_EQUAL(1, MODE_AIRMODE);
  TEST_ASSERT_EQUAL(2, MODE_ANGLE);
  TEST_ASSERT_EQUAL(3, MODE_ALTHOLD);
  TEST_ASSERT_EQUAL(7, MODE_BLACKBOX_ERASE);
  TEST_ASSERT_EQUAL(8, MODE_HORIZON);
  TEST_ASSERT_EQUAL(9, MODE_BEGINNER);
  TEST_ASSERT_EQUAL(10, MODE_SPORT);
  TEST_ASSERT_EQUAL(11, MODE_HEADING_HOLD);
}

void test_group11_horizon_requires_attitude()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(1100UL);

  Model model;
  Actuator actuator(model);

  actuator.begin();

  TEST_ASSERT_FALSE(
      actuator.canActivateMode(MODE_HORIZON));

  TEST_ASSERT_FALSE(
      actuator.canActivateMode(MODE_BEGINNER));

  setHealthyTestAccel(model);

  model.state.accel.health.blocked = true;

  TEST_ASSERT_FALSE(
      actuator.canActivateMode(MODE_HORIZON));

  TEST_ASSERT_FALSE(
      actuator.canActivateMode(MODE_BEGINNER));
}

void test_group11_heading_rejected_without_mag()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(1100UL);

  Model model;
  Actuator actuator(model);

  actuator.begin();

  model.updateModes(
      (1u << MODE_ARMED) |
      (1u << MODE_ANGLE));

  model.config.fusion.useMag = 1;

  TEST_ASSERT_FALSE(model.magReady(1100));
  TEST_ASSERT_FALSE(model.headingReady(1100));

  TEST_ASSERT_FALSE(
      actuator.canActivateMode(MODE_HEADING_HOLD));
}

void test_group11_heading_disarm_reset()
{
  Model model;

  model.updateSwitchActive(1u << MODE_HEADING_HOLD);

  model.updateModes(
      (1u << MODE_ARMED) |
      (1u << MODE_ANGLE) |
      (1u << MODE_HEADING_HOLD));

  model.state.mode.headingCaptured = true;
  model.state.mode.headingTarget = 1.2f;

  model.disarm(DISARM_REASON_FAILSAFE);

  TEST_ASSERT_FALSE(model.isModeActive(MODE_ARMED));
  TEST_ASSERT_FALSE(
      model.isModeActive(MODE_HEADING_HOLD));

  TEST_ASSERT_FALSE(model.state.mode.headingCaptured);
  TEST_ASSERT_TRUE(model.state.mode.headingBlocked);

  TEST_ASSERT_FLOAT_WITHIN(
      0.0001f, 0.f, model.state.mode.headingTarget);
}

void test_group11_mag_freshness()
{
  Model model;

  auto& mag = model.state.mag;

  model.config.mag.dev = MAG_DEFAULT;
  mag.present = true;
  mag.sampleValid = true;
  mag.calibrationValid = true;
  mag.calibrationState = CALIBRATION_IDLE;
  mag.timer.rate = 50;
  mag.timer.interval = 20000;
  mag.lastSampleUs = 100000;
  mag.lastChangeUs = 100000;
  mag.adc = VectorFloat(1.f, 2.f, 3.f);

  TEST_ASSERT_TRUE(model.magReady(159999));
  TEST_ASSERT_FALSE(model.magReady(160000));

  mag.sampleValid = false;

  TEST_ASSERT_FALSE(model.magReady(110000));

  mag.sampleValid = true;
  mag.lastSampleUs = 1100000;

  TEST_ASSERT_FALSE(model.magReady(1100000));
}

void test_group11_mag_timer_rollover()
{
  Model model;

  auto& mag = model.state.mag;

  model.config.mag.dev = MAG_DEFAULT;
  mag.present = true;
  mag.sampleValid = true;
  mag.calibrationValid = true;
  mag.calibrationState = CALIBRATION_IDLE;
  mag.timer.rate = 50;
  mag.timer.interval = 20000;
  mag.lastSampleUs = 0xfffffff0u;
  mag.lastChangeUs = 0xfffffff0u;
  mag.adc = VectorFloat(1.f, 2.f, 3.f);

  TEST_ASSERT_TRUE(model.magReady(1000u));
  TEST_ASSERT_FALSE(model.magReady(70000u));
}

void test_group11_sport_conflict()
{
  Model model;
  Actuator actuator(model);

  actuator.begin();

  model.updateSwitchActive(
      (1u << MODE_BEGINNER) |
      (1u << MODE_SPORT));

  TEST_ASSERT_FALSE(
      actuator.canActivateMode(MODE_SPORT));
}

void test_group11_horizon_full_stick()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  Model model;
  model.state.gyro.clock = 1000;
  model.config.gyro.dlpf = GYRO_DLPF_256;
  model.config.loopSync = 1;
  model.config.mixerSync = 1;
  model.config.mixer.type = FC_MIXER_QUADX;
  model.begin();

  Controller controller(model);
  controller.begin();

  model.state.input.ch[AXIS_ROLL] = 1.f;
  model.state.input.ch[AXIS_PITCH] = 0.f;

  model.updateModes(1u << MODE_HORIZON);

  controller.outerLoop();

  const float expected =
      controller.calculateSetpointRate(AXIS_ROLL, 1.f);

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      expected,
      model.state.setpoint.rate[AXIS_ROLL]);
}

void test_group11_beginner_limits()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  Model model;
  model.state.gyro.clock = 1000;
  model.config.gyro.dlpf = GYRO_DLPF_256;
  model.config.loopSync = 1;
  model.config.mixerSync = 1;
  model.config.mixer.type = FC_MIXER_QUADX;
  model.config.level.angleLimit = 45;
  model.config.level.rateLimit = 360;
  model.begin();

  Controller controller(model);
  controller.begin();

  model.state.input.ch[AXIS_ROLL] = 1.f;
  model.state.input.ch[AXIS_YAW] = 1.f;
  model.state.input.ch[AXIS_THRUST] = 0.3f;

  model.updateModes(
      (1u << MODE_ANGLE) |
      (1u << MODE_BEGINNER));

  controller.outerLoop();

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      Utils::toRad(20.f),
      model.state.setpoint.angle[AXIS_ROLL]);

  TEST_ASSERT_TRUE(
      std::fabs(model.state.setpoint.rate[AXIS_ROLL]) <=
      Utils::toRad(120.f) + 0.001f);

  TEST_ASSERT_TRUE(
      std::fabs(model.state.setpoint.rate[AXIS_YAW]) <=
      Utils::toRad(90.f) + 0.001f);

  TEST_ASSERT_FLOAT_WITHIN(
      0.001f,
      0.3f,
      model.state.setpoint.rate[AXIS_THRUST]);
}

void test_airmode_clears_on_switch_disarm()
{
  Model model;
  Actuator actuator(model);

  actuator.begin();

  auto& condition = model.config.conditions[0];
  condition.id = MODE_AIRMODE;
  condition.ch = AXIS_AUX_1;
  condition.min = 1300;
  condition.max = 1700;

  model.state.input.us[AXIS_AUX_1] = 1500;
  model.state.mode.airmodeAllowed = true;

  model.updateModes(
      (1u << MODE_ARMED) |
      (1u << MODE_AIRMODE));

  actuator.updateModeMask();
  actuator.updateAirMode();

  TEST_ASSERT_FALSE(model.isModeActive(MODE_ARMED));
  TEST_ASSERT_FALSE(model.isModeActive(MODE_AIRMODE));
  TEST_ASSERT_FALSE(model.state.mode.airmodeAllowed);
  TEST_ASSERT_TRUE(model.isSwitchActive(MODE_AIRMODE));

  actuator.updateModeMask();

  TEST_ASSERT_FALSE(model.isModeActive(MODE_AIRMODE));
}

void test_airmode_forced_disarm_resets_permission()
{
  Model model;

  model.state.mode.airmodeAllowed = true;

  model.updateModes(
      (1u << MODE_ARMED) |
      (1u << MODE_AIRMODE));

  model.disarm(DISARM_REASON_FAILSAFE);

  TEST_ASSERT_FALSE(model.isModeActive(MODE_ARMED));
  TEST_ASSERT_FALSE(model.isModeActive(MODE_AIRMODE));
  TEST_ASSERT_FALSE(model.state.mode.airmodeAllowed);
}

void test_airmode_requires_threshold_after_rearm()
{
  Model model;
  Actuator actuator(model);

  actuator.begin();

  model.config.input.airModeActivateThreshold = 40;
  model.state.mode.airmodeAllowed = true;

  model.disarm(DISARM_REASON_FAILSAFE);
  model.updateModes(1u << MODE_ARMED);

  model.state.input.us[AXIS_THRUST] = 1000;
  actuator.updateAirMode();

  TEST_ASSERT_FALSE(
      actuator.canActivateMode(MODE_AIRMODE));

  model.state.input.us[AXIS_THRUST] = 1400;
  actuator.updateAirMode();

  TEST_ASSERT_FALSE(
      actuator.canActivateMode(MODE_AIRMODE));

  model.state.input.us[AXIS_THRUST] = 1401;
  actuator.updateAirMode();

  TEST_ASSERT_TRUE(
      actuator.canActivateMode(MODE_AIRMODE));
}

void test_angle_requires_switch_cycle_after_loss()
{
  Model model;

  setHealthyTestGyro(model);
  setHealthyTestAccel(model);

  Actuator actuator(model);

  actuator.begin();

  auto& condition = model.config.conditions[0];

  condition.id = MODE_ANGLE;
  condition.ch = AXIS_AUX_1;
  condition.min = 1300;
  condition.max = 1700;

  model.state.input.us[AXIS_AUX_1] = 1500;

  model.updateModes(
      (1u << MODE_ARMED) |
      (1u << MODE_ANGLE));

  When(Method(ArduinoFake(), micros))
      .AlwaysReturn(6000UL);

  actuator.updateModeMask();

  TEST_ASSERT_FALSE(
      model.isModeActive(MODE_ANGLE));

  TEST_ASSERT_TRUE(
      model.state.accel.health.blocked);

  model.state.accel.health.observe(true, 6100);
  model.state.accel.health.markFusion(6100);

  When(Method(ArduinoFake(), micros))
      .AlwaysReturn(6200UL);

  actuator.updateModeMask();

  TEST_ASSERT_FALSE(
      model.isModeActive(MODE_ANGLE));

  model.state.input.us[AXIS_AUX_1] = 1000;

  actuator.updateModeMask();

  TEST_ASSERT_FALSE(
      model.state.accel.health.blocked);

  model.state.input.us[AXIS_AUX_1] = 1500;

  actuator.updateModeMask();

  TEST_ASSERT_TRUE(
      model.isModeActive(MODE_ANGLE));
}

void test_pid_zero_rate_invalid()
{
  Control::Pid pid;

  pid.rate = 0.0f;
  pid.begin();

  TEST_ASSERT_FALSE(pid.valid());

  TEST_ASSERT_EQUAL_FLOAT(
      0.0f,
      pid.update(1.0f, 0.0f));
}

void test_pid_negative_rate_invalid()
{
  Control::Pid pid;

  pid.rate = -1000.0f;
  pid.begin();

  TEST_ASSERT_FALSE(pid.valid());
}

void test_pid_first_measurement_no_derivative_kick()
{
  Control::Pid pid;

  pid.rate = 1000.0f;
  pid.Kp = 0.0f;
  pid.Ki = 0.0f;
  pid.Kd = 0.01f;

  pid.begin();

  pid.update(0.0f, 2.0f);

  TEST_ASSERT_FLOAT_WITHIN(
      0.00001f,
      0.0f,
      pid.dTerm);

  TEST_ASSERT_TRUE(pid.valid());
}

void test_pid_first_setpoint_no_feedforward_kick()
{
  Control::Pid pid;

  pid.rate = 1000.0f;
  pid.Kf = 0.01f;
  pid.ftermDerivative = true;

  pid.begin();

  pid.update(2.0f, 0.0f);

  TEST_ASSERT_FLOAT_WITHIN(
      0.00001f,
      0.0f,
      pid.fTerm);
}

void test_pid_derivative_on_measurement()
{
  Control::Pid pid;

  pid.rate = 1000.0f;
  pid.Kp = 0.0f;
  pid.Ki = 0.0f;
  pid.Kd = 0.001f;

  pid.begin();

  pid.update(0.0f, 1.0f);
  pid.update(0.0f, 1.1f);

  TEST_ASSERT_FLOAT_WITHIN(
      0.0001f,
      -0.1f,
      pid.dTerm);
}

void test_pid_setpoint_step_no_d_kick()
{
  Control::Pid pid;

  pid.rate = 1000.0f;
  pid.Kd = 0.01f;

  pid.begin();

  pid.update(0.0f, 1.0f);
  pid.update(3.0f, 1.0f);

  TEST_ASSERT_FLOAT_WITHIN(
      0.00001f,
      0.0f,
      pid.dTerm);
}

void test_pid_reset_history()
{
  Control::Pid pid;

  pid.rate = 1000.0f;
  pid.Kd = 0.01f;

  pid.begin();

  pid.update(0.0f, 1.0f);
  pid.update(0.0f, 2.0f);

  pid.resetHistory();

  pid.update(0.0f, 5.0f);

  TEST_ASSERT_FLOAT_WITHIN(
      0.00001f,
      0.0f,
      pid.dTerm);
}

void test_pid_nan_measurement_rejected()
{
  Control::Pid pid;

  pid.rate = 1000.0f;
  pid.begin();

  const float output =
      pid.update(
          0.0f,
          std::numeric_limits<float>::quiet_NaN());

  TEST_ASSERT_EQUAL_FLOAT(0.0f, output);
  TEST_ASSERT_FALSE(pid.valid());
}

void test_pid_infinite_setpoint_rejected()
{
  Control::Pid pid;

  pid.rate = 1000.0f;
  pid.begin();

  const float output =
      pid.update(
          std::numeric_limits<float>::infinity(),
          0.0f);

  TEST_ASSERT_EQUAL_FLOAT(0.0f, output);
  TEST_ASSERT_FALSE(pid.valid());
}

void test_pid_invalid_limits_rejected()
{
  Control::Pid pid;

  pid.rate = 1000.0f;
  pid.oLimitLow = 1.0f;
  pid.oLimitHigh = -1.0f;

  pid.begin();
  pid.update(1.0f, 0.0f);

  TEST_ASSERT_FALSE(pid.valid());
}

void test_pid_saturation_stops_integration()
{
  Control::Pid pid;

  pid.rate = 1000.0f;
  pid.Ki = 1.0f;

  pid.begin();

  pid.iTerm = 0.1f;
  pid.outputSaturated = true;

  pid.update(1.0f, 0.0f);

  TEST_ASSERT_FLOAT_WITHIN(
      0.00001f,
      0.1f,
      pid.iTerm);
}

void test_pid_integral_clamping()
{
  Control::Pid pid;

  pid.rate = 1000.0f;
  pid.Ki = 10.0f;

  pid.iLimitLow = -0.2f;
  pid.iLimitHigh = 0.2f;

  pid.begin();

  for (int i = 0; i < 1000; ++i)
  {
    pid.update(1.0f, 0.0f);
  }

  TEST_ASSERT_FLOAT_WITHIN(
      0.00001f,
      0.2f,
      pid.iTerm);
}

void test_pid_fault_requires_reinitialization()
{
  Control::Pid pid;

  pid.rate = 1000.0f;
  pid.begin();

  pid.update(
      std::numeric_limits<float>::quiet_NaN(),
      0.0f);

  TEST_ASSERT_FALSE(pid.valid());

  pid.update(0.0f, 0.0f);

  TEST_ASSERT_FALSE(pid.valid());

  pid.begin();

  TEST_ASSERT_TRUE(pid.valid());
}

void test_controller_invalid_gyro_measurement()
{
  When(Method(ArduinoFake(), micros))
      .AlwaysReturn(0UL);

  Model model;

  model.state.gyro.clock = 1000;
  model.config.gyro.dlpf = GYRO_DLPF_256;
  model.config.loopSync = 1;
  model.config.mixerSync = 1;
  model.config.mixer.type = FC_MIXER_QUADX;

  model.begin();

  Controller controller(model);

  controller.begin();

  model.state.gyro.adc.set(
      AXIS_ROLL,
      std::numeric_limits<float>::quiet_NaN());

  TEST_ASSERT_EQUAL_INT(0, controller.update());

  TEST_ASSERT_FALSE(
      model.state.innerPid[AXIS_ROLL].valid());
}

static void prepareAngle(Model& m)
{
  m.state.gyro.clock = 1000;
  m.config.loopSync = 1;
  m.config.mixerSync = 1;
  m.config.mixer.type = FC_MIXER_QUADX;
  m.config.level.angleLimit = 55;
  m.config.level.rateLimit = 300;
  m.begin();
  setHealthyTestGyro(m);
  setHealthyTestAccel(m);
}

void test_angle_inclination_and_limits()
{
  Model m;
  prepareAngle(m);
  Actuator a(m);
  a.begin();
  m.config.arming.smallAngle = 25;
  m.state.attitude.euler = VectorFloat{Utils::toRad(20.f), Utils::toRad(20.f), 0.f};
  a.updateArmingDisabled();
  TEST_ASSERT_TRUE(m.getArmingDisabled(ARMING_DISABLED_ANGLE));
  m.state.attitude.euler.y = 0.f;
  a.updateArmingDisabled();
  TEST_ASSERT_FALSE(m.getArmingDisabled(ARMING_DISABLED_ANGLE));
  m.config.level.angleLimit = 90;
  TEST_ASSERT_FALSE(a.canActivateMode(MODE_ANGLE));
  m.config.level.angleLimit = 55;
  m.config.level.rateLimit = -1;
  TEST_ASSERT_FALSE(a.canActivateMode(MODE_ANGLE));
  m.config.level.rateLimit = 300;
  m.config.pid[FC_PID_LEVEL].P = 0;
  TEST_ASSERT_FALSE(a.canActivateMode(MODE_ANGLE));
}

void test_angle_diagonal_and_level_response()
{
  Model m;
  prepareAngle(m);
  Controller c(m);
  c.begin();
  m.updateModes(1u << MODE_ANGLE);
  m.state.input.ch[0] = 1.f;
  m.state.input.ch[1] = -1.f;
  m.state.input.ch[2] = 0.3f;
  TEST_ASSERT_EQUAL_INT(1, c.update());
  const auto& sp = m.state.setpoint;
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, Utils::toRad(55.f), sp.angle.getMagnitude());
  TEST_ASSERT_TRUE(sp.angle.x > 0.f && sp.angle.y < 0.f);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, c.calculateSetpointRate(AXIS_YAW, 0.3f), sp.rate[2]);
  m.state.input.ch[0] = m.state.input.ch[1] = 0.f;
  m.state.attitude.euler.x = 0.2f;
  m.state.attitude.euler.y = -0.2f;
  for (int i = 0; i < 30; ++i) TEST_ASSERT_EQUAL_INT(1, c.update());
  TEST_ASSERT_TRUE(sp.rate[0] < 0.f && sp.rate[1] > 0.f);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.f, sp.angle.getMagnitude());
}

void test_angle_transition_and_fault()
{
  Model m;
  prepareAngle(m);
  Controller c(m);
  c.begin();
  m.updateModes(1u << MODE_ARMED);
  m.state.input.ch[0] = 0.15f;
  TEST_ASSERT_EQUAL_INT(1, c.update());
  auto& s = m.state;
  const float oldRate = s.setpoint.rate[0];
  m.updateModes((1u << MODE_ARMED) | (1u << MODE_ANGLE));
  s.input.ch[0] = 0.f;
  s.outerPid[0].iTerm = 0.4f;
  TEST_ASSERT_EQUAL_INT(1, c.update());
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, oldRate, s.setpoint.rate[0]);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.f, s.outerPid[0].iTerm);
  for (int i = 0; i < 60; ++i) TEST_ASSERT_EQUAL_INT(1, c.update());
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.f, s.setpoint.rate[0]);
  s.input.ch[0] = 0.15f;
  When(Method(ArduinoFake(), micros)).AlwaysReturn(6000UL);
  TEST_ASSERT_EQUAL_INT(1, c.update());
  TEST_ASSERT_FALSE(m.isModeActive(MODE_ANGLE));
  TEST_ASSERT_TRUE(m.isModeActive(MODE_ARMED));
  TEST_ASSERT_TRUE(s.accel.health.blocked);
  TEST_ASSERT_FALSE(m.getRebootRequired());
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.f, s.setpoint.rate[0]);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.f, s.innerPid[0].fTerm);
  s.input.rxLoss = true;
  TEST_ASSERT_EQUAL_INT(1, c.update());
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, oldRate, s.setpoint.rate[0]);
}

void test_angle_gravity_qualification()
{
  Utils::AccelHealth h{};
  h.qualify(true, true, 249999u);
  TEST_ASSERT_FALSE(h.aligned);
  h.qualify(true, false, 1u);
  h.qualify(true, true, 250000u);
  TEST_ASSERT_TRUE(h.aligned);
  h.qualify(false, false, 499999u);
  TEST_ASSERT_TRUE(h.aligned);
  h.qualify(false, false, 1u);
  TEST_ASSERT_FALSE(h.aligned);
  TEST_ASSERT_EQUAL_UINT32(2, h.rejectedCorrections);
  h.blocked = true;
  h.invalidate();
  TEST_ASSERT_TRUE(h.blocked);
  TEST_ASSERT_FALSE(h.fused);
}

void test_angle_fusion_pipeline()
{
  Model m;
  prepareAngle(m);
  auto& s = m.state;
  When(Method(ArduinoFake(), millis)).AlwaysReturn(0UL);
  m.logger.begin(128);
  Control::Fusion f(m);
  TEST_ASSERT_EQUAL_INT(1, f.begin());
  s.accel.adc.store({0.f, 0.f, ACCEL_G});
  uint32_t now = UINT32_MAX - 100000u;
  for (int i = 0; i < 300; ++i)
  {
    now += 1000u;
    s.accel.health.observe(true, now);
    TEST_ASSERT_EQUAL_INT(1, f.update());
    s.accel.health.markFusion(now);
    if (i == 0) TEST_ASSERT_FALSE(m.attitudeReady(now));
  }
  TEST_ASSERT_TRUE(m.attitudeReady(now));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.f, s.accel.world.z);
  TEST_ASSERT_EQUAL_INT(0, f.update());
  s.attitude.rate.z = 1.f;
  s.accel.adc.store({0.f, 0.f, 2.f * ACCEL_G});
  now += 3000;
  s.accel.health.observe(true, now);
  TEST_ASSERT_EQUAL_INT(1, f.update());
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.003f, s.attitude.euler.z);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, ACCEL_G, s.accel.world.z);
  s.accel.health.markFusion(now);
  s.attitude.rate.x = std::numeric_limits<float>::quiet_NaN();
  s.accel.health.observe(true, now + 1000);
  TEST_ASSERT_EQUAL_INT(0, f.update());
  TEST_ASSERT_TRUE(std::isfinite(s.attitude.euler.x));
}

void test_angle_calibration_preserves_bias_on_motion()
{
  Model m;
  prepareAngle(m);
  Sensor::AccelSensor sensor(m);
  auto& s = m.state.accel;
  s.scale = ACCEL_G / 2048.f;
  s.bias.x = 0.123f;
  s.biasAlpha = 0.005f;
  s.raw = VectorInt16{2048, 0, 0};
  s.calibrationState = CALIBRATION_START;
  sensor.reload(MODEL_CHANGE_ACCEL);
  sensor.reload(MODEL_CHANGE_FILTER);
  for (int i = 0; i < 2100; ++i) TEST_ASSERT_EQUAL_INT(1, sensor.filter());
  TEST_ASSERT_EQUAL_INT(CALIBRATION_UPDATE, s.calibrationState);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.123f, s.bias.x);
  TEST_ASSERT_FALSE(s.health.aligned);
}

static void test_altitude_pressure_limits()
{
  using Health = Espfc::Utils::AltitudeHealth;

  TEST_ASSERT_TRUE(Health::validPressure(101325.f));
  TEST_ASSERT_TRUE(Health::validPressure(30000.f));
  TEST_ASSERT_TRUE(Health::validPressure(110000.f));

  TEST_ASSERT_FALSE(Health::validPressure(0.f));
  TEST_ASSERT_FALSE(Health::validPressure(-1.f));
  TEST_ASSERT_FALSE(Health::validPressure(120000.f));
  TEST_ASSERT_FALSE(Health::validPressure(NAN));
  TEST_ASSERT_FALSE(Health::validPressure(INFINITY));
}

static void test_altitude_temperature_limits()
{
  using Health = Espfc::Utils::AltitudeHealth;

  TEST_ASSERT_TRUE(Health::validTemperature(25.f));
  TEST_ASSERT_TRUE(Health::validTemperature(-40.f));
  TEST_ASSERT_TRUE(Health::validTemperature(85.f));

  TEST_ASSERT_FALSE(Health::validTemperature(-50.f));
  TEST_ASSERT_FALSE(Health::validTemperature(100.f));
  TEST_ASSERT_FALSE(Health::validTemperature(NAN));
}

static void test_altitude_requires_good_samples()
{
  Espfc::Utils::AltitudeHealth health;

  for (uint32_t i = 1; i < 5; ++i)
  {
    health.acceptBaro(i * 20000u);

    TEST_ASSERT_FALSE(
      health.baroFresh(i * 20000u));
  }

  health.acceptBaro(100000u);

  TEST_ASSERT_TRUE(health.baroFresh(100000u));
  TEST_ASSERT_FALSE(health.readyAt(100000u));

  health.acceptEstimate(100000u);

  TEST_ASSERT_TRUE(health.readyAt(100000u));
}

static void test_altitude_stale_baro()
{
  Espfc::Utils::AltitudeHealth health;

  for (uint32_t i = 1; i <= 5; ++i)
  {
    health.acceptBaro(i * 20000u);
  }

  health.acceptEstimate(350000u);

  TEST_ASSERT_TRUE(health.readyAt(350000u));
  TEST_ASSERT_FALSE(health.readyAt(350001u));
}

static void test_altitude_stale_estimate()
{
  Espfc::Utils::AltitudeHealth health;

  for (uint32_t i = 1; i <= 5; ++i)
  {
    health.acceptBaro(i * 20000u);
  }

  health.acceptEstimate(100000u);

  TEST_ASSERT_TRUE(health.readyAt(200000u));
  TEST_ASSERT_FALSE(health.readyAt(200001u));
}

static void test_altitude_invalidates_and_recovers()
{
  Espfc::Utils::AltitudeHealth health;

  for (uint32_t i = 1; i <= 5; ++i)
  {
    health.acceptBaro(i * 20000u);
  }

  health.acceptEstimate(100000u);
  health.blocked = true;
  health.invalidate();

  TEST_ASSERT_FALSE(health.readyAt(100000u));
  TEST_ASSERT_EQUAL_UINT8(0, health.goodSamples);
  TEST_ASSERT_EQUAL_UINT32(1, health.errors);

  for (uint32_t i = 6; i <= 10; ++i)
  {
    health.acceptBaro(i * 20000u);
  }

  health.acceptEstimate(200000u);

  TEST_ASSERT_TRUE(health.readyAt(200000u));
  TEST_ASSERT_TRUE(health.blocked);
}

static void test_altitude_timer_wrap()
{
  Espfc::Utils::AltitudeHealth health;

  const uint32_t start = UINT32_MAX - 100000u;

  for (uint32_t i = 0; i < 5; ++i)
  {
    health.acceptBaro(start + i * 20000u);
  }

  health.acceptEstimate(start + 80000u);

  TEST_ASSERT_TRUE(health.readyAt(10000u));
  TEST_ASSERT_FALSE(health.readyAt(300000u));
}

static void test_altitude_capture()
{
  Espfc::Utils::AltitudeCommand command;

  const float velocity =
    command.update(0.f, 10.f, 0.8f);

  TEST_ASSERT_TRUE(command.active);
  TEST_ASSERT_FALSE(command.moving);

  TEST_ASSERT_FLOAT_WITHIN(
    0.0001f, 10.f, command.target);

  TEST_ASSERT_FLOAT_WITHIN(
    0.0001f, 0.f, velocity);
}

static void test_altitude_corrects_downward_drift()
{
  Espfc::Utils::AltitudeCommand command;

  command.update(0.f, 10.f, 0.8f);

  const float velocity =
    command.update(0.f, 9.5f, 0.8f);

  TEST_ASSERT_FLOAT_WITHIN(
    0.0001f, 0.4f, velocity);
}

static void test_altitude_corrects_upward_drift()
{
  Espfc::Utils::AltitudeCommand command;

  command.update(0.f, 10.f, 0.8f);

  const float velocity =
    command.update(0.f, 10.5f, 0.8f);

  TEST_ASSERT_FLOAT_WITHIN(
    0.0001f, -0.4f, velocity);
}

static void test_altitude_deadband()
{
  using Command = Espfc::Utils::AltitudeCommand;

  TEST_ASSERT_TRUE(Command::centered(0.f));
  TEST_ASSERT_TRUE(Command::centered(0.1f));
  TEST_ASSERT_TRUE(Command::centered(-0.1f));

  TEST_ASSERT_FALSE(Command::centered(0.11f));
  TEST_ASSERT_FALSE(Command::centered(-0.11f));

  TEST_ASSERT_FLOAT_WITHIN(
    0.0001f, 0.f, Command::climbRate(0.05f));

  TEST_ASSERT_FLOAT_WITHIN(
    0.0001f, 0.f, Command::climbRate(-0.05f));
}

static void test_altitude_climb_limits()
{
  using Command = Espfc::Utils::AltitudeCommand;

  TEST_ASSERT_FLOAT_WITHIN(
    0.0001f, 1.5f, Command::climbRate(1.f));

  TEST_ASSERT_FLOAT_WITHIN(
    0.0001f, -1.f, Command::climbRate(-1.f));

  TEST_ASSERT_FLOAT_WITHIN(
    0.0001f, 1.5f, Command::climbRate(2.f));

  TEST_ASSERT_FLOAT_WITHIN(
    0.0001f, -1.f, Command::climbRate(-2.f));
}

static void test_altitude_recaptures_after_climb()
{
  Espfc::Utils::AltitudeCommand command;

  command.update(0.f, 10.f, 0.8f);
  command.update(0.7f, 11.f, 0.8f);
  command.update(0.7f, 12.f, 0.8f);

  const float stopped =
    command.update(0.f, 12.2f, 0.8f);

  TEST_ASSERT_FLOAT_WITHIN(
    0.0001f, 0.f, stopped);

  TEST_ASSERT_FLOAT_WITHIN(
    0.0001f, 12.2f, command.target);

  TEST_ASSERT_FLOAT_WITHIN(
    0.0001f, 0.16f,
    command.update(0.f, 12.f, 0.8f));
}

static void test_altitude_correction_limit()
{
  Espfc::Utils::AltitudeCommand command;

  command.update(0.f, 10.f, 0.8f);

  TEST_ASSERT_FLOAT_WITHIN(
    0.0001f, 1.f,
    command.update(0.f, 0.f, 0.8f));

  TEST_ASSERT_FLOAT_WITHIN(
    0.0001f, -1.f,
    command.update(0.f, 20.f, 0.8f));
}

static void test_altitude_invalid_inputs()
{
  Espfc::Utils::AltitudeCommand command;

  command.update(0.f, 10.f, 0.8f);

  TEST_ASSERT_FLOAT_WITHIN(
    0.0001f, 0.f,
    command.update(NAN, 10.f, 0.8f));

  TEST_ASSERT_FALSE(command.active);

  command.update(0.f, 10.f, 0.8f);
  command.update(0.f, INFINITY, 0.8f);

  TEST_ASSERT_FALSE(command.active);

  command.update(0.f, 10.f, 0.f);

  TEST_ASSERT_FALSE(command.active);
}

static void test_altitude_reset()
{
  Espfc::Utils::AltitudeCommand command;

  command.update(0.f, 10.f, 0.8f);
  command.update(0.8f, 11.f, 0.8f);

  command.reset();

  TEST_ASSERT_FALSE(command.active);
  TEST_ASSERT_FALSE(command.moving);

  TEST_ASSERT_FLOAT_WITHIN(
    0.0001f, 0.f, command.target);

  TEST_ASSERT_FLOAT_WITHIN(
    0.0001f, 0.f,
    command.update(0.f, 3.f, 0.8f));

  TEST_ASSERT_FLOAT_WITHIN(
    0.0001f, 3.f, command.target);
}
void test_group12_baro_telemetry_readiness()
{
  Model model;

  model.config.baro.dev = BARO_BMP280;
  model.state.baro.present = true;
  model.state.baro.rate = 50;
  model.state.baro.altitudeBiasSamples = 0;
  model.state.baro.altitudeGround = 2.5f;
  model.state.baro.vario = 0.1f;
  model.state.baro.pressureRaw = 101325.0f;

  auto& health = model.state.altitude.health;

  TEST_ASSERT_FALSE(model.baroTelemetryReady(100000u));

  for (uint32_t i = 1; i <= 4; ++i)
  {
    health.acceptBaro(i * 20000u);
  }

  TEST_ASSERT_FALSE(model.baroTelemetryReady(80000u));

  health.acceptBaro(100000u);

  TEST_ASSERT_TRUE(model.baroTelemetryReady(100000u));

  model.state.baro.altitudeBiasSamples = 1;
  TEST_ASSERT_FALSE(model.baroTelemetryReady(100000u));

  model.state.baro.altitudeBiasSamples = 0;
  TEST_ASSERT_TRUE(model.baroTelemetryReady(100000u));

  model.state.baro.present = false;
  TEST_ASSERT_FALSE(model.baroTelemetryReady(100000u));

  model.state.baro.present = true;
  model.config.baro.dev = BARO_NONE;
  TEST_ASSERT_FALSE(model.baroTelemetryReady(100000u));
}

void test_group12_baro_telemetry_stale_and_invalid()
{
  Model model;

  model.config.baro.dev = BARO_BMP280;
  model.state.baro.present = true;
  model.state.baro.rate = 50;
  model.state.baro.altitudeBiasSamples = 0;
  model.state.baro.altitudeGround = 1.0f;
  model.state.baro.vario = 0.0f;
  model.state.baro.pressureRaw = 101325.0f;

  auto& health = model.state.altitude.health;

  for (uint32_t i = 1; i <= 5; ++i)
  {
    health.acceptBaro(i * 20000u);
  }

  TEST_ASSERT_TRUE(model.baroTelemetryReady(350000u));
  TEST_ASSERT_FALSE(model.baroTelemetryReady(350001u));

  model.state.baro.pressureRaw = 0.0f;
  TEST_ASSERT_FALSE(model.baroTelemetryReady(100000u));

  model.state.baro.pressureRaw = 101325.0f;
  model.state.baro.vario = NAN;
  TEST_ASSERT_FALSE(model.baroTelemetryReady(100000u));

  model.state.baro.vario = 0.0f;
  model.state.baro.altitudeGround = NAN;
  TEST_ASSERT_FALSE(model.baroTelemetryReady(100000u));

  model.state.baro.altitudeGround = 1.0f;
  health.invalidate();

  TEST_ASSERT_FALSE(model.baroTelemetryReady(100000u));

  for (uint32_t i = 1; i <= 5; ++i)
  {
    health.acceptBaro(100000u + i * 20000u);
  }

  TEST_ASSERT_TRUE(model.baroTelemetryReady(200000u));
}

void test_group12_battery_diagnostic_readiness()
{
  BatteryState battery{};

  TEST_ASSERT_FALSE(battery.diagnosticReady(1000u));

  battery.voltageSampled = true;
  battery.lastVoltageMs = 1000u;
  battery.voltage = 11.7f;
  battery.cellVoltage = 3.9f;
  battery.percentage = 62.5f;
  battery.cells = 3;
  battery.samples = 0;

  TEST_ASSERT_TRUE(battery.diagnosticReady(1000u));
  TEST_ASSERT_TRUE(battery.diagnosticReady(1500u));
  TEST_ASSERT_FALSE(battery.diagnosticReady(1501u));

  battery.samples = 1;
  TEST_ASSERT_FALSE(battery.diagnosticReady(1000u));

  battery.samples = 0;
  battery.cells = 0;
  TEST_ASSERT_FALSE(battery.diagnosticReady(1000u));

  battery.cells = 7;
  TEST_ASSERT_FALSE(battery.diagnosticReady(1000u));

  battery.cells = 3;
  battery.voltage = 0.0f;
  TEST_ASSERT_FALSE(battery.diagnosticReady(1000u));

  battery.voltage = 11.7f;
  battery.voltageSampled = false;
  TEST_ASSERT_FALSE(battery.diagnosticReady(1000u));
}

void test_group12_battery_diagnostic_timer_wrap()
{
  BatteryState battery{};

  battery.voltageSampled = true;
  battery.lastVoltageMs = UINT32_MAX - 99u;
  battery.voltage = 11.7f;
  battery.cells = 3;
  battery.samples = 0;

  TEST_ASSERT_TRUE(battery.diagnosticReady(100u));
  TEST_ASSERT_FALSE(battery.diagnosticReady(401u));
}

static void group14PrepareSwitch(Model& model)
{
  for (size_t i = 0; i < ACTUATOR_CONDITIONS; ++i)
  {
    model.config.conditions[i] =
        ActuatorCondition{};
  }

  for (size_t i = 0; i < SCALER_COUNT; ++i)
  {
    model.config.scaler[i].dimension = 0;
  }

  auto& condition = model.config.conditions[4];

  condition.id = MODE_POSITION_HOLD;
  condition.ch = AXIS_AUX_4;

  condition.min = 1700;
  condition.max = 2100;

  condition.logicMode = 0;
  condition.linkId = 0;

  model.state.input.channelCount = 8;

  model.config.input.channel[AXIS_AUX_4].map =
      AXIS_AUX_4;

  model.config.input.channel[AXIS_AUX_4].min =
      1000;

  model.config.input.channel[AXIS_AUX_4].max =
      2000;

  model.state.input.raw[AXIS_AUX_4] = 1000;
}

void test_group14_mode_numbering()
{
  TEST_ASSERT_EQUAL(0, MODE_ARMED);
  TEST_ASSERT_EQUAL(2, MODE_ANGLE);
  TEST_ASSERT_EQUAL(3, MODE_ALTHOLD);
  TEST_ASSERT_EQUAL(11, MODE_HEADING_HOLD);
  TEST_ASSERT_EQUAL(12, MODE_POSITION_HOLD);
  TEST_ASSERT_EQUAL(13, MODE_COUNT);
}

void test_group14_switch_unconfigured()
{
  Model model;

  bool requested = true;

  TEST_ASSERT_FALSE(
      model.positionSwitch(requested));

  TEST_ASSERT_FALSE(requested);
}

void test_group14_switch_valid()
{
  Model model;

  group14PrepareSwitch(model);

  bool requested = true;

  TEST_ASSERT_TRUE(
      model.positionSwitch(requested));

  TEST_ASSERT_FALSE(requested);

  model.state.input.raw[AXIS_AUX_4] = 1900;

  TEST_ASSERT_TRUE(
      model.positionSwitch(requested));

  TEST_ASSERT_TRUE(requested);
}

void test_group14_switch_invalid_raw()
{
  Model model;

  group14PrepareSwitch(model);

  model.state.input.raw[AXIS_AUX_4] = 3000;

  bool requested = true;

  TEST_ASSERT_FALSE(
      model.positionSwitch(requested));

  TEST_ASSERT_FALSE(requested);
}

void test_group14_switch_missing_channel()
{
  Model model;

  group14PrepareSwitch(model);

  model.state.input.channelCount = 6;

  bool requested = true;

  TEST_ASSERT_FALSE(
      model.positionSwitch(requested));
}

void test_group14_switch_duplicate()
{
  Model model;

  group14PrepareSwitch(model);

  model.config.conditions[5] =
      model.config.conditions[4];

  bool requested = true;

  TEST_ASSERT_FALSE(
      model.positionSwitch(requested));
}

void test_group14_switch_shared_channel()
{
  Model model;

  group14PrepareSwitch(model);

  model.config.conditions[5] =
      model.config.conditions[4];

  model.config.conditions[5].id = MODE_ARMED;

  bool requested = true;

  TEST_ASSERT_FALSE(
      model.positionSwitch(requested));
}

void test_group14_switch_invalid_calibration()
{
  Model model;

  group14PrepareSwitch(model);

  model.config.input.channel[AXIS_AUX_4].max =
      1000;

  bool requested = true;

  TEST_ASSERT_FALSE(
      model.positionSwitch(requested));
}

void test_group14_switch_invalid_mapping()
{
  Model model;

  group14PrepareSwitch(model);

  model.config.input.channel[AXIS_AUX_4].map =
      12;

  bool requested = true;

  TEST_ASSERT_FALSE(
      model.positionSwitch(requested));
}

void test_group14_position_disarm()
{
  Model model;

  model.updateModes(
      (1u << MODE_ARMED) |
      (1u << MODE_ANGLE) |
      (1u << MODE_ALTHOLD) |
      (1u << MODE_POSITION_HOLD));

  model.disarm(DISARM_REASON_SWITCH);

  TEST_ASSERT_FALSE(
      model.isModeActive(MODE_ARMED));

  TEST_ASSERT_FALSE(
      model.isModeActive(MODE_POSITION_HOLD));

  TEST_ASSERT_FALSE(
      model.positionRoute.released());
}

void test_group14_generic_activation_blocked()
{
  Model model;

  Control::Actuator actuator(model);

  TEST_ASSERT_FALSE(
      actuator.canActivateMode(
          MODE_POSITION_HOLD));
}

void test_group14_position_reset_preserves_angle()
{
  Model model;

  model.updateModes(
      (1u << MODE_ARMED) |
      (1u << MODE_ANGLE) |
      (1u << MODE_ALTHOLD) |
      (1u << MODE_POSITION_HOLD));

  model.resetPositionHold();

  TEST_ASSERT_FALSE(
      model.isModeActive(MODE_POSITION_HOLD));

  TEST_ASSERT_TRUE(
      model.isModeActive(MODE_ANGLE));

  TEST_ASSERT_TRUE(
      model.isModeActive(MODE_ALTHOLD));

  TEST_ASSERT_TRUE(
      model.isModeActive(MODE_ARMED));
}
int main(int argc, char** argv)
{
  UNITY_BEGIN();
  RUN_TEST(test_group14_mode_numbering);
  RUN_TEST(test_group14_switch_unconfigured);
  RUN_TEST(test_group14_switch_valid);
  RUN_TEST(test_group14_switch_invalid_raw);
  RUN_TEST(test_group14_switch_missing_channel);
  RUN_TEST(test_group14_switch_duplicate);
  RUN_TEST(test_group14_switch_shared_channel);
  RUN_TEST(test_group14_switch_invalid_calibration);
  RUN_TEST(test_group14_switch_invalid_mapping);
  RUN_TEST(test_group14_position_disarm);
  RUN_TEST(test_group14_generic_activation_blocked);
  RUN_TEST(test_group14_position_reset_preserves_angle);
  RUN_TEST(test_group12_baro_telemetry_readiness);
  RUN_TEST(test_group12_baro_telemetry_stale_and_invalid);
  RUN_TEST(test_group12_battery_diagnostic_readiness);
  RUN_TEST(test_group12_battery_diagnostic_timer_wrap);
  RUN_TEST(test_altitude_pressure_limits);
  RUN_TEST(test_altitude_temperature_limits);
  RUN_TEST(test_altitude_requires_good_samples);
  RUN_TEST(test_altitude_stale_baro);
  RUN_TEST(test_altitude_stale_estimate);
  RUN_TEST(test_altitude_invalidates_and_recovers);
  RUN_TEST(test_altitude_timer_wrap);

  RUN_TEST(test_altitude_capture);
  RUN_TEST(test_altitude_corrects_downward_drift);
  RUN_TEST(test_altitude_corrects_upward_drift);
  RUN_TEST(test_altitude_deadband);
  RUN_TEST(test_altitude_climb_limits);
  RUN_TEST(test_altitude_recaptures_after_climb);
  RUN_TEST(test_altitude_correction_limit);
  RUN_TEST(test_altitude_invalid_inputs);
  RUN_TEST(test_altitude_reset);
  RUN_TEST(test_angle_inclination_and_limits);
  RUN_TEST(test_angle_diagonal_and_level_response);
  RUN_TEST(test_group11_mode_ids_preserved);
  RUN_TEST(test_group11_horizon_requires_attitude);
  RUN_TEST(test_group11_heading_rejected_without_mag);
  RUN_TEST(test_group11_heading_disarm_reset);
  RUN_TEST(test_group11_mag_freshness);
  RUN_TEST(test_group11_mag_timer_rollover);
  RUN_TEST(test_group11_sport_conflict);
  RUN_TEST(test_group11_horizon_full_stick);
  RUN_TEST(test_group11_beginner_limits);
  RUN_TEST(test_airmode_clears_on_switch_disarm);
  RUN_TEST(test_airmode_forced_disarm_resets_permission);
  RUN_TEST(test_airmode_requires_threshold_after_rearm);
  RUN_TEST(test_angle_transition_and_fault);
  RUN_TEST(test_angle_gravity_qualification);
  RUN_TEST(test_angle_fusion_pipeline);
  RUN_TEST(test_angle_calibration_preserves_bias_on_motion);
  RUN_TEST(test_attitude_ready_fresh);
  RUN_TEST(test_attitude_rejects_missing_accel);
  RUN_TEST(test_attitude_rejects_stale_accel);
  RUN_TEST(test_attitude_rejects_disabled_fusion);
  RUN_TEST(test_attitude_rejects_invalid_angle);
  RUN_TEST(test_attitude_rejects_calibration);

  RUN_TEST(test_angle_activation_rejects_stale_attitude);
  RUN_TEST(test_angle_activation_accepts_fresh_attitude);
  RUN_TEST(test_angle_requires_switch_cycle_after_loss);

  RUN_TEST(test_pid_zero_rate_invalid);
  RUN_TEST(test_pid_negative_rate_invalid);
  RUN_TEST(test_pid_first_measurement_no_derivative_kick);
  RUN_TEST(test_pid_first_setpoint_no_feedforward_kick);
  RUN_TEST(test_pid_derivative_on_measurement);
  RUN_TEST(test_pid_setpoint_step_no_d_kick);
  RUN_TEST(test_pid_reset_history);
  RUN_TEST(test_pid_nan_measurement_rejected);
  RUN_TEST(test_pid_infinite_setpoint_rejected);
  RUN_TEST(test_pid_invalid_limits_rejected);
  RUN_TEST(test_pid_saturation_stops_integration);
  RUN_TEST(test_pid_integral_clamping);
  RUN_TEST(test_pid_fault_requires_reinitialization);
  RUN_TEST(test_controller_invalid_gyro_measurement);
  RUN_TEST(test_actuator_blocks_stale_gyro_sample);
  RUN_TEST(test_actuator_blocks_stale_control);
  RUN_TEST(test_actuator_blocks_zero_control_period);
  RUN_TEST(test_actuator_fresh_control_clears_gyro_inhibit);
  RUN_TEST(test_mixer_rejects_stale_armed_control);
  RUN_TEST(test_mixer_final_write_rejects_stale_control);
  RUN_TEST(test_mixer_latched_fault_overrides_motor_test);
  RUN_TEST(test_actuator_blocks_uninitialized_gyro);
RUN_TEST(test_actuator_blocks_gyro_fault);
RUN_TEST(test_actuator_preserves_reboot_required);
RUN_TEST(test_mixer_safe_output_ignores_motor_test);
  RUN_TEST(test_model_gyro_init_1k_256dlpf);
  RUN_TEST(test_model_gyro_init_1k_188dlpf);
  RUN_TEST(test_model_begin_zero_mixer_sync_and_telemetry_interval);
  RUN_TEST(test_model_begin_negative_telemetry_interval);
  RUN_TEST(test_model_inner_pid_init);
  RUN_TEST(test_model_outer_pid_init);
  RUN_TEST(test_controller_rates);
  RUN_TEST(test_controller_rates_limit);
  RUN_TEST(test_controller_angle_mode_does_not_latch_fterm_scale);
  RUN_TEST(test_rates_betaflight);
  RUN_TEST(test_rates_betaflight_expo);
  RUN_TEST(test_rates_raceflight);
  RUN_TEST(test_rates_raceflight_expo);
  RUN_TEST(test_rates_kiss);
  RUN_TEST(test_rates_kiss_expo);
  RUN_TEST(test_actuator_arming_gyro_motor_calbration);
  RUN_TEST(test_actuator_arming_failsafe);
  RUN_TEST(test_actuator_arming_throttle);
  RUN_TEST(test_mixer_throttle_limit_none);
  RUN_TEST(test_mixer_throttle_limit_scale);
  RUN_TEST(test_mixer_throttle_limit_clip);
  RUN_TEST(test_mixer_output_limit_motor);
  RUN_TEST(test_mixer_output_limit_servo);

  return UNITY_END();
}
