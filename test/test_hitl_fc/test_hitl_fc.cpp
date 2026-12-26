#include <unity.h>

#if defined(ESPFC_HITL)

#include "Model.hpp"
#include "Output/Mixer.hpp"
#include "Simulation/HitlDevices.hpp"
#include "Simulation/HitlInput.hpp"

#include <ArduinoFake.h>

using namespace fakeit;
using namespace Espfc;

static void prepareClock()
{
  When(Method(ArduinoFake(), micros))
      .AlwaysReturn(10000UL);

  When(Method(ArduinoFake(), millis))
      .AlwaysReturn(10UL);
}

static void prepareSample()
{
  Simulation::sample = {};

  auto& sample = Simulation::sample;

  sample.valid = true;
  sample.gyroConsumed = false;

  sample.frame.gyro[0] = 100;
  sample.frame.gyro[1] = -200;
  sample.frame.gyro[2] = 300;

  sample.frame.accel[2] = 2048;

  sample.frame.mag[0] = 250;
  sample.frame.mag[2] = 400;

  sample.frame.pressurePa = 101325;
  sample.frame.temperatureCentiC = 2500;

  sample.frame.rc[0] = 1500;
  sample.frame.rc[1] = 1500;
  sample.frame.rc[2] = 1000;
  sample.frame.rc[3] = 1500;
  sample.frame.rc[4] = 1000;
  sample.frame.rc[5] = 1000;
}

void test_virtual_gyro_single_consumption()
{
  prepareSample();

  VectorInt16 raw{};

  TEST_ASSERT_EQUAL_INT(
      1, Simulation::gyro.readGyro(raw));

  TEST_ASSERT_EQUAL_INT16(100, raw.x);
  TEST_ASSERT_EQUAL_INT16(-200, raw.y);
  TEST_ASSERT_EQUAL_INT16(300, raw.z);

  TEST_ASSERT_EQUAL_INT(
      0, Simulation::gyro.readGyro(raw));
}

void test_virtual_gyro_invalid_sample()
{
  prepareSample();

  Simulation::sample.valid = false;

  VectorInt16 raw{};

  TEST_ASSERT_EQUAL_INT(
      0, Simulation::gyro.readGyro(raw));
}

void test_virtual_accelerometer()
{
  prepareSample();

  VectorInt16 raw{};

  TEST_ASSERT_EQUAL_INT(
      1, Simulation::gyro.readAccel(raw));

  TEST_ASSERT_EQUAL_INT16(0, raw.x);
  TEST_ASSERT_EQUAL_INT16(0, raw.y);
  TEST_ASSERT_EQUAL_INT16(2048, raw.z);
}

void test_virtual_magnetometer()
{
  prepareSample();

  VectorInt16 raw{};

  TEST_ASSERT_EQUAL_INT(
      1, Simulation::mag.readMag(raw));

  const auto field = Simulation::mag.convert(raw);

  TEST_ASSERT_FLOAT_WITHIN(0.01f, 25.f, field.x);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 40.f, field.z);
}

void test_virtual_barometer()
{
  prepareSample();

  TEST_ASSERT_FLOAT_WITHIN(
      0.01f,
      101325.f,
      Simulation::baro.readPressure());

  TEST_ASSERT_FLOAT_WITHIN(
      0.01f,
      25.f,
      Simulation::baro.readTemperature());
}

void test_virtual_receiver()
{
  prepareSample();

  Simulation::HitlInput receiver;

  TEST_ASSERT_EQUAL_INT(
      INPUT_RECEIVED, receiver.update());

  TEST_ASSERT_EQUAL_INT(
      INPUT_IDLE, receiver.update());

  TEST_ASSERT_EQUAL_UINT16(1000, receiver.get(2));
  TEST_ASSERT_EQUAL_UINT16(1000, receiver.get(4));

  Simulation::sample.valid = false;

  TEST_ASSERT_EQUAL_INT(
      INPUT_FAILSAFE, receiver.update());
}

void test_simulation_filter_config()
{
  prepareClock();

  Model model;

  TEST_ASSERT_EQUAL_INT(1, model.load());

  TEST_ASSERT_EQUAL_INT(65, model.config.gyro.filter.freq);
  TEST_ASSERT_EQUAL_INT(0, model.config.gyro.filter2.freq);
  TEST_ASSERT_EQUAL_INT(0, model.config.gyro.filter3.freq);

  TEST_ASSERT_EQUAL_INT(
      0,
      model.config.gyro.dynamicFilter.count);

  TEST_ASSERT_EQUAL_INT(
      0,
      model.config.gyro.rpmFilter.harmonics);

  TEST_ASSERT_EQUAL_INT(
      40,
      model.config.dterm.filter.freq);

  TEST_ASSERT_EQUAL_INT(
      0,
      model.config.dterm.dynLpfFilter.cutoff);

  TEST_ASSERT_EQUAL_INT(
      15,
      model.config.accel.filter.freq);
}

void test_simulation_timer_rates()
{
  prepareClock();

  Model model;

  model.load();

  model.state.gyro.dev = &Simulation::gyro;
  model.state.gyro.present = true;
  model.state.gyro.clock = ESPFC_HITL_RATE;

  model.state.accel.present = true;

  model.state.mag.dev = &Simulation::mag;
  model.state.mag.present = true;
  model.state.mag.rate = Simulation::mag.getRate();

  model.begin();

  TEST_ASSERT_EQUAL_INT(250, model.state.gyro.timer.rate);
  TEST_ASSERT_EQUAL_INT(250, model.state.loopTimer.rate);
  TEST_ASSERT_EQUAL_INT(250, model.state.mixer.timer.rate);
  TEST_ASSERT_EQUAL_INT(125, model.state.accel.timer.rate);
  TEST_ASSERT_EQUAL_INT(50, model.state.mag.timer.rate);
}

void test_mixer_has_no_physical_drivers()
{
  prepareClock();

  Model model;

  model.load();
  model.begin();

  Output::Mixer mixer(model);

  TEST_ASSERT_EQUAL_INT(1, mixer.begin());

  TEST_ASSERT_NULL(model.state.mixer.escMotor);
  TEST_ASSERT_NULL(model.state.mixer.escServo);

  TEST_ASSERT_FALSE(
      model.config.output.dshotTelemetry);

  TEST_ASSERT_FALSE(mixer.hitlOutputAccepted());
}

void test_safe_output_invalidates_feedback()
{
  prepareClock();

  Model model;

  model.load();
  model.begin();

  Output::Mixer mixer(model);

  mixer.begin();

  for (size_t i = 0; i < OUTPUT_CHANNELS; ++i)
  {
    model.state.output.us[i] = 1800;
    model.state.output.disarmed[i] = 1800;
  }

  mixer.writeSafeOutput();

  TEST_ASSERT_FALSE(mixer.hitlOutputAccepted());

  for (size_t i = 0; i < OUTPUT_CHANNELS; ++i)
  {
    TEST_ASSERT_EQUAL_INT16(
        1000, model.state.output.us[i]);
  }
}

void test_final_mixer_health_gate()
{
  prepareClock();

  Model model;

  model.load();
  model.begin();

  Output::Mixer mixer(model);

  mixer.begin();

  model.updateModes(1u << MODE_ARMED);

  auto& health = model.state.gyro.health;

  health.configured = true;
  health.observe(true, 9000, 4000, false);
  health.used(9000);

  float outputs[OUTPUT_CHANNELS]{};

  mixer.writeOutput(
      model.state.currentMixer,
      outputs);

  TEST_ASSERT_TRUE(mixer.hitlOutputAccepted());

  When(Method(ArduinoFake(), micros))
      .AlwaysReturn(22000UL);

  mixer.writeOutput(
      model.state.currentMixer,
      outputs);

  TEST_ASSERT_TRUE(health.fault);
  TEST_ASSERT_FALSE(mixer.hitlOutputAccepted());

  for (size_t i = 0; i < 4; ++i)
  {
    TEST_ASSERT_EQUAL_INT16(
        1000, model.state.output.us[i]);
  }
}

void test_new_frame_clears_previous_acceptance()
{
  prepareClock();

  Model model;

  model.load();
  model.begin();

  Output::Mixer mixer(model);

  mixer.begin();

  float outputs[OUTPUT_CHANNELS]{};

  mixer.writeOutput(
      model.state.currentMixer,
      outputs);

  TEST_ASSERT_TRUE(mixer.hitlOutputAccepted());

  mixer.resetHitlOutput();

  TEST_ASSERT_FALSE(mixer.hitlOutputAccepted());
}

int main(int argc, char** argv)
{
  UNITY_BEGIN();

  RUN_TEST(test_virtual_gyro_single_consumption);
  RUN_TEST(test_virtual_gyro_invalid_sample);
  RUN_TEST(test_virtual_accelerometer);
  RUN_TEST(test_virtual_magnetometer);
  RUN_TEST(test_virtual_barometer);
  RUN_TEST(test_virtual_receiver);
  RUN_TEST(test_simulation_filter_config);
  RUN_TEST(test_simulation_timer_rates);
  RUN_TEST(test_mixer_has_no_physical_drivers);
  RUN_TEST(test_safe_output_invalidates_feedback);
  RUN_TEST(test_final_mixer_health_gate);
  RUN_TEST(test_new_frame_clears_previous_acceptance);

  return UNITY_END();
}

#else

void test_hitl_build_is_separate()
{
  TEST_IGNORE_MESSAGE(
      "Run this suite using native_hitl");
}

int main(int argc, char** argv)
{
  UNITY_BEGIN();
  RUN_TEST(test_hitl_build_is_separate);
  return UNITY_END();
}

#endif
