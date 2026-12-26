#include "Sensor/BaroSensor.hpp"
#include "Sensor/VoltageSensor.hpp"
#include <ArduinoFake.h>
#include <platform.h>
#include <unity.h>

using namespace fakeit;
using namespace Espfc;
using namespace Espfc::Sensor;

void setUpBattery(Model& model)
{
  model.state.battery.rawVoltage = 2000;
  model.state.battery.voltageUnfiltered = 12.4f;
  model.state.battery.voltage = 12.4f;
  model.state.battery.cellVoltage = 4.1f;
  model.state.battery.percentage = 90.0f;
  model.state.battery.cells = 3;
  model.state.battery.rawCurrent = 1000;
  model.state.battery.currentUnfiltered = 5.5f;
  model.state.battery.current = 5.5f;
}

class FakeBaro : public Device::BaroDevice
{
public:
  int begin(Hal::BusDevice*) override { return 1; }
  int begin(Hal::BusDevice*, uint8_t) override { return 1; }
  DeviceType getType() const override { return BARO_BMP280; }
  float readTemperature() override { return temperature; }
  float readPressure() override { return pressure; }
  int getDelay(BaroDeviceMode mode) const override
  {
    return mode == BARO_MODE_TEMP ? 0 : 19500;
  }
  void setMode(BaroDeviceMode) override {}
  bool testConnection() override { return true; }

  float temperature = 20.0f;
  float pressure = 101325.0f;
};

static uint32_t baroTimeUs = 0;

static void setUpBaro(Model& model, FakeBaro& baro,
                      Sensor::BaroSensor& sensor)
{
  baroTimeUs = 0;

  When(Method(ArduinoFake(), micros)).AlwaysDo(
    []() -> unsigned long { return baroTimeUs; });

  When(Method(ArduinoFake(), millis)).AlwaysDo(
    []() -> unsigned long { return baroTimeUs / 1000u; });

  model.state.gyro.timer.setRate(1000);
  model.state.baro.dev = &baro;
  model.state.baro.present = true;
  model.config.baro.dev = BARO_BMP280;

  TEST_ASSERT_EQUAL_INT(1, sensor.begin());
}

static void baroRun(Sensor::BaroSensor& sensor, int cycles)
{
  for (int i = 0; i < cycles; ++i)
  {
    sensor.read(); // temperature
    baroTimeUs += 20000u;
    sensor.read(); // pressure
  }
}

void test_baro_sensor_nan_holds_last_valid_sample()
{
  Model model;
  FakeBaro baro;
  Sensor::BaroSensor sensor(model);

  setUpBaro(model, baro, sensor);

  baro.temperature = 25.0f;
  baro.pressure = 100000.0f;

  sensor.read(); // init
  baroRun(sensor, 160);

  const auto before = model.state.baro;
  const auto previousHealth = model.state.altitude.health;

  TEST_ASSERT_TRUE(std::isfinite(before.altitude));
  TEST_ASSERT_TRUE(previousHealth.baroValid);

  baro.temperature = NAN;
  baro.pressure = NAN;

  baroRun(sensor, 5);

  const auto& after = model.state.baro;
  const auto& health = model.state.altitude.health;

  TEST_ASSERT_EQUAL_FLOAT(
    before.temperatureRaw, after.temperatureRaw);

  TEST_ASSERT_EQUAL_FLOAT(
    before.pressureRaw, after.pressureRaw);

  TEST_ASSERT_EQUAL_FLOAT(before.temperature, after.temperature);
  TEST_ASSERT_EQUAL_FLOAT(before.pressure, after.pressure);
  TEST_ASSERT_EQUAL_FLOAT(before.altitude, after.altitude);

  TEST_ASSERT_FALSE(health.baroValid);

  TEST_ASSERT_EQUAL_UINT32(
    previousHealth.lastBaro, health.lastBaro);

  TEST_ASSERT_EQUAL_UINT32(
    previousHealth.sequence, health.sequence);
}

void test_baro_sensor_filter_stops_during_dropout()
{
  Model model;
  FakeBaro baro;
  Sensor::BaroSensor sensor(model);

  setUpBaro(model, baro, sensor);

  baro.pressure = 100000.0f;

  sensor.read(); // init
  baroRun(sensor, 160);

  baro.pressure = 99900.0f;
  baroRun(sensor, 1);

  const float before = model.state.baro.pressure;
  const auto sequence = model.state.altitude.health.sequence;

  TEST_ASSERT_EQUAL_FLOAT(
    99900.0f, model.state.baro.pressureRaw);

  baro.pressure = NAN;
  baroRun(sensor, 40);

  TEST_ASSERT_EQUAL_FLOAT(
    99900.0f, model.state.baro.pressureRaw);

  TEST_ASSERT_EQUAL_FLOAT(
    before, model.state.baro.pressure);

  TEST_ASSERT_EQUAL_UINT32(
    sequence, model.state.altitude.health.sequence);

  TEST_ASSERT_FALSE(model.state.altitude.health.baroValid);
}

void test_baro_sensor_nan_before_first_valid_sample_is_ignored()
{
  Model model;
  FakeBaro baro;
  Sensor::BaroSensor sensor(model);
  setUpBaro(model, baro, sensor);

  baro.temperature = NAN;
  baro.pressure = NAN;
  sensor.read(); // init
  baroRun(sensor, 3);

  TEST_ASSERT_EQUAL_FLOAT(0.0f, model.state.baro.temperature);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, model.state.baro.pressure);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, model.state.baro.altitude);

  baro.temperature = 22.0f;
  baro.pressure = 100500.0f;
  baroRun(sensor, 50);

  TEST_ASSERT_TRUE(std::isfinite(model.state.baro.temperature));
  TEST_ASSERT_TRUE(std::isfinite(model.state.baro.pressure));
  TEST_ASSERT_TRUE(std::isfinite(model.state.baro.altitude));
  TEST_ASSERT_TRUE(std::isfinite(model.state.baro.vario));
}

void test_baro_sensor_dropout_resets_vario()
{
  Model model;
  FakeBaro baro;
  Sensor::BaroSensor sensor(model);

  setUpBaro(model, baro, sensor);

  sensor.read(); // init
  baroRun(sensor, 160);

  TEST_ASSERT_TRUE(model.state.altitude.health.baroValid);

  baro.pressure = NAN;
  baroRun(sensor, 3);

  TEST_ASSERT_FALSE(model.state.altitude.health.baroValid);

  baro.pressure = 101225.0f;
  baroRun(sensor, 1);

  TEST_ASSERT_EQUAL_FLOAT(
    101225.0f, model.state.baro.pressureRaw);

  TEST_ASSERT_FLOAT_WITHIN(
    0.0001f, 0.0f, model.state.baro.vario);

  TEST_ASSERT_FALSE(model.state.altitude.health.baroValid);

  baroRun(sensor, 4);

  TEST_ASSERT_TRUE(model.state.altitude.health.baroValid);
  TEST_ASSERT_TRUE(std::isfinite(model.state.baro.vario));
}

void test_voltage_sensor_adc_change_reset_disabled()
{
  Model model;
  VoltageSensor sensor(model);
  setUpBattery(model);
  model.config.vbat.source = VBAT_SOURCE_NONE;
  model.config.ibat.source = IBAT_SOURCE_NONE;

  sensor.reload(MODEL_CHANGE_ADC);

  TEST_ASSERT_EQUAL_INT16(0, model.state.battery.rawVoltage);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, model.state.battery.voltageUnfiltered);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, model.state.battery.voltage);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, model.state.battery.cellVoltage);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, model.state.battery.percentage);
  TEST_ASSERT_EQUAL_INT8(0, model.state.battery.cells);
  TEST_ASSERT_EQUAL_INT16(0, model.state.battery.rawCurrent);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, model.state.battery.currentUnfiltered);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, model.state.battery.current);
}

void test_voltage_sensor_adc_change_keep_enabled()
{
  Model model;
  VoltageSensor sensor(model);
  setUpBattery(model);
  model.config.vbat.source = VBAT_SOURCE_ADC;
  model.config.ibat.source = IBAT_SOURCE_ADC;

  sensor.reload(MODEL_CHANGE_ADC);

  TEST_ASSERT_EQUAL_INT16(2000, model.state.battery.rawVoltage);
  TEST_ASSERT_EQUAL_FLOAT(12.4f, model.state.battery.voltage);
  TEST_ASSERT_EQUAL_INT8(3, model.state.battery.cells);
  TEST_ASSERT_EQUAL_INT16(1000, model.state.battery.rawCurrent);
  TEST_ASSERT_EQUAL_FLOAT(5.5f, model.state.battery.current);
  TEST_ASSERT_EQUAL_INT8(50, model.state.battery.samples); // cell count redetection
}

void test_voltage_sensor_adc_change_mixed()
{
  Model model;
  VoltageSensor sensor(model);
  setUpBattery(model);
  model.config.vbat.source = VBAT_SOURCE_ADC;
  model.config.ibat.source = IBAT_SOURCE_NONE;

  sensor.reload(MODEL_CHANGE_ADC);

  TEST_ASSERT_EQUAL_FLOAT(12.4f, model.state.battery.voltage);
  TEST_ASSERT_EQUAL_INT16(0, model.state.battery.rawCurrent);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, model.state.battery.current);
}

void test_baro_pressure_filter_monotonic_step()
{
  Model model;
  FakeBaro baro;
  Sensor::BaroSensor sensor(model);

  setUpBaro(model, baro, sensor);

  baro.pressure = 100000.f;

  sensor.read();
  baroRun(sensor, 160);

  float previous = model.state.baro.pressure;

  baro.pressure = 99900.f;

  for (int i = 0; i < 30; ++i)
  {
    baroRun(sensor, 1);

    const float current = model.state.baro.pressure;

    TEST_ASSERT_TRUE(std::isfinite(current));
    TEST_ASSERT_TRUE(current <= previous + 0.01f);
    TEST_ASSERT_TRUE(current >= 99900.f - 0.01f);

    previous = current;
  }

  TEST_ASSERT_FLOAT_WITHIN(
    0.1f, 99900.f, model.state.baro.pressure);
}

void test_baro_pressure_filter_reverse_step()
{
  Model model;
  FakeBaro baro;
  Sensor::BaroSensor sensor(model);

  setUpBaro(model, baro, sensor);

  baro.pressure = 100000.f;

  sensor.read();
  baroRun(sensor, 160);

  float previous = model.state.baro.pressure;

  baro.pressure = 100100.f;

  for (int i = 0; i < 30; ++i)
  {
    baroRun(sensor, 1);

    const float current = model.state.baro.pressure;

    TEST_ASSERT_TRUE(std::isfinite(current));
    TEST_ASSERT_TRUE(current >= previous - 0.01f);
    TEST_ASSERT_TRUE(current <= 100100.f + 0.01f);

    previous = current;
  }

  TEST_ASSERT_FLOAT_WITHIN(
    0.1f, 100100.f, model.state.baro.pressure);
}

int main(int argc, char** argv)
{
  UNITY_BEGIN();
  RUN_TEST(test_baro_sensor_nan_holds_last_valid_sample);
  RUN_TEST(test_baro_sensor_filter_stops_during_dropout);
  RUN_TEST(test_baro_sensor_nan_before_first_valid_sample_is_ignored);
  RUN_TEST(test_baro_sensor_dropout_resets_vario);
  RUN_TEST(test_baro_pressure_filter_monotonic_step);
  RUN_TEST(test_baro_pressure_filter_reverse_step);
  RUN_TEST(test_voltage_sensor_adc_change_reset_disabled);
  RUN_TEST(test_voltage_sensor_adc_change_keep_enabled);
  RUN_TEST(test_voltage_sensor_adc_change_mixed);

  return UNITY_END();
}
