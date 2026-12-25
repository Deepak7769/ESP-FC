#include "Utils/AccelHealth.hpp"
#include "Utils/Filter.hpp"
#include <atomic>
#include <cmath>
#include <limits>
#include <thread>
#include "Utils/Sma.ipp"
#include "Utils/Stats.hpp"
#include "Utils/Timer.hpp"
#include "Utils/GyroHealth.hpp"
#include "Event.hpp"
#include "Hal/Detail/QueueAtomic.hpp"
#include "AbortGuard.hpp"
#include <ArduinoFake.h>
#include <unity.h>

using namespace fakeit;
using namespace Espfc;
using namespace Espfc::Utils;

void test_util_sma_default_window()
{
  static Sma<float, 4> sma;
  TEST_ASSERT_EQUAL_FLOAT(1.f, sma.update(4.f));
  TEST_ASSERT_EQUAL_FLOAT(3.f, sma.update(8.f));
  TEST_ASSERT_EQUAL_FLOAT(6.f, sma.update(12.f));
  TEST_ASSERT_EQUAL_FLOAT(10.f, sma.update(16.f));
}

void test_util_sma_window_slides()
{
  static Sma<float, 4> sma;
  sma.begin(2);
  TEST_ASSERT_EQUAL_FLOAT(5.f, sma.update(10.f));
  TEST_ASSERT_EQUAL_FLOAT(15.f, sma.update(20.f));
  TEST_ASSERT_EQUAL_FLOAT(25.f, sma.update(30.f));
  TEST_ASSERT_EQUAL_FLOAT(35.f, sma.update(40.f));
}

void test_util_sma_count_clamped_to_max()
{
  static Sma<float, 2> sma;
  sma.begin(10);
  TEST_ASSERT_EQUAL_FLOAT(5.f, sma.update(10.f));
  TEST_ASSERT_EQUAL_FLOAT(15.f, sma.update(20.f));
  TEST_ASSERT_EQUAL_FLOAT(25.f, sma.update(30.f));
}

void test_util_sma_passthrough()
{
  static Sma<float, 4> sma;
  sma.begin(1);
  TEST_ASSERT_EQUAL_FLOAT(7.f, sma.update(7.f));
  TEST_ASSERT_EQUAL_FLOAT(-3.f, sma.update(-3.f));
}

void test_timer_rate_100hz()
{
  Timer timer;
  timer.setRate(100);
  TEST_ASSERT_EQUAL_UINT32(100, timer.rate);
  TEST_ASSERT_EQUAL_UINT32(10000, timer.interval);
  TEST_ASSERT_EQUAL_UINT32(10000, timer.delta);
  TEST_ASSERT_FLOAT_WITHIN(0.000001f, 1.f / 100.f, timer.intervalf);
}

void test_timer_rate_100hz_div2()
{
  Timer timer;
  timer.setRate(100, 2);
  TEST_ASSERT_EQUAL_UINT32(50, timer.rate);
  TEST_ASSERT_EQUAL_UINT32(20000, timer.interval);
  TEST_ASSERT_EQUAL_UINT32(20000, timer.delta);
  TEST_ASSERT_FLOAT_WITHIN(0.000001f, 1.f / 50.f, timer.intervalf);
}

void test_timer_interval_10ms()
{
  Timer timer;
  timer.setInterval(10000);
  TEST_ASSERT_EQUAL_UINT32(100, timer.rate);
  TEST_ASSERT_EQUAL_UINT32(10000, timer.interval);
  TEST_ASSERT_EQUAL_UINT32(10000, timer.delta);
  TEST_ASSERT_FLOAT_WITHIN(0.000001f, 1.f / 100.f, timer.intervalf);
}

void test_timer_check()
{
  Timer timer;
  timer.setInterval(1000);

  TEST_ASSERT_EQUAL_UINT32(1000, timer.rate);
  TEST_ASSERT_EQUAL_UINT32(1000, timer.interval);

  TEST_ASSERT_TRUE(timer.check(1000));
  TEST_ASSERT_EQUAL_UINT32(1, timer.iteration);
  TEST_ASSERT_EQUAL_UINT32(1000, timer.delta);

  TEST_ASSERT_FALSE(timer.check(1500));
  TEST_ASSERT_EQUAL_UINT32(1, timer.iteration);
  TEST_ASSERT_EQUAL_UINT32(1000, timer.delta);

  TEST_ASSERT_TRUE(timer.check(2000));
  TEST_ASSERT_EQUAL_UINT32(2, timer.iteration);
  TEST_ASSERT_EQUAL_UINT32(1000, timer.delta);

  TEST_ASSERT_TRUE(timer.check(3000));
  TEST_ASSERT_EQUAL_UINT32(3, timer.iteration);
  TEST_ASSERT_EQUAL_UINT32(1000, timer.delta);

  TEST_ASSERT_FALSE(timer.check(3999));
  TEST_ASSERT_EQUAL_UINT32(3, timer.iteration);
  TEST_ASSERT_EQUAL_UINT32(1000, timer.delta);

  TEST_ASSERT_TRUE(timer.check(4050));
  TEST_ASSERT_EQUAL_UINT32(4, timer.iteration);
  TEST_ASSERT_EQUAL_UINT32(1050, timer.delta);
}

void test_timer_check_micros()
{
  When(Method(ArduinoFake(), micros)).Return(1000, 1500, 2000, 3000, 3999, 4050);

  Timer timer;
  timer.setInterval(1000);

  TEST_ASSERT_EQUAL_UINT32(1000, timer.rate);
  TEST_ASSERT_EQUAL_UINT32(1000, timer.interval);

  TEST_ASSERT_TRUE(timer.check());
  TEST_ASSERT_FALSE(timer.check());
  TEST_ASSERT_TRUE(timer.check());
  TEST_ASSERT_TRUE(timer.check());
  TEST_ASSERT_FALSE(timer.check());
  TEST_ASSERT_TRUE(timer.check());

  Verify(Method(ArduinoFake(), micros)).Exactly(6_Times);
}

void test_timer_update()
{
  Timer timer;
  timer.setInterval(1000);

  TEST_ASSERT_EQUAL_INT(1, timer.update(500));
  TEST_ASSERT_EQUAL_UINT32(1, timer.iteration);
  TEST_ASSERT_EQUAL_UINT32(500, timer.last);
  TEST_ASSERT_EQUAL_UINT32(1500, timer.next);
  TEST_ASSERT_EQUAL_UINT32(500, timer.delta);

  TEST_ASSERT_EQUAL_INT(1, timer.update(700));
  TEST_ASSERT_EQUAL_UINT32(2, timer.iteration);
  TEST_ASSERT_EQUAL_UINT32(700, timer.last);
  TEST_ASSERT_EQUAL_UINT32(1700, timer.next);
  TEST_ASSERT_EQUAL_UINT32(200, timer.delta);
}

void test_timer_update_micros()
{
  When(Method(ArduinoFake(), micros)).Return(2000, 3500);

  Timer timer;
  timer.setInterval(1000);

  TEST_ASSERT_EQUAL_INT(1, timer.update());
  TEST_ASSERT_EQUAL_UINT32(2000, timer.last);
  TEST_ASSERT_EQUAL_UINT32(3000, timer.next);
  TEST_ASSERT_EQUAL_INT(1, timer.update());
  TEST_ASSERT_EQUAL_UINT32(3500, timer.last);
  TEST_ASSERT_EQUAL_UINT32(1500, timer.delta);
  TEST_ASSERT_EQUAL_UINT32(2, timer.iteration);
}

void test_timer_check_not_configured()
{
  Timer timer;
  TEST_ASSERT_FALSE(timer.check(1000));
  TEST_ASSERT_EQUAL_UINT32(0, timer.iteration);
}

void test_timer_interval_zero_aborts()
{
  Timer timer;
  TEST_ASSERT_TRUE(TestUtil::aborts([&] { timer.setInterval(0); }));
  TEST_ASSERT_EQUAL_UINT32(0, timer.interval);
}

void test_timer_rate_zero_aborts()
{
  Timer timer;
  TEST_ASSERT_TRUE(TestUtil::aborts([&] { timer.setRate(0); }));
  TEST_ASSERT_EQUAL_UINT32(0, timer.interval);
}

void test_timer_rate_rounded_to_zero_aborts()
{
  Timer timer;
  TEST_ASSERT_TRUE(TestUtil::aborts([&] { timer.setRate(8, 127); }));
  TEST_ASSERT_EQUAL_UINT32(0, timer.interval);
}

void test_timer_denom_zero_acts_as_check()
{
  When(Method(ArduinoFake(), micros)).Return(1000, 1500, 2000);

  Timer src;
  Timer timer;
  TEST_ASSERT_FALSE(TestUtil::aborts([&] { timer.setRate(1000, 0); }));
  TEST_ASSERT_EQUAL_UINT32(1000, timer.rate);
  TEST_ASSERT_EQUAL_UINT32(1000, timer.interval);
  TEST_ASSERT_EQUAL_UINT32(0, timer.denom);

  src.iteration = 7;
  TEST_ASSERT_TRUE(timer.syncTo(src));
  TEST_ASSERT_FALSE(timer.syncTo(src));
  TEST_ASSERT_TRUE(timer.syncTo(src));
  TEST_ASSERT_EQUAL_UINT32(2, timer.iteration);
}

void test_timer_default_not_synced()
{
  Timer timer;
  TEST_ASSERT_EQUAL_UINT32(0, timer.denom);
  TEST_ASSERT_EQUAL_UINT32(0, timer.rate);
}

void test_timer_valid_config_does_not_abort()
{
  Timer timer;
  TEST_ASSERT_FALSE(TestUtil::aborts([&] { timer.setRate(8, 16); })); // rounds to 1
  TEST_ASSERT_EQUAL_UINT32(1, timer.rate);
  TEST_ASSERT_FALSE(TestUtil::aborts([&] { timer.setInterval(1); }));
}

void test_timer_sync_to()
{
  When(Method(ArduinoFake(), micros)).Return(1000, 2000, 3000);

  Timer src;
  src.setRate(1000);
  Timer timer;
  timer.setRate(1000, 4);
  TEST_ASSERT_EQUAL_UINT32(4, timer.denom);

  src.iteration = 0;
  TEST_ASSERT_TRUE(timer.syncTo(src));
  TEST_ASSERT_EQUAL_UINT32(1, timer.iteration);
  TEST_ASSERT_EQUAL_UINT32(1000, timer.last);

  src.iteration = 1;
  TEST_ASSERT_FALSE(timer.syncTo(src));
  TEST_ASSERT_EQUAL_UINT32(1, timer.iteration);

  src.iteration = 4;
  TEST_ASSERT_TRUE(timer.syncTo(src));
  TEST_ASSERT_EQUAL_UINT32(2, timer.iteration);
  TEST_ASSERT_EQUAL_UINT32(2000, timer.last);
  TEST_ASSERT_EQUAL_UINT32(1000, timer.delta);
}

void test_timer_sync_to_slot()
{
  When(Method(ArduinoFake(), micros)).Return(1000, 2000, 3000);

  Timer src;
  src.setRate(1000);
  Timer timer;
  timer.setRate(1000, 4);

  src.iteration = 2;
  TEST_ASSERT_FALSE(timer.syncTo(src, 0));
  TEST_ASSERT_TRUE(timer.syncTo(src, 2));
  TEST_ASSERT_EQUAL_UINT32(1, timer.iteration);

  src.iteration = 3;
  TEST_ASSERT_TRUE(timer.syncTo(src, 3));
  TEST_ASSERT_TRUE(timer.syncTo(src, 100));
  TEST_ASSERT_EQUAL_UINT32(3, timer.iteration);
}

void test_timer_sync_to_no_denom()
{
  When(Method(ArduinoFake(), micros)).Return(1000, 1500, 2000);

  Timer src;
  Timer timer;
  timer.setInterval(1000);
  timer.denom = 0;

  TEST_ASSERT_TRUE(timer.syncTo(src));
  TEST_ASSERT_FALSE(timer.syncTo(src));
  TEST_ASSERT_TRUE(timer.syncTo(src));
  TEST_ASSERT_EQUAL_UINT32(2, timer.iteration);
}

void test_stats_initial_state()
{
  Stats stats;
  TEST_ASSERT_EQUAL_UINT32(0, stats.loopTime());
  for (int i = 0; i < COUNTER_COUNT; i++)
  {
    TEST_ASSERT_EQUAL_FLOAT(0.f, stats.getLoad((StatCounter)i));
    TEST_ASSERT_EQUAL_FLOAT(0.f, stats.getTime((StatCounter)i));
    TEST_ASSERT_EQUAL_FLOAT(0.f, stats.getFreq((StatCounter)i));
  }
  TEST_ASSERT_EQUAL_FLOAT(0.f, stats.getTotalLoad());
  TEST_ASSERT_EQUAL_FLOAT(0.f, stats.getTotalTime());
  TEST_ASSERT_EQUAL_FLOAT(0.f, stats.getCpuTime());
}

void test_stats_get_name()
{
  Stats stats;
  TEST_ASSERT_EQUAL_STRING("gyro_r", stats.getName(COUNTER_GYRO_READ));
  TEST_ASSERT_EQUAL_STRING("gyro_f", stats.getName(COUNTER_GYRO_FILTER));
  TEST_ASSERT_EQUAL_STRING("gyro_a", stats.getName(COUNTER_GYRO_FFT));
  TEST_ASSERT_EQUAL_STRING(" rpm_u", stats.getName(COUNTER_RPM_UPDATE));
  TEST_ASSERT_EQUAL_STRING(" acc_r", stats.getName(COUNTER_ACCEL_READ));
  TEST_ASSERT_EQUAL_STRING(" acc_f", stats.getName(COUNTER_ACCEL_FILTER));
  TEST_ASSERT_EQUAL_STRING(" mag_r", stats.getName(COUNTER_MAG_READ));
  TEST_ASSERT_EQUAL_STRING(" mag_f", stats.getName(COUNTER_MAG_FILTER));
  TEST_ASSERT_EQUAL_STRING("baro_p", stats.getName(COUNTER_BARO));
  TEST_ASSERT_EQUAL_STRING(" gps_r", stats.getName(COUNTER_GPS_READ));
  TEST_ASSERT_EQUAL_STRING(" imu_p", stats.getName(COUNTER_IMU_FUSION));
  TEST_ASSERT_EQUAL_STRING(" imu_c", stats.getName(COUNTER_IMU_FUSION2));
  TEST_ASSERT_EQUAL_STRING(" pid_o", stats.getName(COUNTER_OUTER_PID));
  TEST_ASSERT_EQUAL_STRING(" pid_i", stats.getName(COUNTER_INNER_PID));
  TEST_ASSERT_EQUAL_STRING(" mix_p", stats.getName(COUNTER_MIXER));
  TEST_ASSERT_EQUAL_STRING(" mix_w", stats.getName(COUNTER_MIXER_WRITE));
  TEST_ASSERT_EQUAL_STRING(" mix_r", stats.getName(COUNTER_MIXER_READ));
  TEST_ASSERT_EQUAL_STRING(" bblog", stats.getName(COUNTER_BLACKBOX));
  TEST_ASSERT_EQUAL_STRING("  rx_r", stats.getName(COUNTER_INPUT_READ));
  TEST_ASSERT_EQUAL_STRING("  rx_f", stats.getName(COUNTER_INPUT_FILTER));
  TEST_ASSERT_EQUAL_STRING("  rx_s", stats.getName(COUNTER_FAILSAFE));
  TEST_ASSERT_EQUAL_STRING("  rx_a", stats.getName(COUNTER_ACTUATOR));
  TEST_ASSERT_EQUAL_STRING("serial", stats.getName(COUNTER_SERIAL));
  TEST_ASSERT_EQUAL_STRING("  wifi", stats.getName(COUNTER_WIFI));
  TEST_ASSERT_EQUAL_STRING("   bat", stats.getName(COUNTER_BATTERY));
  TEST_ASSERT_EQUAL_STRING("   tlm", stats.getName(COUNTER_TELEMETRY));
  TEST_ASSERT_EQUAL_STRING(" cpu_0", stats.getName(COUNTER_CPU_0));
  TEST_ASSERT_EQUAL_STRING(" cpu_1", stats.getName(COUNTER_CPU_1));
  TEST_ASSERT_EQUAL_STRING("unknwn", stats.getName(COUNTER_COUNT));
}

void test_stats_loop_tick()
{
  When(Method(ArduinoFake(), micros)).Return(1000, 2000);

  Stats stats;
  stats.loopTick();
  TEST_ASSERT_EQUAL_UINT32(125, stats.loopTime());
  stats.loopTick();
  TEST_ASSERT_EQUAL_UINT32(234, stats.loopTime());
}

void test_stats_update()
{
  When(Method(ArduinoFake(), micros)).Return(100, 300, 400, 600, 1000);

  Stats stats;
  stats.timer.setInterval(100000);

  stats.start(COUNTER_GYRO_READ);
  stats.end(COUNTER_GYRO_READ);
  stats.start(COUNTER_GYRO_READ);
  stats.end(COUNTER_GYRO_READ);
  stats.update();

  TEST_ASSERT_EQUAL_UINT32(1000, stats.timer.delta);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 40.1f, stats.getLoad(COUNTER_GYRO_READ));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 401.f, stats.getTime(COUNTER_GYRO_READ));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 200.5f, stats.getReal(COUNTER_GYRO_READ));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 2000.f, stats.getFreq(COUNTER_GYRO_READ));
  TEST_ASSERT_EQUAL_FLOAT(0.f, stats.getLoad(COUNTER_MIXER));
  TEST_ASSERT_EQUAL_FLOAT(0.f, stats.getReal(COUNTER_MIXER));
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 40.1f, stats.getTotalLoad());
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 401.f, stats.getTotalTime());
}

void test_stats_update_not_due()
{
  When(Method(ArduinoFake(), micros)).Return(100, 300, 1000, 1100, 1200, 1300, 101000);

  Stats stats;
  stats.timer.setInterval(100000);

  stats.start(COUNTER_MIXER);
  stats.end(COUNTER_MIXER);
  stats.update();
  const float first = stats.getLoad(COUNTER_MIXER);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 20.f, first);

  stats.start(COUNTER_MIXER);
  stats.end(COUNTER_MIXER);
  stats.update();
  TEST_ASSERT_EQUAL_FLOAT(first, stats.getLoad(COUNTER_MIXER));
  TEST_ASSERT_EQUAL_UINT32(1, stats.timer.iteration);
}

void test_stats_measure_and_cpu()
{
  When(Method(ArduinoFake(), micros)).Return(0, 500, 0, 250, 1000);

  Stats stats;
  stats.timer.setInterval(100000);
  {
    Stats::Measure m0(stats, COUNTER_CPU_0);
  }
  {
    Stats::Measure m1(stats, COUNTER_CPU_1);
  }
  stats.update();

  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 50.f, stats.getLoad(COUNTER_CPU_0));
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 25.f, stats.getLoad(COUNTER_CPU_1));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 750.f, stats.getCpuTime());
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 41.6667f, stats.getCpuLoad());
  TEST_ASSERT_EQUAL_FLOAT(0.f, stats.getTotalLoad());
  TEST_ASSERT_EQUAL_FLOAT(0.f, stats.getTotalTime());
}

void test_timer_rollover()
{
  Timer timer;
  timer.setInterval(1000);

  const uint32_t start = 0u - 500u;

  TEST_ASSERT_TRUE(timer.check(start));
  TEST_ASSERT_FALSE(timer.check(start + 100u));
  TEST_ASSERT_FALSE(timer.check(start + 499u));
  TEST_ASSERT_FALSE(timer.check(start + 500u));
  TEST_ASSERT_FALSE(timer.check(start + 999u));

  TEST_ASSERT_TRUE(timer.check(start + 1000u));

  TEST_ASSERT_EQUAL_UINT32(1000, timer.delta);
  TEST_ASSERT_EQUAL_UINT32(2, timer.iteration);
}

void test_timer_periodic_rollover()
{
  Timer timer;
  timer.setInterval(1000);

  const uint32_t start = 0u - 500u;

  TEST_ASSERT_TRUE(timer.checkPeriodic(start));
  TEST_ASSERT_FALSE(timer.checkPeriodic(start + 999u));

  TEST_ASSERT_TRUE(timer.checkPeriodic(start + 1000u));

  TEST_ASSERT_EQUAL_UINT32(1000, timer.delta);
  TEST_ASSERT_EQUAL_UINT32(500, timer.last);
  TEST_ASSERT_EQUAL_UINT32(1500, timer.next);

  TEST_ASSERT_FALSE(timer.checkPeriodic(1499));
  TEST_ASSERT_TRUE(timer.checkPeriodic(1500));
}

void test_timer_periodic_phase()
{
  Timer timer;
  timer.setInterval(1000);

  TEST_ASSERT_TRUE(timer.checkPeriodic(1000));
  TEST_ASSERT_EQUAL_UINT32(2000, timer.next);

  TEST_ASSERT_TRUE(timer.checkPeriodic(2050));
  TEST_ASSERT_EQUAL_UINT32(1050, timer.delta);
  TEST_ASSERT_EQUAL_UINT32(3000, timer.next);

  TEST_ASSERT_FALSE(timer.checkPeriodic(2999));

  TEST_ASSERT_TRUE(timer.checkPeriodic(3000));
  TEST_ASSERT_EQUAL_UINT32(950, timer.delta);
  TEST_ASSERT_EQUAL_UINT32(4000, timer.next);

  TEST_ASSERT_TRUE(timer.checkPeriodic(4050));
  TEST_ASSERT_EQUAL_UINT32(5000, timer.next);
}

void test_timer_periodic_large_delay()
{
  Timer timer;
  timer.setInterval(1000);

  TEST_ASSERT_TRUE(timer.checkPeriodic(1000));

  TEST_ASSERT_TRUE(timer.checkPeriodic(4500));

  TEST_ASSERT_EQUAL_UINT32(3500, timer.delta);
  TEST_ASSERT_EQUAL_UINT32(5500, timer.next);

  TEST_ASSERT_FALSE(timer.checkPeriodic(4500));
  TEST_ASSERT_FALSE(timer.checkPeriodic(4501));
  TEST_ASSERT_FALSE(timer.checkPeriodic(5499));

  TEST_ASSERT_TRUE(timer.checkPeriodic(5500));
  TEST_ASSERT_EQUAL_UINT32(1000, timer.delta);
}

void test_timer_periodic_not_configured()
{
  Timer timer;

  TEST_ASSERT_FALSE(timer.checkPeriodic(0));
  TEST_ASSERT_FALSE(timer.checkPeriodic(1000));
  TEST_ASSERT_FALSE(timer.checkPeriodic(UINT32_MAX));

  TEST_ASSERT_EQUAL_UINT32(0, timer.iteration);
}

void test_timer_reconfiguration()
{
  Timer timer;
  timer.setInterval(1000);

  TEST_ASSERT_TRUE(timer.check(5000));
  TEST_ASSERT_FALSE(timer.check(5500));

  timer.setInterval(2000);

  TEST_ASSERT_EQUAL_UINT32(0, timer.iteration);
  TEST_ASSERT_EQUAL_UINT32(0, timer.last);
  TEST_ASSERT_EQUAL_UINT32(0, timer.next);

  TEST_ASSERT_TRUE(timer.check(5500));
  TEST_ASSERT_FALSE(timer.check(7499));
  TEST_ASSERT_TRUE(timer.check(7500));

  timer.setRate(1000);

  TEST_ASSERT_EQUAL_UINT32(1000, timer.interval);
  TEST_ASSERT_EQUAL_UINT32(0, timer.iteration);
  TEST_ASSERT_TRUE(timer.checkPeriodic(8000));
}

void test_scheduler_independent_receiver()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(1000);

  Timer gyro;
  Timer pid;
  Timer receiver;

  gyro.setRate(8000);
  pid.setRate(8000, 8);
  receiver.setRate(8000, 8);

  uint32_t pidCount = 0;
  uint32_t receiverCount = 0;

  for (uint32_t i = 1; i <= 8000; ++i)
  {
    gyro.update(i * 125u);

    if (pid.syncTo(gyro))
    {
      ++pidCount;
    }

    if (receiver.syncTo(gyro, 1u))
    {
      ++receiverCount;
    }
  }

  TEST_ASSERT_EQUAL_UINT32(1000, pidCount);
  TEST_ASSERT_EQUAL_UINT32(1000, receiverCount);
}

void test_scheduler_receiver_slow_pid()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(1000);

  Timer gyro;
  Timer pid;
  Timer receiver;

  gyro.setRate(8000);
  pid.setRate(8000, 16);
  receiver.setRate(8000, 8);

  uint32_t pidCount = 0;
  uint32_t receiverCount = 0;

  for (uint32_t i = 1; i <= 8000; ++i)
  {
    gyro.update(i * 125u);

    if (pid.syncTo(gyro))
    {
      ++pidCount;
    }

    if (receiver.syncTo(gyro, 1u))
    {
      ++receiverCount;
    }
  }

  TEST_ASSERT_EQUAL_UINT32(500, pidCount);
  TEST_ASSERT_EQUAL_UINT32(1000, receiverCount);
}

void test_scheduler_mixer_divider()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(1000);

  Timer gyro;
  Timer pid;
  Timer mixer;

  gyro.setRate(8000);
  pid.setRate(8000, 8);
  mixer.setRate(1000, 2);

  uint32_t pidCount = 0;
  uint32_t mixerCount = 0;

  for (uint32_t i = 1; i <= 8000; ++i)
  {
    gyro.update(i * 125u);

    if (pid.syncTo(gyro))
    {
      ++pidCount;

      if (mixer.syncTo(pid))
      {
        ++mixerCount;
      }
    }
  }

  TEST_ASSERT_EQUAL_UINT32(1000, pidCount);
  TEST_ASSERT_EQUAL_UINT32(500, mixerCount);
}

void test_scheduler_actuator_timer()
{
  Timer actuator;
  actuator.setRate(50);

  uint32_t count = 0;

  for (uint32_t now = 0; now < 1000000u; now += 125u)
  {
    if (actuator.check(now))
    {
      ++count;
    }
  }

  TEST_ASSERT_EQUAL_UINT32(50, count);
  TEST_ASSERT_EQUAL_UINT32(20000, actuator.interval);
}

void test_stats_initial_cpu_load()
{
  Stats stats;

  TEST_ASSERT_EQUAL_FLOAT(0.0f, stats.getCpuLoad());

  for (int i = 0; i < COUNTER_COUNT; ++i)
  {
    TEST_ASSERT_EQUAL_FLOAT(0.0f, stats.getReal(static_cast<StatCounter>(i)));
  }
}

void test_stats_zero_duration_window()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  Stats stats;
  stats.timer.setInterval(100000);

  stats.update();

  TEST_ASSERT_EQUAL_UINT32(0, stats.timer.delta);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, stats.getCpuLoad());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, stats.getFreq(COUNTER_GYRO_READ));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, stats.getReal(COUNTER_GYRO_READ));
}

void test_scheduler_gyro_measurements()
{
  Stats stats;

  TEST_ASSERT_EQUAL_UINT32(0, stats.gyroSamples());
  TEST_ASSERT_EQUAL_UINT32(0, stats.gyroLongGaps());

  stats.recordGyroPeriod(1000, 1000);
  stats.recordGyroPeriod(980, 1000);
  stats.recordGyroPeriod(1020, 1000);
  stats.recordGyroPeriod(2100, 1000);

  TEST_ASSERT_EQUAL_UINT32(4, stats.gyroSamples());
  TEST_ASSERT_EQUAL_UINT32(980, stats.gyroMinPeriod());
  TEST_ASSERT_EQUAL_UINT32(2100, stats.gyroMaxPeriod());
  TEST_ASSERT_EQUAL_UINT32(1100, stats.gyroMaxError());
  TEST_ASSERT_EQUAL_UINT32(1, stats.gyroLongGaps());

  stats.recordGyroPeriod(100, 0);

  TEST_ASSERT_EQUAL_UINT32(4, stats.gyroSamples());
}

void test_scheduler_queue_drops()
{
  Stats stats;

  TEST_ASSERT_EQUAL_UINT32(0, stats.gyroQueueDrops());
  TEST_ASSERT_EQUAL_UINT32(0, stats.accelQueueDrops());

  stats.recordGyroQueueDrop();
  stats.recordGyroQueueDrop();
  stats.recordAccelQueueDrop();

  TEST_ASSERT_EQUAL_UINT32(2, stats.gyroQueueDrops());
  TEST_ASSERT_EQUAL_UINT32(1, stats.accelQueueDrops());
}

void test_gyro_health_initial_state()
{
  GyroHealth h{};

  TEST_ASSERT_FALSE(h.valid);
  TEST_ASSERT_FALSE(h.controlled);
  TEST_ASSERT_FALSE(h.fault);
  TEST_ASSERT_FALSE(h.ready());

  TEST_ASSERT_EQUAL_UINT32(0, h.good);
  TEST_ASSERT_EQUAL_UINT32(0, h.bad);
}

void test_gyro_health_successful_read()
{
  GyroHealth h{};

  h.configured = true;

  h.observe(true, 1000, 2000, false);

  TEST_ASSERT_TRUE(h.valid);
  TEST_ASSERT_FALSE(h.ready());

  h.used(1050);

  TEST_ASSERT_TRUE(h.ready());
  TEST_ASSERT_EQUAL_UINT32(1, h.good);
  TEST_ASSERT_EQUAL_UINT32(1000, h.last);
}

void test_gyro_health_failed_read()
{
  GyroHealth h{};

  h.configured = true;
  h.observe(true, 1000, 2000, false);
  h.used(1000);

  h.observe(false, 1250, 2000, true);

  TEST_ASSERT_FALSE(h.valid);
  TEST_ASSERT_FALSE(h.ready());
  TEST_ASSERT_FALSE(h.fault);

  TEST_ASSERT_EQUAL_UINT32(1, h.bad);
  TEST_ASSERT_EQUAL_UINT32(1000, h.last);
}

void test_gyro_health_transient_recovery()
{
  GyroHealth h{};

  h.configured = true;
  h.observe(true, 1000, 2000, false);
  h.used(1000);

  h.observe(false, 1250, 2000, true);
  h.observe(true, 1500, 2000, true);

  TEST_ASSERT_TRUE(h.valid);
  TEST_ASSERT_TRUE(h.ready());
  TEST_ASSERT_FALSE(h.fault);

  TEST_ASSERT_EQUAL_UINT32(2, h.good);
  TEST_ASSERT_EQUAL_UINT32(1, h.bad);
}

void test_gyro_health_fault_threshold()
{
  GyroHealth h{};

  h.configured = true;

  h.observe(true, 1000, 2000, false);
  h.used(1000);

  h.observe(false, 6999, 2000, true);

  TEST_ASSERT_FALSE(h.fault);

  h.observe(false, 7000, 2000, true);

  TEST_ASSERT_TRUE(h.fault);
  TEST_ASSERT_FALSE(h.ready());
}

void test_gyro_health_fault_stays_latched()
{
  GyroHealth h{};

  h.configured = true;

  h.observe(true, 1000, 2000, false);
  h.used(1000);

  h.observe(false, 7000, 2000, true);

  TEST_ASSERT_TRUE(h.fault);

  h.observe(true, 7250, 2000, false);
  h.used(7250);

  TEST_ASSERT_TRUE(h.fault);
  TEST_ASSERT_FALSE(h.ready());
}

void test_gyro_health_rollover()
{
  GyroHealth h{};

  const uint32_t start = 0xfffffff0u;

  h.configured = true;

  h.observe(true, start, 1000, false);
  h.used(start);

  h.observe(false, start + 2999u, 1000, true);

  TEST_ASSERT_FALSE(h.fault);

  h.observe(false, start + 3000u, 1000, true);

  TEST_ASSERT_TRUE(h.fault);
}

void test_gyro_health_stale_control()
{
  GyroHealth h{};

  h.configured = true;

  h.observe(true, 1000, 2000, false);
  h.used(1000);

  for (uint32_t t = 1250; t < 7000; t += 250)
  {
    h.observe(true, t, 2000, true);

    TEST_ASSERT_FALSE(h.fault);
  }

  h.observe(true, 7000, 2000, true);

  TEST_ASSERT_TRUE(h.fault);
}

void test_gyro_health_saturating_counters()
{
  uint32_t value = UINT32_MAX - 2;

  GyroHealth::add(value, 20);

  TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, value);

  GyroHealth::add(value);

  TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, value);
}

void test_gyro_notification_accounting()
{
  GyroHealth h{};

  const uint32_t notifications = 4;

  GyroHealth::add(h.missed, notifications - 1);

  TEST_ASSERT_EQUAL_UINT32(3, h.missed);
}

void test_gyro_error_window()
{
  ErrorWindow window{};

  uint32_t result = 0;

  for (size_t i = 0; i < 255; ++i)
  {
    TEST_ASSERT_FALSE(window.push(10, result));
  }

  TEST_ASSERT_TRUE(window.push(10, result));

  TEST_ASSERT_EQUAL_UINT32(10, result);
  TEST_ASSERT_EQUAL_UINT32(0, window.count);
}

void test_gyro_error_window_maximum()
{
  ErrorWindow window{};

  uint32_t result = 0;

  for (size_t i = 0; i < 255; ++i)
  {
    TEST_ASSERT_FALSE(window.push(UINT32_MAX, result));
  }

  TEST_ASSERT_TRUE(window.push(UINT32_MAX, result));

  TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, result);
}

void test_background_queue_copies_measurement()
{
  Hal::Detail::QueueAtomic<TimingSample, 4> queue;

  queue.begin();

  TimingSample sample{12};

  TEST_ASSERT_TRUE(queue.push(sample));

  sample.errorUs = 99;

  TimingSample received{};

  TEST_ASSERT_TRUE(queue.pop(received));
  TEST_ASSERT_EQUAL_UINT32(12, received.errorUs);
}

void test_background_queue_capacity()
{
  Hal::Detail::QueueAtomic<TimingSample, 4> queue;

  queue.begin();

  TEST_ASSERT_TRUE(queue.push(TimingSample{1}));
  TEST_ASSERT_TRUE(queue.push(TimingSample{2}));
  TEST_ASSERT_TRUE(queue.push(TimingSample{3}));

  TEST_ASSERT_FALSE(queue.push(TimingSample{4}));

  TimingSample sample{};

  TEST_ASSERT_TRUE(queue.pop(sample));
  TEST_ASSERT_EQUAL_UINT32(1, sample.errorUs);

  TEST_ASSERT_TRUE(queue.push(TimingSample{4}));
}

void test_sma_reinitialization_clears_history()
{
  Sma<float, 4> sma;

  sma.begin(4);

  sma.update(100.0f);
  sma.update(100.0f);
  sma.update(100.0f);
  sma.update(100.0f);

  sma.begin(4);

  TEST_ASSERT_EQUAL_FLOAT(1.0f, sma.update(4.0f));
}

void test_sma_zero_window_is_safe()
{
  Sma<float, 4> sma;

  sma.begin(0);

  TEST_ASSERT_EQUAL_FLOAT(5.0f, sma.update(5.0f));
}

void test_sma_sixteen_sample_window()
{
  Sma<float, 16> sma;

  sma.begin(16);

  for (size_t i = 0; i < 15; ++i)
  {
    sma.update(16.0f);
  }

  TEST_ASSERT_EQUAL_FLOAT(16.0f, sma.update(16.0f));
}

void test_gyro_deadline_boundary()
{
  TEST_ASSERT_TRUE(
      GyroHealth::withinDeadline(3999, 1000, 1000));

  TEST_ASSERT_FALSE(
      GyroHealth::withinDeadline(4000, 1000, 1000));

  TEST_ASSERT_FALSE(
      GyroHealth::withinDeadline(4001, 1000, 1000));
}

void test_gyro_deadline_zero_period()
{
  TEST_ASSERT_FALSE(
      GyroHealth::withinDeadline(1000, 1000, 0));
}

void test_gyro_deadline_overflow_period()
{
  TEST_ASSERT_FALSE(
      GyroHealth::withinDeadline(
          1000,
          1000,
          UINT32_MAX));
}

void test_gyro_deadline_rollover()
{
  const uint32_t start = 0xfffffff0u;

  TEST_ASSERT_TRUE(
      GyroHealth::withinDeadline(
          start + 2999u,
          start,
          1000));

  TEST_ASSERT_FALSE(
      GyroHealth::withinDeadline(
          start + 3000u,
          start,
          1000));
}

void test_gyro_ready_at_fresh()
{
  GyroHealth h{};

  h.configured = true;
  h.observe(true, 1000, 1000, false);
  h.used(1100);

  TEST_ASSERT_TRUE(h.readyAt(1200, 1000));
  TEST_ASSERT_TRUE(h.readyAt(3999, 1000));
}

void test_gyro_ready_at_stale_sample()
{
  GyroHealth h{};

  h.configured = true;
  h.observe(true, 1000, 1000, false);
  h.used(3000);

  TEST_ASSERT_FALSE(h.readyAt(4000, 1000));

  TEST_ASSERT_FALSE(h.fault);
}

void test_gyro_ready_at_stale_control()
{
  GyroHealth h{};

  h.configured = true;
  h.observe(true, 1000, 1000, false);
  h.used(1000);

  h.observe(true, 3500, 1000, false);

  TEST_ASSERT_FALSE(h.readyAt(4000, 1000));

  TEST_ASSERT_FALSE(h.fault);
}

void test_gyro_accept_first_disarmed_control()
{
  GyroHealth h{};

  h.configured = true;
  h.observe(true, 1000, 1000, false);

  TEST_ASSERT_TRUE(
      h.acceptControl(1100, 1000, false));

  TEST_ASSERT_TRUE(h.controlled);
  TEST_ASSERT_EQUAL_UINT32(1100, h.control);
  TEST_ASSERT_FALSE(h.fault);
}

void test_gyro_accept_normal_armed_control()
{
  GyroHealth h{};

  h.configured = true;
  h.observe(true, 1000, 1000, false);
  h.used(1100);

  h.observe(true, 2000, 1000, true);

  TEST_ASSERT_TRUE(
      h.acceptControl(2100, 1000, true));

  TEST_ASSERT_EQUAL_UINT32(2100, h.control);
  TEST_ASSERT_FALSE(h.fault);
}

void test_gyro_reject_late_pid_completion()
{
  GyroHealth h{};

  h.configured = true;
  h.observe(true, 1000, 1000, false);
  h.used(1000);

  h.observe(true, 2000, 1000, true);

  TEST_ASSERT_FALSE(h.fault);

  TEST_ASSERT_FALSE(
      h.acceptControl(4050, 1000, true));

  TEST_ASSERT_TRUE(h.fault);

  TEST_ASSERT_EQUAL_UINT32(1000, h.control);
}

void test_gyro_reject_stale_disarmed_control()
{
  GyroHealth h{};

  h.configured = true;
  h.observe(true, 1000, 1000, false);

  TEST_ASSERT_FALSE(
      h.acceptControl(4000, 1000, false));

  TEST_ASSERT_FALSE(h.fault);
  TEST_ASSERT_FALSE(h.controlled);
}

void test_gyro_disarmed_recovery()
{
  GyroHealth h{};

  h.configured = true;
  h.observe(true, 1000, 1000, false);
  h.used(1000);

  TEST_ASSERT_FALSE(h.readyAt(5000, 1000));

  h.observe(true, 5100, 1000, false);

  TEST_ASSERT_TRUE(
      h.acceptControl(5200, 1000, false));

  TEST_ASSERT_TRUE(h.readyAt(5300, 1000));
  TEST_ASSERT_FALSE(h.fault);
}

void test_gyro_output_rejects_stale_sample()
{
  GyroHealth h{};

  h.configured = true;
  h.observe(true, 1000, 1000, false);
  h.used(2000);

  TEST_ASSERT_FALSE(
      h.permitOutput(4000, 1000, true));

  TEST_ASSERT_TRUE(h.fault);
}

void test_gyro_output_fault_stays_latched()
{
  GyroHealth h{};

  h.configured = true;
  h.observe(true, 1000, 1000, false);
  h.used(1000);

  TEST_ASSERT_FALSE(
      h.permitOutput(4000, 1000, true));

  h.observe(true, 4100, 1000, false);

  TEST_ASSERT_FALSE(
      h.acceptControl(4200, 1000, false));

  TEST_ASSERT_FALSE(
      h.permitOutput(4200, 1000, false));

  TEST_ASSERT_TRUE(h.fault);
}

void test_gyro_output_allows_disarmed_initialization()
{
  GyroHealth h{};

  TEST_ASSERT_TRUE(
      h.permitOutput(1000, 1000, false));

  TEST_ASSERT_FALSE(h.fault);
}

void test_gyro_output_rejects_uninitialized_armed_state()
{
  GyroHealth h{};

  TEST_ASSERT_FALSE(
      h.permitOutput(1000, 1000, true));

  TEST_ASSERT_TRUE(h.fault);
}

void test_gyro_control_rollover()
{
  GyroHealth h{};

  const uint32_t start = 0xffffff00u;

  h.configured = true;
  h.observe(true, start, 1000, false);
  h.used(start);

  h.observe(true, start + 1000u, 1000, true);

  TEST_ASSERT_TRUE(
      h.acceptControl(
          start + 1100u,
          1000,
          true));

  TEST_ASSERT_FALSE(h.fault);

  TEST_ASSERT_TRUE(
      h.readyAt(start + 1200u, 1000));
}

void test_background_budget_empty()
{
  BackgroundBudget budget;

  TEST_ASSERT_TRUE(budget.shouldIdle(false));
}

void test_background_budget_sustained_work()
{
  BackgroundBudget budget;

  for (uint32_t i = 1;
       i < BackgroundBudget::MAX_BATCH;
       ++i)
  {
    TEST_ASSERT_FALSE(budget.shouldIdle(true));
  }

  TEST_ASSERT_TRUE(budget.shouldIdle(true));
  TEST_ASSERT_FALSE(budget.shouldIdle(true));
}

void test_background_budget_reset()
{
  BackgroundBudget budget;

  for (uint32_t i = 0; i < 8; ++i)
  {
    TEST_ASSERT_FALSE(budget.shouldIdle(true));
  }

  TEST_ASSERT_TRUE(budget.shouldIdle(false));

  for (uint32_t i = 1;
       i < BackgroundBudget::MAX_BATCH;
       ++i)
  {
    TEST_ASSERT_FALSE(budget.shouldIdle(true));
  }

  TEST_ASSERT_TRUE(budget.shouldIdle(true));
}

void test_background_startup_publication()
{
  std::atomic<bool> ready{false};
  std::atomic<bool> correct{false};

  uint32_t initializedValue = 0;

  std::thread worker([&]() {
    while (!ready.load(std::memory_order_acquire))
    {
      std::this_thread::yield();
    }

    correct.store(
        initializedValue == 12345u,
        std::memory_order_relaxed);
  });

  initializedValue = 12345u;

  ready.store(true, std::memory_order_release);

  worker.join();

  TEST_ASSERT_TRUE(
      correct.load(std::memory_order_relaxed));
}

void test_background_atomic_queue_concurrent()
{
#if ATOMIC_INT_LOCK_FREE == 2
  using Queue = Hal::Detail::QueueAtomic<
      TimingSample,
      16,
      Hal::Detail::AtomicIndex>;

  Queue queue;

  queue.begin();

  constexpr uint32_t count = 20000;

  std::atomic<bool> correct{true};
  std::atomic<bool> stop{false};

  std::thread producer([&]() {
    for (uint32_t i = 0; i < count; ++i)
    {
      uint32_t attempts = 0;

      while (!queue.push(TimingSample{i}))
      {
        if (stop.load() || ++attempts > 1000000u)
        {
          correct.store(false);
          stop.store(true);
          return;
        }

        std::this_thread::yield();
      }
    }
  });

  std::thread consumer([&]() {
    for (uint32_t i = 0; i < count; ++i)
    {
      TimingSample sample{};
      uint32_t attempts = 0;

      while (!queue.pop(sample))
      {
        if (stop.load() || ++attempts > 1000000u)
        {
          correct.store(false);
          stop.store(true);
          return;
        }

        std::this_thread::yield();
      }

      if (sample.errorUs != i)
      {
        correct.store(false);
        stop.store(true);
        return;
      }
    }
  });

  producer.join();
  consumer.join();

  TEST_ASSERT_TRUE(correct.load());
  TEST_ASSERT_TRUE(queue.isEmpty());
#else
  TEST_IGNORE_MESSAGE("Atomic queue index unavailable");
#endif
}

void test_accel_health_initial()
{
  AccelHealth h{};

  TEST_ASSERT_FALSE(h.valid);
  TEST_ASSERT_FALSE(h.fused);
  TEST_ASSERT_FALSE(h.readyAt(1000, 1000));
}

void test_accel_health_requires_fusion()
{
  AccelHealth h{};

  h.observe(true, 1000);

  TEST_ASSERT_TRUE(h.sampleFresh(1100, 1000));
  TEST_ASSERT_FALSE(h.readyAt(1100, 1000));

  h.markFusion(1000);

  TEST_ASSERT_TRUE(h.readyAt(1100, 1000));
}

void test_accel_health_boundary()
{
  AccelHealth h{};

  h.observe(true, 1000);
  h.markFusion(1000);

  TEST_ASSERT_TRUE(h.readyAt(5999, 1000));
  TEST_ASSERT_FALSE(h.readyAt(6000, 1000));
}

void test_accel_health_failed_read_preserves_time()
{
  AccelHealth h{};

  h.observe(true, 1000);
  h.observe(false, 2000);

  TEST_ASSERT_EQUAL_UINT32(1000, h.last);
  TEST_ASSERT_EQUAL_UINT32(1, h.good);
  TEST_ASSERT_EQUAL_UINT32(1, h.bad);
  TEST_ASSERT_EQUAL_UINT32(1, h.consecutiveErrors);

  TEST_ASSERT_FALSE(h.valid);
}

void test_accel_health_recovers()
{
  AccelHealth h{};

  h.observe(false, 1000);
  h.observe(false, 2000);
  h.observe(true, 3000);

  h.markFusion(3000);

  TEST_ASSERT_EQUAL_UINT32(0, h.consecutiveErrors);
  TEST_ASSERT_TRUE(h.readyAt(3100, 1000));
}

void test_accel_health_stale_fusion()
{
  AccelHealth h{};

  h.observe(true, 1000);
  h.markFusion(1000);

  h.observe(true, 5900);

  TEST_ASSERT_TRUE(h.sampleFresh(6000, 1000));
  TEST_ASSERT_FALSE(h.readyAt(6000, 1000));
}

void test_accel_health_rollover()
{
  AccelHealth h{};

  const uint32_t start = 0xffffff00u;

  h.observe(true, start);
  h.markFusion(start);

  TEST_ASSERT_TRUE(
      h.readyAt(start + 4999u, 1000));

  TEST_ASSERT_FALSE(
      h.readyAt(start + 5000u, 1000));
}

void test_accel_health_invalid_period()
{
  AccelHealth h{};

  h.observe(true, 1000);
  h.markFusion(1000);

  TEST_ASSERT_FALSE(h.readyAt(1000, 0));

  TEST_ASSERT_FALSE(
      h.readyAt(1000, UINT32_MAX));
}

void test_accel_health_saturating_errors()
{
  AccelHealth h{};

  h.bad = UINT32_MAX;
  h.consecutiveErrors = UINT32_MAX;

  h.observe(false, 1000);

  TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, h.bad);

  TEST_ASSERT_EQUAL_UINT32(
      UINT32_MAX,
      h.consecutiveErrors);
}

void test_filter_reject_negative_rate()
{
  FilterConfig config(FILTER_PT1, 100);

  TEST_ASSERT_EQUAL_INT(
      FILTER_NONE,
      config.sanitize(-1000).type);
}

void test_filter_reject_zero_rate()
{
  FilterConfig config(FILTER_BIQUAD, 100);

  TEST_ASSERT_EQUAL_INT(
      FILTER_NONE,
      config.sanitize(0).type);
}

void test_filter_reject_invalid_type()
{
  FilterConfig config(FILTER_PT1, 100);

  config.type = 127;

  TEST_ASSERT_EQUAL_INT(
      FILTER_NONE,
      config.sanitize(1000).type);
}

void test_filter_limit_frequency()
{
  FilterConfig config(FILTER_PT1, 800);

  const auto safe = config.sanitize(1000);

  TEST_ASSERT_EQUAL_INT(FILTER_PT1, safe.type);
  TEST_ASSERT_EQUAL_INT16(490, safe.freq);
}

void test_filter_notch_equal_cutoff()
{
  FilterConfig config(FILTER_NOTCH, 200, 200);

  const auto safe = config.sanitize(1000);

  TEST_ASSERT_EQUAL_INT16(200, safe.freq);
  TEST_ASSERT_EQUAL_INT16(196, safe.cutoff);

  Filter filter;

  const float q =
      filter.getNotchQApprox(safe.freq, safe.cutoff);

  TEST_ASSERT_TRUE(std::isfinite(q));

  TEST_ASSERT_FLOAT_WITHIN(
      0.01f,
      24.7475f,
      q);
}

void test_filter_reject_invalid_q()
{
  Filter filter;

  filter.reconfigure(
      FilterConfig(FILTER_NOTCH, 200, 150),
      1000,
      0.0f,
      1.0f);

  TEST_ASSERT_EQUAL_INT(
      FILTER_NONE,
      filter._conf.type);
}

void test_filter_reject_nan_q()
{
  Filter filter;

  filter.reconfigure(
      FilterConfig(FILTER_NOTCH, 200, 150),
      1000,
      std::numeric_limits<float>::quiet_NaN(),
      1.0f);

  TEST_ASSERT_EQUAL_INT(
      FILTER_NONE,
      filter._conf.type);
}

void test_filter_notch_output_finite()
{
  Filter filter;

  filter.begin(
      FilterConfig(FILTER_NOTCH, 200, 200),
      1000);

  for (int i = 0; i < 1000; ++i)
  {
    const float value =
        filter.update(i == 0 ? 1.0f : 0.0f);

    TEST_ASSERT_TRUE(std::isfinite(value));
  }
}

void test_filter_disabled_passthrough()
{
  Filter filter;

  filter.begin(
      FilterConfig(FILTER_PT1, 100),
      0);

  TEST_ASSERT_FLOAT_WITHIN(
      0.00001f,
      3.25f,
      filter.update(3.25f));
}

int main(int argc, char** argv)
{
  UNITY_BEGIN();
  RUN_TEST(test_background_budget_empty);
  RUN_TEST(test_background_budget_sustained_work);
  RUN_TEST(test_background_budget_reset);
  RUN_TEST(test_background_startup_publication);
  RUN_TEST(test_background_atomic_queue_concurrent);

  RUN_TEST(test_accel_health_initial);
  RUN_TEST(test_accel_health_requires_fusion);
  RUN_TEST(test_accel_health_boundary);
  RUN_TEST(test_accel_health_failed_read_preserves_time);
  RUN_TEST(test_accel_health_recovers);
  RUN_TEST(test_accel_health_stale_fusion);
  RUN_TEST(test_accel_health_rollover);
  RUN_TEST(test_accel_health_invalid_period);
  RUN_TEST(test_accel_health_saturating_errors);

  RUN_TEST(test_filter_reject_negative_rate);
  RUN_TEST(test_filter_reject_zero_rate);
  RUN_TEST(test_filter_reject_invalid_type);
  RUN_TEST(test_filter_limit_frequency);
  RUN_TEST(test_filter_notch_equal_cutoff);
  RUN_TEST(test_filter_reject_invalid_q);
  RUN_TEST(test_filter_reject_nan_q);
  RUN_TEST(test_filter_notch_output_finite);
  RUN_TEST(test_filter_disabled_passthrough);
  RUN_TEST(test_gyro_deadline_boundary);
  RUN_TEST(test_gyro_deadline_zero_period);
  RUN_TEST(test_gyro_deadline_overflow_period);
  RUN_TEST(test_gyro_deadline_rollover);
  RUN_TEST(test_gyro_ready_at_fresh);
  RUN_TEST(test_gyro_ready_at_stale_sample);
  RUN_TEST(test_gyro_ready_at_stale_control);
  RUN_TEST(test_gyro_accept_first_disarmed_control);
  RUN_TEST(test_gyro_accept_normal_armed_control);
  RUN_TEST(test_gyro_reject_late_pid_completion);
  RUN_TEST(test_gyro_reject_stale_disarmed_control);
  RUN_TEST(test_gyro_disarmed_recovery);
  RUN_TEST(test_gyro_output_rejects_stale_sample);
  RUN_TEST(test_gyro_output_fault_stays_latched);
  RUN_TEST(test_gyro_output_allows_disarmed_initialization);
  RUN_TEST(test_gyro_output_rejects_uninitialized_armed_state);
  RUN_TEST(test_gyro_control_rollover);
  RUN_TEST(test_util_sma_default_window);
  RUN_TEST(test_util_sma_window_slides);
  RUN_TEST(test_util_sma_count_clamped_to_max);
  RUN_TEST(test_util_sma_passthrough);
  RUN_TEST(test_timer_rate_100hz);
  RUN_TEST(test_timer_rate_100hz_div2);
  RUN_TEST(test_timer_interval_10ms);
  RUN_TEST(test_timer_check);
  RUN_TEST(test_timer_check_micros);
  RUN_TEST(test_timer_update);
  RUN_TEST(test_timer_update_micros);
  RUN_TEST(test_timer_check_not_configured);
  RUN_TEST(test_timer_interval_zero_aborts);
  RUN_TEST(test_timer_rate_zero_aborts);
  RUN_TEST(test_timer_rate_rounded_to_zero_aborts);
  RUN_TEST(test_timer_denom_zero_acts_as_check);
  RUN_TEST(test_timer_default_not_synced);
  RUN_TEST(test_timer_valid_config_does_not_abort);
  RUN_TEST(test_timer_sync_to);
  RUN_TEST(test_timer_sync_to_slot);
  RUN_TEST(test_timer_sync_to_no_denom);
  RUN_TEST(test_stats_initial_state);
  RUN_TEST(test_stats_get_name);
  RUN_TEST(test_stats_loop_tick);
  RUN_TEST(test_stats_update);
  RUN_TEST(test_stats_update_not_due);
  RUN_TEST(test_stats_measure_and_cpu);
  RUN_TEST(test_timer_rollover);
  RUN_TEST(test_timer_periodic_rollover);
  RUN_TEST(test_timer_periodic_phase);
  RUN_TEST(test_timer_periodic_large_delay);
  RUN_TEST(test_timer_periodic_not_configured);
  RUN_TEST(test_timer_reconfiguration);
  RUN_TEST(test_scheduler_independent_receiver);
  RUN_TEST(test_scheduler_receiver_slow_pid);
  RUN_TEST(test_scheduler_mixer_divider);
  RUN_TEST(test_scheduler_actuator_timer);
  RUN_TEST(test_stats_initial_cpu_load);
  RUN_TEST(test_stats_zero_duration_window);
  RUN_TEST(test_scheduler_gyro_measurements);
  RUN_TEST(test_scheduler_queue_drops);
  RUN_TEST(test_gyro_health_initial_state);
RUN_TEST(test_gyro_health_successful_read);
RUN_TEST(test_gyro_health_failed_read);
RUN_TEST(test_gyro_health_transient_recovery);
RUN_TEST(test_gyro_health_fault_threshold);
RUN_TEST(test_gyro_health_fault_stays_latched);
RUN_TEST(test_gyro_health_rollover);
RUN_TEST(test_gyro_health_stale_control);
RUN_TEST(test_gyro_health_saturating_counters);
RUN_TEST(test_gyro_notification_accounting);
RUN_TEST(test_gyro_error_window);
RUN_TEST(test_gyro_error_window_maximum);
RUN_TEST(test_background_queue_copies_measurement);
RUN_TEST(test_background_queue_capacity);
RUN_TEST(test_sma_reinitialization_clears_history);
RUN_TEST(test_sma_zero_window_is_safe);
RUN_TEST(test_sma_sixteen_sample_window);
  return UNITY_END();
}
