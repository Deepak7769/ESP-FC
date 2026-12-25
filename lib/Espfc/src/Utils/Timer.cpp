#include "Utils/Timer.hpp"
#include "Hal/Board.hpp"
#include "Hal/FastCode.hpp"
#include "Hal/Time.hpp"

namespace Espfc::Utils {

Timer::Timer(): interval(0), rate(0), denom(0), last(0), next(0), iteration(0), delta(0), intervalf(0.f) {}

int Timer::setInterval(uint32_t interval)
{
  if (interval == 0) Hal::abort("Timer: zero interval");

  this->interval = interval;
  this->rate = (1000000UL + interval / 2) / interval;
  this->denom = 1;
  this->delta = this->interval;
  this->intervalf = this->interval * 0.000001f;

  last = 0;
  next = 0;
  iteration = 0;
  _started = false;

  return 1;
}

int Timer::setRate(uint32_t rate, uint32_t denom)
{
  this->rate = denom ? (rate + denom / 2) / denom : rate;

  if (this->rate == 0) Hal::abort("Timer: zero rate");

  this->interval = (1000000UL + this->rate / 2) / this->rate;

  if (this->interval == 0) Hal::abort("Timer: zero interval");

  this->denom = denom;
  this->delta = this->interval;
  this->intervalf = this->interval * 0.000001f;

  last = 0;
  next = 0;
  iteration = 0;
  _started = false;

  return 1;
}

bool FAST_CODE_ATTR Timer::check()
{
  return check(micros());
}

int FAST_CODE_ATTR Timer::update()
{
  return update(micros());
}

bool FAST_CODE_ATTR Timer::check(uint32_t now)
{
  if (interval == 0) return false;

  if (_started && uint32_t(now - last) < interval)
  {
    return false;
  }

  return update(now);
}

int FAST_CODE_ATTR Timer::update(uint32_t now)
{
  next = now + interval;
  delta = now - last;
  last = now;
  iteration++;
  _started = true;

  return 1;
}

bool FAST_CODE_ATTR Timer::checkPeriodic()
{
  return checkPeriodic(micros());
}

bool FAST_CODE_ATTR Timer::checkPeriodic(uint32_t now)
{
  if (interval == 0) return false;

  if (!_started)
  {
    return update(now);
  }

  const uint32_t elapsed = now - last;
  const uint32_t required = next - last;

  if (elapsed < required) return false;

  const uint32_t late = elapsed - required;

  delta = elapsed;
  last = now;
  iteration++;

  // Preserve the target phase for small delays.
  // Rebase after a large delay to avoid back-to-back updates.
  if (late <= interval / 2)
  {
    next += interval;
  }
  else
  {
    next = now + interval;
  }

  return true;
}

bool FAST_CODE_ATTR Timer::syncTo(const Timer& t, uint32_t slot)
{
  if (denom > 0)
  {
    if (slot > denom - 1) slot = denom - 1;
    if (t.iteration % denom != slot) return false;

    return update(micros());
  }

  return check(micros());
}

} // namespace Espfc::Utils
