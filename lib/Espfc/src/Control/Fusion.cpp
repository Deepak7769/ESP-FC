#include "Control/Fusion.hpp"
#include "Hal/FastCode.hpp"
#include "Hal/Time.hpp"
#include <algorithm>
#include <cmath>

namespace Espfc::Control {

Fusion::Fusion(Model& model): _model(model), _madgwick(), _mahony(), _rtqf(), _useMag(false) {}

int Fusion::begin()
{
  _useMag = _model.config.fusion.useMag;
  _model.state.accel.health.invalidate();
  if (!_model.state.accel.timer.rate || !_model.state.accel.timer.interval) return 0;

  _madgwick.begin(_model.state.accel.timer.rate);
  _madgwick.setKp(_model.config.fusion.gain * 0.05f);

  _mahony.begin(_model.state.accel.timer.rate);
  _mahony.setKp(_model.config.fusion.gain * 0.1f);
  _mahony.setKi(_model.config.fusion.gainI * 0.1f);

  _rtqf.begin(_model.state.accel.timer.rate);
  _rtqf.setKp(_model.config.fusion.gain * 0.0002f);

  reload(MODEL_CHANGE_FILTER);

  _model.logger.info()
      .log("FUSION")
      .log(FusionConfig::getModeName((FusionMode)_model.config.fusion.mode))
      .logln(_model.config.fusion.gain);

  return 1;
}

int Fusion::reload(ModelChangeEvent event)
{
  if (event == MODEL_CHANGE_ACCEL || event == MODEL_CHANGE_FILTER)
  {
    _model.state.accel.health.invalidate();
  }
  switch (event)
  {
    case MODEL_CHANGE_FILTER: {
      const auto cutoff = _model.state.accel.timer.rate / GYRO_FUSION_LPF_DIV;
      for (size_t i = 0; i < AXIS_COUNT_RPY; i++)
      {
        _model.state.attitude.filter[i].begin(FilterConfig(FILTER_PT1, cutoff), _model.state.loopTimer.rate);
      }
      for (size_t i = 0; i < 4; i++)
      {
        _qFilter[i].begin(FilterConfig(FILTER_BIQUAD, 20), _model.state.accel.timer.rate);
      }
      break;
    }
    default:
      break;
  }
  return 1;
}

void Fusion::restoreGain()
{
  _madgwick.setKp(_model.config.fusion.gain * 0.005f);
  _mahony.setKp(_model.config.fusion.gain * 0.02f);
  _mahony.setKi(_model.config.fusion.gainI * 0.02f);
  _rtqf.setKp(_model.config.fusion.gain * 0.00005f);
}

int FAST_CODE_ATTR Fusion::update()
{
  Utils::Stats::Measure measure(_model.state.stats, COUNTER_IMU_FUSION);

  if (!_model.accelActive()) return 0;
  auto& state = _model.state;
  auto& health = state.accel.health;

  state.mag.fusionValid = false;
  const auto period = state.accel.timer.interval;
  if (!period || !health.valid || !health.good) return 0;
  const uint32_t dtUs = health.fused ? uint32_t(health.last - health.lastFusion) : period;
  if (!dtUs || !Utils::AccelHealth::fresh(dtUs, 0, period)) return 0;
  const float dt = dtUs * 1e-6f;
  const auto g = state.attitude.rate;
  const auto a = state.accel.adc.fetch();
  const auto finite = [](const VectorFloat& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
  };
  if (!finite(g) || !finite(a)) return 0;
  const float a2 = a.dot(a) * ACCEL_G_INV * ACCEL_G_INV;
  if (!std::isfinite(a2)) return 0;
  const bool gravity = a2 > 0.81f && a2 < 1.21f;
  const VectorFloat correction = gravity ? a : VectorFloat{0.f, 0.f, 0.f};
  _useMag = _model.config.fusion.useMag &&
            _model.magReady(micros());

  const VectorFloat m =
      _useMag ? state.mag.adc : VectorFloat{};

  Quaternion q;
  switch (_model.config.fusion.mode)
  {
    case FUSION_MADGWICK:
      _madgwick.setDelta(dt);
      q = madgwickFusion(g, correction, m);
      break;
    case FUSION_MAHONY:
      _mahony.setDelta(dt);
      q = mahonyFusion(g, correction, m);
      break;
    case FUSION_RTQF:
      if (!gravity) return 0;
      _rtqf.setDelta(dt);
      q = rtqfFusion(g, a, m);
      break;
    default:
      return 0;
  }

  const float norm2 = Quaternion::dot(q, q);
  if (!std::isfinite(norm2) || norm2 < 0.98f || norm2 > 1.02f) return 0;
  q = Quaternion::ensureSign(q.getNormalized(), state.attitude.quaternion);
  VectorFloat angles;
  angles.eulerFromQuaternion(q);
  auto fq = filterQuaternion(q);
  const float filtered2 = Quaternion::dot(fq, fq);
  if (!std::isfinite(filtered2) || filtered2 < 1e-12f) return 0;
  fq = fq.getNormalized();
  auto world = a.getRotated(fq);
  if (!finite(angles) || !finite(world)) return 0;
  const bool agrees = gravity && world.z > 0.f &&
                      world.z * world.z >= 0.992404f * a.dot(a);
  world.z -= ACCEL_G;
  const float tiltCos = 1.f - 2.f * (fq.x * fq.x + fq.y * fq.y);
  if (!std::isfinite(tiltCos)) return 0;

  state.attitude.quaternion = q;
  state.attitude.euler = angles;
  state.accel.world = world;
  state.attitude.cosTheta = std::clamp(tiltCos, -1.f, 1.f);
  if (_model.calibrationActive())
  {
    health.aligned = false;
    health.alignmentUs = 0;
  }
  else
  {
    health.qualify(gravity, agrees, dtUs);
  }

  if (_model.config.debug.mode == DEBUG_AC_ERROR)
  {
    _model.state.debug[0] = lrintf(_model.state.accel.world[0] * ACCEL_G_INV * 1000);
    _model.state.debug[1] = lrintf(_model.state.accel.world[1] * ACCEL_G_INV * 1000);
    _model.state.debug[2] = lrintf(_model.state.accel.world[2] * ACCEL_G_INV * 1000);
    _model.state.debug[3] = lrintf(_model.state.attitude.cosTheta * 1000.f);
  }

  if (_model.config.debug.mode == DEBUG_AC_CORRECTION)
  {
    _model.state.debug[0] = lrintf(Utils::toDeg(_model.state.attitude.euler[0]) * 10);
    _model.state.debug[1] = lrintf(Utils::toDeg(_model.state.attitude.euler[1]) * 10);
    _model.state.debug[2] = lrintf(Utils::toDeg(_model.state.attitude.euler[2]) * 10);
  }
  if (_useMag && gravity)
  {
    state.mag.lastFusionUs = micros();
    state.mag.fusionValid = true;
  }

  return 1;
}

Quaternion Fusion::filterQuaternion(const Quaternion& q)
{
  return {_qFilter[0].update(q.w), _qFilter[1].update(q.x), _qFilter[2].update(q.y), _qFilter[3].update(q.z)};
}

Quaternion FAST_CODE_ATTR Fusion::madgwickFusion(VectorFloat g, VectorFloat a, VectorFloat m)
{
  if (_useMag && _model.magActive())
  {
    _madgwick.update(g.x, g.y, g.z, a.x, a.y, a.z, m.x, m.y, m.z);
  }
  else
  {
    _madgwick.update(g.x, g.y, g.z, a.x, a.y, a.z);
  }
  return _madgwick.getQuaternion();
}

Quaternion FAST_CODE_ATTR Fusion::mahonyFusion(VectorFloat g, VectorFloat a, VectorFloat m)
{
  if (_useMag && _model.magActive())
  {
    _mahony.update(g.x, g.y, g.z, a.x, a.y, a.z, m.x, m.y, m.z);
  }
  else
  {
    _mahony.update(g.x, g.y, g.z, a.x, a.y, a.z);
  }
  return _mahony.getQuaternion();
}

Quaternion FAST_CODE_ATTR Fusion::rtqfFusion(VectorFloat g, VectorFloat a, VectorFloat m)
{
  if (_useMag && _model.magActive())
  {
    _rtqf.update(g.x, g.y, g.z, a.x, a.y, a.z, m.x, m.y, m.z);
  }
  else
  {
    _rtqf.update(g.x, g.y, g.z, a.x, a.y, a.z);
  }
  return _rtqf.getQuaternion();
}

} // namespace Espfc::Control
