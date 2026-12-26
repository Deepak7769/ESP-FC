#pragma once

#include "Model.hpp"
#include <Hal/EscDriver.hpp>

namespace Espfc::Output {

class Mixer
{
public:
  Mixer(Model& model);
  int begin();
  int update();
  void writeSafeOutput();

#if defined(ESPFC_HITL)
  void resetHitlOutput()
  {
    _hitlOutputAccepted = false;
  }

  bool hitlOutputAccepted() const
  {
    return _hitlOutputAccepted;
  }
#endif

  void updateMixer(const MixerConfig& mixer, float* outputs);
  float limitThrust(float thrust, ThrottleLimitType type, int8_t limit);
  float limitOutput(float output, const OutputChannelConfig& occ, int limit);
  void writeOutput(const MixerConfig& mixer, float* out);
  void readTelemetry();
  float inline erpmToHz(float erpm);
  float inline erpmToRpm(float erpm);
  bool inline _stop(void);

private:
  Model& _model;
  Hal::EscDriver* _motor;
  Hal::EscDriver* _servo;

#if defined(ESPFC_HITL)
  bool _hitlOutputAccepted = false;
#else
  Hal::EscDriver escMotor;
  Hal::EscDriver escServo;
#endif

  uint32_t _statsCounter;
  uint32_t _statsCounterMax;
  float _erpmToHz;
};

} // namespace Espfc::Output
