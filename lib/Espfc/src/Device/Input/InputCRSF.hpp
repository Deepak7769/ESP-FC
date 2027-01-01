#pragma once

#include "Device/InputDevice.hpp"
#include "Rc/Crsf.hpp"
#include "TelemetryManager.hpp"
#include "Utils/RxVoltageDisplay.hpp"

// https://github.com/CapnBry/CRServoF/blob/master/lib/CrsfSerial/crsf_protocol.h
// https://github.com/AlessioMorale/crsf_parser/tree/master
// https://github.com/betaflight/betaflight/blob/master/src/main/rx/crsf.c

namespace Espfc::Device::Input {

class InputCRSF : public InputDevice
{
public:
  enum CrsfState
  {
    CRSF_ADDR,
    CRSF_SIZE,
    CRSF_TYPE,
    CRSF_DATA,
    CRSF_CRC
  };

  InputCRSF();

  int begin(
      Stream::ReadWritable* serial,
      TelemetryManager* telemetry,
      Utils::RxVoltageDisplay* voltageDisplay = nullptr);
  virtual InputStatus update() override;
  virtual uint16_t get(uint8_t i) const override;
  virtual void get(uint16_t* data, size_t len) const override;
  virtual size_t getChannelCount() const override;
  virtual bool needAverage() const override;

  bool getLinkStats(Rc::CrsfLinkStats& stats, uint32_t now) const;

  void print(char c) const;
  void parse(Rc::CrsfMessage& frame, int d);

private:
  void reset();
  void apply(const Rc::CrsfMessage& msg);
  void applyLinkStats(const Rc::CrsfMessage& msg);
  void applyChannels(const Rc::CrsfMessage& msg);
  void applyMspReq(const Rc::CrsfMessage& msg);

#if defined(ESPFC_RX_INA219_DISPLAY)
  void applyRxVoltage(const Rc::CrsfMessage& msg);
#endif

  static constexpr size_t CHANNELS = 16;
  static constexpr uint32_t TELEMETRY_INTERVAL = 20000u;
  static constexpr uint32_t FRAME_GAP_TIMEOUT_US = 10000u;
  static constexpr uint32_t LINK_STATS_TIMEOUT_US = 1000000u;

  Stream::ReadWritable* _serial;
  TelemetryManager* _telemetry;
  CrsfState _state;
  uint8_t _idx;
  bool _new_data;
  Rc::CrsfMessage _frame;
  uint16_t _channels[CHANNELS];

  uint32_t _lastTelemetryTime = 0;
  uint32_t _lastRxTime = 0;

  Rc::CrsfLinkStats _linkStats{};
  uint32_t _lastLinkStatsTime = 0;
  bool _linkStatsValid = false;

#if defined(ESPFC_RX_INA219_DISPLAY)
  Utils::RxVoltageDisplay* _voltageDisplay = nullptr;

  uint32_t _voltageSession = 0;
  uint32_t _voltageSequence = 0;
  uint32_t _voltageExpiryCheckUs = 0;
  bool _voltageSequenceValid = false;

  static constexpr uint32_t VOLTAGE_EXPIRY_CHECK_US = 100000u;
  static constexpr uint8_t VOLTAGE_FRAME_SIZE = 20u;
#endif

  Connect::MspMessage _msg;
};

} // namespace Espfc::Device::Input
