#include "Device/Input/InputCRSF.hpp"
#include "Hal/FastCode.hpp"
#include "Hal/Time.hpp"
#include <algorithm>
#include <cstring>

namespace Espfc::Device::Input {

using namespace Espfc::Rc;

InputCRSF::InputCRSF(): _serial(nullptr), _telemetry(nullptr), _state(CRSF_ADDR), _idx(0), _new_data(false) {}

int InputCRSF::begin(Stream::ReadWritable* serial, TelemetryManager* telemetry)
{
  _serial = serial;
  _telemetry = telemetry;

  const uint32_t now = micros();
  _lastTelemetryTime = now;
  _lastRxTime = now;

  reset();
  _new_data = false;

  _linkStats = {};
  _lastLinkStatsTime = 0;
  _linkStatsValid = false;

  _msg.state = Connect::MSP_STATE_IDLE;
  _msg.expected = 0;
  _msg.received = 0;
  _msg.read = 0;
  _msg.sequence = 0;

  std::fill_n((uint8_t*)&_frame, sizeof(_frame), 0);
  std::fill_n(_channels, CHANNELS, 0);

  return 1;
}

InputStatus FAST_CODE_ATTR InputCRSF::update()
{
  if (!_serial) return INPUT_IDLE;

  const uint32_t now = micros();

  if (_state != CRSF_ADDR && uint32_t(now - _lastRxTime) >= FRAME_GAP_TIMEOUT_US)
  {
    reset();
  }

  if (_linkStatsValid && uint32_t(now - _lastLinkStatsTime) >= LINK_STATS_TIMEOUT_US)
  {
    _linkStatsValid = false;
  }

  const int available = _serial->available();

  if (available > 0)
  {
    uint8_t buff[CRSF_FRAME_SIZE_MAX];

    const size_t requested = std::min(static_cast<size_t>(available), sizeof(buff));
    const size_t received = std::min(_serial->readMany(buff, requested), requested);

    if (received > 0)
    {
      _lastRxTime = now;

      for (size_t i = 0; i < received; ++i)
      {
        parse(_frame, buff[i]);
      }
    }
  }

  if (_telemetry)
  {
    const uint32_t telemetryNow = micros();

    if (uint32_t(telemetryNow - _lastTelemetryTime) >= TELEMETRY_INTERVAL)
    {
      _lastTelemetryTime = telemetryNow;

      if (_serial->available() == 0)
      {
        _telemetry->process(*_serial, TELEMETRY_PROTOCOL_CRSF);
      }
    }
  }

  if (_new_data)
  {
    _new_data = false;
    return INPUT_RECEIVED;
  }

  return INPUT_IDLE;
}

uint16_t FAST_CODE_ATTR InputCRSF::get(uint8_t i) const
{
  return i < CHANNELS ? _channels[i] : 0;
}

void FAST_CODE_ATTR InputCRSF::get(uint16_t* data, size_t len) const
{
  if (!data) return;

  const size_t count = std::min(len, CHANNELS);

  for (size_t i = 0; i < count; ++i)
  {
    data[i] = _channels[i];
  }
}

size_t InputCRSF::getChannelCount() const
{
  return CHANNELS;
}

bool InputCRSF::needAverage() const
{
  return false;
}

bool FAST_CODE_ATTR InputCRSF::getLinkStats(CrsfLinkStats& stats, uint32_t now) const
{
  if (!_linkStatsValid || uint32_t(now - _lastLinkStatsTime) >= LINK_STATS_TIMEOUT_US)
  {
    stats = {};
    return false;
  }

  stats = _linkStats;
  return true;
}

void FAST_CODE_ATTR InputCRSF::parse(CrsfMessage& msg, int d)
{
  uint8_t* data = reinterpret_cast<uint8_t*>(&msg);
  const uint8_t c = static_cast<uint8_t>(d & 0xff);

  switch (_state)
  {
    case CRSF_ADDR:
      if (c == CRSF_SYNC_BYTE)
      {
        data[_idx++] = c;
        _state = CRSF_SIZE;
      }
      break;

    case CRSF_SIZE:
      if (c >= 2 && c <= CRSF_FRAME_SIZE_MAX - 2)
      {
        data[_idx++] = c;
        _state = CRSF_TYPE;
      }
      else
      {
        reset();

        if (c == CRSF_SYNC_BYTE)
        {
          data[_idx++] = c;
          _state = CRSF_SIZE;
        }
      }
      break;

    case CRSF_TYPE:
      data[_idx++] = c;
      _state = msg.size > 2 ? CRSF_DATA : CRSF_CRC;
      break;

    case CRSF_DATA:
      data[_idx++] = c;

      if (_idx > msg.size)
      {
        _state = CRSF_CRC;
      }
      break;

    case CRSF_CRC:
      data[_idx++] = c;
      reset();

      if (c == msg.crc())
      {
        apply(msg);
      }
      break;
  }
}

void FAST_CODE_ATTR InputCRSF::reset()
{
  _state = CRSF_ADDR;
  _idx = 0;
}

void FAST_CODE_ATTR InputCRSF::apply(const CrsfMessage& msg)
{
  switch (msg.type)
  {
    case CRSF_FRAMETYPE_RC_CHANNELS_PACKED:
      applyChannels(msg);
      break;

    case CRSF_FRAMETYPE_LINK_STATISTICS:
      applyLinkStats(msg);
      break;

    case CRSF_FRAMETYPE_MSP_REQ:
    case CRSF_FRAMETYPE_MSP_WRITE:
      applyMspReq(msg);
      break;

    default:
      break;
  }
}

void FAST_CODE_ATTR InputCRSF::applyLinkStats(const CrsfMessage& msg)
{
  if (msg.size < sizeof(CrsfLinkStats) + 2) return;

  CrsfLinkStats stats{};
  std::memcpy(&stats, msg.payload, sizeof(stats));

  if (stats.uplink_Link_quality > 100 || stats.downlink_Link_quality > 100)
  {
    return;
  }

  _linkStats = stats;
  _lastLinkStatsTime = micros();
  _linkStatsValid = true;
}

void FAST_CODE_ATTR InputCRSF::applyChannels(
    const CrsfMessage& msg)
{
  if (msg.size != sizeof(CrsfData) + 2) return;

  const auto* data =
      reinterpret_cast<const CrsfData*>(msg.payload);

  Crsf::decodeRcDataShift8(_channels, data);

  _new_data = true;
}

void FAST_CODE_ATTR InputCRSF::applyMspReq(const CrsfMessage& frame)
{
  if (!_telemetry || !_serial) return;

  if (frame.size < CRSF_MSP_OVERHEAD) return;

  const uint8_t destination = frame.payload[0];

  if (destination != CRSF_ADDRESS_FLIGHT_CONTROLLER && destination != CRSF_ADDRESS_BROADCAST)
  {
    return;
  }

  uint8_t origin = 0;

  if (!Crsf::decodeMsp(frame, _msg, origin)) return;

  if (_msg.isReady() && _msg.isCmd())
  {
    _telemetry->processMsp(*_serial, TELEMETRY_PROTOCOL_CRSF, _msg, origin);
    _lastTelemetryTime = micros();
  }
}

} // namespace Espfc::Device::Input
