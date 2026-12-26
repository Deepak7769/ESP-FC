#pragma once

#include "Rc/PilotLink.hpp"

#include <cstdint>

namespace Espfc::Rc::PilotLink {

class PilotReceiver
{
public:
  struct Statistics
  {
    uint32_t accepted = 0;
    uint32_t malformed = 0;
    uint32_t unexpected = 0;
    uint32_t expired = 0;
    uint32_t missed = 0;
  };

  bool begin(
      uint64_t initialToken,
      uint32_t replyTimeoutUs,
      uint32_t linkTimeoutUs)
  {
    _enabled = false;

    if (!initialToken ||
        !replyTimeoutUs ||
        replyTimeoutUs >= linkTimeoutUs ||
        linkTimeoutUs >= 0x80000000u)
    {
      return false;
    }

    _token = initialToken;
    _replyTimeoutUs = replyTimeoutUs;
    _linkTimeoutUs = linkTimeoutUs;

    _pending = false;
    _connected = false;
    _armReleased = false;

    _lastAccepted = 0;
    _pollTime = 0;
    _stats = {};

    _enabled = true;

    return true;
  }

  bool request(uint32_t now, Poll& packet)
  {
    if (!_enabled) return false;

    update(now);

    if (_pending) return false;

    ++_token;

    if (!_token)
    {
      _enabled = false;
      return false;
    }

    packet = makePoll(_token);

    _pollTime = now;
    _pending = true;

    return true;
  }

  bool receive(
      const uint8_t* data,
      size_t length,
      uint32_t now,
      Controls& output)
  {
    if (!_enabled) return false;

    update(now);

    uint64_t token = 0;
    Controls candidate{};

    if (!readCommand(data, length, token, candidate))
    {
      ++_stats.malformed;
      return false;
    }

    if (!_pending || token != _token)
    {
      ++_stats.unexpected;
      return false;
    }

    _pending = false;

    if (candidate.flags & EMERGENCY)
    {
      _armReleased = false;
    }
    else if (!(candidate.flags & ARM))
    {
      _armReleased = true;
    }
    else if (!_armReleased)
    {
      ++_stats.unexpected;
      return false;
    }

    _lastAccepted = now;
    _connected = true;

    ++_stats.accepted;

    output = candidate;

    return true;
  }

  void update(uint32_t now)
  {
    if (_pending &&
        uint32_t(now - _pollTime) >= _replyTimeoutUs)
    {
      _pending = false;
      ++_stats.expired;
      ++_stats.missed;
    }

    if (_connected &&
        uint32_t(now - _lastAccepted) >= _linkTimeoutUs)
    {
      _connected = false;
      _armReleased = false;
    }
  }

  bool connected(uint32_t now)
  {
    update(now);
    return _connected;
  }

  const Statistics& statistics() const
  {
    return _stats;
  }

private:
  uint64_t _token = 0;

  uint32_t _replyTimeoutUs = 0;
  uint32_t _linkTimeoutUs = 0;
  uint32_t _pollTime = 0;
  uint32_t _lastAccepted = 0;

  bool _enabled = false;
  bool _pending = false;
  bool _connected = false;
  bool _armReleased = false;

  Statistics _stats{};
};

} // namespace Espfc::Rc::PilotLink
