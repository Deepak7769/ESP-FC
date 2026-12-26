#pragma once

#if defined(ESPFC_HITL)

#include "ModelConfig.hpp"
#include "Simulation/HitlProtocol.hpp"

#include <cstddef>
#include <cstdint>

namespace Espfc::Simulation {

constexpr uint16_t PID_MAGIC = 0x5048;

constexpr uint8_t PID_VERSION = 1;

constexpr uint8_t PID_READ = 1;
constexpr uint8_t PID_APPLY = 2;
constexpr uint8_t PID_RESPONSE = 3;
constexpr uint8_t PID_REJECTED = 4;

constexpr size_t PID_GROUPS = 10;
constexpr size_t PID_TERMS = 3;

constexpr uint8_t PID_MAX = 250;

static_assert(
    FC_PID_ITEM_COUNT == PID_GROUPS,
    "Review HITL PID group mapping");

static_assert(
    FC_PID_ROLL == 0 &&
    FC_PID_PITCH == 1 &&
    FC_PID_YAW == 2 &&
    FC_PID_LEVEL == 3 &&
    FC_PID_MAG == 4 &&
    FC_PID_ALT == 5 &&
    FC_PID_VEL == 6 &&
    FC_PID_POS == 7 &&
    FC_PID_POSR == 8 &&
    FC_PID_NAVR == 9,
    "HITL PID order changed");

#pragma pack(push, 1)

struct PidFrame
{
  uint16_t magic;
  uint8_t version;
  uint8_t command;

  uint8_t gains[PID_GROUPS][PID_TERMS];

  uint16_t crc;
};

#pragma pack(pop)

static_assert(sizeof(PidFrame) == 36);

inline uint16_t pidCrc(const PidFrame& frame)
{
  return crc16(
      reinterpret_cast<const uint8_t*>(&frame),
      offsetof(PidFrame, crc));
}

inline bool editablePid(
    size_t group,
    size_t term)
{
  if (term >= PID_TERMS)
  {
    return false;
  }

  switch (group)
  {
    case FC_PID_ROLL:
    case FC_PID_PITCH:
    case FC_PID_YAW:
    case FC_PID_LEVEL:
    case FC_PID_VEL:
      return true;

    case FC_PID_ALT:
      return term == 0;

    default:
      return false;
  }
}

inline bool validPidFrame(const PidFrame& frame)
{
  if (frame.magic != PID_MAGIC ||
      frame.version != PID_VERSION ||
      frame.crc != pidCrc(frame))
  {
    return false;
  }

  if (frame.command != PID_READ &&
      frame.command != PID_APPLY)
  {
    return false;
  }

  for (size_t group = 0;
       group < PID_GROUPS;
       ++group)
  {
    for (size_t term = 0;
         term < PID_TERMS;
         ++term)
    {
      if (frame.gains[group][term] > PID_MAX)
      {
        return false;
      }
    }
  }

  return true;
}

inline void exportPid(
    const PidConfig* source,
    PidFrame& output)
{
  output = {};

  output.magic = PID_MAGIC;
  output.version = PID_VERSION;
  output.command = PID_RESPONSE;

  for (size_t group = 0;
       group < PID_GROUPS;
       ++group)
  {
    output.gains[group][0] = source[group].P;
    output.gains[group][1] = source[group].I;
    output.gains[group][2] = source[group].D;
  }

  output.crc = pidCrc(output);
}

inline bool applyPid(
    PidConfig* destination,
    const PidFrame& input)
{
  if (!validPidFrame(input) ||
      input.command != PID_APPLY)
  {
    return false;
  }

  PidFrame current{};

  exportPid(destination, current);

  for (size_t group = 0;
       group < PID_GROUPS;
       ++group)
  {
    for (size_t term = 0;
         term < PID_TERMS;
         ++term)
    {
      if (!editablePid(group, term) &&
          input.gains[group][term] !=
              current.gains[group][term])
      {
        return false;
      }
    }
  }

  for (size_t group = 0;
       group < PID_GROUPS;
       ++group)
  {
    if (editablePid(group, 0))
    {
      destination[group].P =
          input.gains[group][0];
    }

    if (editablePid(group, 1))
    {
      destination[group].I =
          input.gains[group][1];
    }

    if (editablePid(group, 2))
    {
      destination[group].D =
          input.gains[group][2];
    }
  }

  return true;
}

} // namespace Espfc::Simulation

#endif
