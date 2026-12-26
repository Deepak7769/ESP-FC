#if defined(ESPFC_HITL)

#include "Simulation/HitlLink.hpp"
#include "Simulation/HitlProtocol.hpp"
#include "Simulation/HitlSession.hpp"

#include "Espfc.hpp"

#include <Hal/Board.hpp>
#include <Hal/HitlSerial.hpp>
#include <Hal/Time.hpp>

namespace Espfc::Simulation {

namespace {

static_assert(
    ESPFC_HITL_RATE == 250,
    "HITL protocol requires 250 Hz");

static_assert(
    1000000u / ESPFC_HITL_RATE == STEP_US,
    "HITL timestep mismatch");

constexpr size_t RX_BUDGET =
    sizeof(SensorFrame) * 2;

HitlSession session;

bool faultReported = false;

bool sendFrame(const MotorFrame& frame)
{
  if (Hal::HitlSerial::availableForWrite() <
      sizeof(MotorFrame))
  {
    return false;
  }

  return Hal::HitlSerial::write(
      reinterpret_cast<const uint8_t*>(&frame),
      sizeof(frame)) == sizeof(frame);
}

void enterFault(Espfc& controller)
{
  if (session.state() != HitlSession::State::Fault)
  {
    session.fault();
  }

  if (faultReported)
  {
    return;
  }

  controller.hitlFault();

  const MotorFrame stop = stoppedFrame(
      session.lastSequence(),
      micros(),
      true);

  sendFrame(stop);

  faultReported = true;
}

} // namespace

void beginLink()
{
  session.reset();
  faultReported = false;

  if (!Hal::HitlSerial::begin(ESPFC_HITL_BAUD))
  {
    Hal::abort("HITL UART initialization failed");
  }
}

void pollLink(Espfc& controller)
{
  if (session.state() == HitlSession::State::Fault)
  {
    enterFault(controller);
    return;
  }

  if (session.expired(micros()))
  {
    enterFault(controller);
    return;
  }

  for (size_t i = 0; i < RX_BUDGET; ++i)
  {
    if (Hal::HitlSerial::available() <= 0)
    {
      break;
    }

    const int value = Hal::HitlSerial::read();

    if (value < 0)
    {
      break;
    }

    SensorFrame sensor{};

    const uint32_t receiveTime = micros();

    const HitlSession::Result result =
        session.push(
            static_cast<uint8_t>(value),
            receiveTime,
            sensor);

    if (result == HitlSession::Result::Fault)
    {
      enterFault(controller);
      return;
    }

    if (result != HitlSession::Result::Accepted)
    {
      continue;
    }

    MotorFrame motor = stoppedFrame(
        sensor.sequence,
        receiveTime,
        false);

    if (!controller.hitlStep(sensor, motor))
    {
      enterFault(controller);
      return;
    }

    motor.magic = MOTOR_MAGIC;
    motor.version = PROTOCOL_VERSION;
    motor.sequence = sensor.sequence;
    motor.controllerTimeUs = micros();

    if (session.expired(motor.controllerTimeUs))
    {
      enterFault(controller);
      return;
    }

    motor.crc = motorCrc(motor);

    if (!validMotorFrame(motor) ||
        !sendFrame(motor))
    {
      enterFault(controller);
      return;
    }

    return;
  }

  if (session.expired(micros()))
  {
    enterFault(controller);
  }
}

} // namespace Espfc::Simulation

#endif
