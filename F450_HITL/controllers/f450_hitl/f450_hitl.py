from controller import Supervisor

from configuration import (
    SAFE_RC,
    STEP_MS,
    STEP_US,
)

from motors import VirtualMotors

from protocol import (
    decode_motor,
    encode_sensor,
)

from sensors import VirtualSensors
from virtual_endpoint import VirtualEndpoint


def main():
    robot = Supervisor()

    if robot.getBasicTimeStep() != STEP_MS:
        raise RuntimeError("Expected 4 ms basic timestep")

    aircraft = robot.getSelf()

    sensors = VirtualSensors(robot, aircraft)
    motors = VirtualMotors(aircraft)

    endpoint = VirtualEndpoint()

    keyboard = robot.getKeyboard()
    keyboard.enable(STEP_MS)

    sequence = 0
    simulation_time = 0

    lift_remaining = 0
    previous_keys = set()

    print("F450 SIM-10")
    print("Virtual endpoint only")
    print("No physical communication")
    print("T = short virtual thrust test")
    print("Space = stop")
    print("Starting disarmed")

    try:
        # Warm up Webots devices before frame zero.

        if robot.step(STEP_MS) == -1:
            return

        while True:
            keys = set()

            key = keyboard.getKey()

            while key != -1:
                keys.add(key)
                key = keyboard.getKey()

            if 32 in keys:
                lift_remaining = 0

            elif (
                ord("T") in keys
                and ord("T") not in previous_keys
                and sequence >= 250
                and lift_remaining == 0
            ):
                lift_remaining = 125

            previous_keys = keys

            rc = list(SAFE_RC)

            if lift_remaining > 0:
                rc[4] = 2000
                rc[2] = 1750

                lift_remaining -= 1

            gyro, accel, mag, pressure, temp = (
                sensors.read()
            )

            sensor_packet = encode_sensor(
                sequence,
                simulation_time,
                gyro,
                accel,
                mag,
                pressure,
                temp,
                rc,
            )

            response = endpoint.exchange(
                sensor_packet
            )

            armed, outputs, controller_time = (
                decode_motor(response, sequence)
            )

            motors.apply(armed, outputs)

            if sequence % 250 == 0:
                position = aircraft.getPosition()

                print(
                    f"SEQ={sequence} "
                    f"ALT={position[2]:.3f}m "
                    f"GYRO={gyro} "
                    f"ACC={accel} "
                    f"MOTOR={outputs} "
                    f"ARM={armed}"
                )

            sequence = (
                sequence + 1
            ) & 0xFFFFFFFF

            simulation_time = (
                simulation_time + STEP_US
            ) & 0xFFFFFFFF

            if robot.step(STEP_MS) == -1:
                break

    except Exception as error:
        motors.stop()

        print(f"SIMULATION FAULT: {error}")

        robot.simulationSetMode(
            Supervisor.SIMULATION_MODE_PAUSE
        )

        raise

    finally:
        motors.stop()


if __name__ == "__main__":
    main()
