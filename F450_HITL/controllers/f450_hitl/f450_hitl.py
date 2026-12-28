import json
import os

from controller import Supervisor

from configuration import (
    SAFE_RC,
    STEP_MS,
    STEP_US,
)

from flight_controls import FlightControls
from motors import VirtualMotors
from observer import Observer

from protocol import (
    ProtocolError,
    decode_motor,
    encode_sensor,
)

from sensors import VirtualSensors
from virtual_endpoint import VirtualEndpoint


def read_keys(keyboard):
    keys = set()

    key = keyboard.getKey()

    while key != -1:
        keys.add(key)
        key = keyboard.getKey()

    return keys


def create_endpoint(mode):
    if mode == "virtual":
        return VirtualEndpoint()

    if mode not in ("monitor", "hitl"):
        raise ValueError("Unknown simulation mode")

    from firmware_endpoint import FirmwareEndpoint

    port = os.environ.get(
        "F450_HITL_PORT",
        "",
    ).strip()

    if not port:
        raise ValueError(
            "F450_HITL_PORT is required"
        )

    return FirmwareEndpoint.open(port)


def main():
    robot = Supervisor()

    if robot.getBasicTimeStep() != STEP_MS:
        raise RuntimeError(
            "Expected 4 ms basic timestep"
        )

    mode = os.environ.get(
        "F450_SIM_MODE",
        "virtual",
    ).strip().lower()

    if mode not in (
        "virtual",
        "monitor",
        "hitl",
    ):
        raise ValueError("Invalid F450_SIM_MODE")

    aircraft = robot.getSelf()

    sensors = VirtualSensors(robot, aircraft)
    motors = VirtualMotors(aircraft)
    controls = FlightControls()

    keyboard = robot.getKeyboard()
    keyboard.enable(STEP_MS)

    endpoint = None
    observer = Observer(mode)

    sequence = 0
    simulation_time = 0

    lift_remaining = 0
    previous_keys = set()

    print("ESP-FC F450 Webots")
    print(f"Mode: {mode}")
    print("Starting disarmed")

    if mode == "virtual":
        print("Virtual endpoint only")
        print("T = short virtual thrust test")
        print("Space = stop")

    elif mode == "monitor":
        print("Firmware communication monitor")
        print("ARM and throttle permanently low")

    else:
        print("Firmware-controlled virtual aircraft")
        print("A = request arm")
        print("D / Space = disarm")
        print("M = angle mode request")
        print("W / S = throttle")
        print("J / L = roll")
        print("I / K = pitch")
        print("Q / E = yaw")

    try:
        if robot.step(STEP_MS) == -1:
            return

        endpoint = create_endpoint(mode)

        while True:
            keys = read_keys(keyboard)

            rc = list(SAFE_RC)

            if mode == "virtual":
                if 32 in keys:
                    lift_remaining = 0

                elif (
                    ord("T") in keys
                    and ord("T") not in previous_keys
                    and sequence >= 250
                    and lift_remaining == 0
                ):
                    lift_remaining = 125

                if lift_remaining > 0:
                    rc[4] = 2000
                    rc[2] = 1750

                    lift_remaining -= 1

            elif mode == "hitl":
                rc = controls.update(
                    keys,
                    sequence,
                )

            previous_keys = keys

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
                decode_motor(
                    response,
                    sequence,
                )
            )

            if mode == "monitor":
                if armed or any(
                    output != 1000
                    for output in outputs
                ):
                    raise ProtocolError(
                        "Unexpected monitor motor output"
                    )

                motors.stop()

            else:
                if mode == "hitl":
                    controls.feedback(armed)

                    if 32 in keys or ord("D") in keys:
                        if armed:
                            raise ProtocolError(
                                "Disarm command rejected"
                            )

                motors.apply(
                    armed,
                    outputs,
                )

            observer.sample(sensor_packet, controller_time)

            if mode == "virtual" and sequence % 250 == 0:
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
        controls.stop()
        motors.stop()

        observer.post({"error": str(error)})
        print(f"SIMULATION FAULT: {error}")

        robot.simulationSetMode(
            Supervisor.SIMULATION_MODE_PAUSE
        )

        raise

    finally:
        observer.close()
        controls.stop()
        motors.stop()

        if endpoint is not None:
            if hasattr(endpoint, "statistics"):
                print(
                    json.dumps(
                        endpoint.statistics(),
                        indent=2,
                    )
                )

            if hasattr(endpoint, "close"):
                endpoint.close()


if __name__ == "__main__":
    main()
