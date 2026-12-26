import math

from configuration import (
    STEP_MS,
    GRAVITY,
    GYRO_COUNTS_PER_DPS,
    ACCEL_COUNTS_PER_G,
    MAGNETIC_FIELD,
    SEA_LEVEL_PRESSURE_PA,
    TEMPERATURE_C,
)


def checked_int16(value):
    if not math.isfinite(value):
        raise ValueError("Non-finite sensor value")

    result = round(value)

    if result < -32768 or result > 32767:
        raise ValueError("Sensor range exceeded")

    return result


class VirtualSensors:
    def __init__(self, robot, aircraft):
        self.aircraft = aircraft

        self.gyro = robot.getDevice("gyro")
        self.accel = robot.getDevice("accelerometer")

        self.gyro.enable(STEP_MS)
        self.accel.enable(STEP_MS)

    def read(self):
        angular_velocity = self.gyro.getValues()
        acceleration = self.accel.getValues()

        gyro = tuple(
            checked_int16(
                math.degrees(value)
                * GYRO_COUNTS_PER_DPS
            )
            for value in angular_velocity
        )

        accel = tuple(
            checked_int16(
                value * ACCEL_COUNTS_PER_G / GRAVITY
            )
            for value in acceleration
        )

        rotation = self.aircraft.getOrientation()

        mag = tuple(
            checked_int16(
                sum(
                    rotation[3 * row + axis]
                    * MAGNETIC_FIELD[row]
                    for row in range(3)
                )
            )
            for axis in range(3)
        )

        height = self.aircraft.getPosition()[2]

        if not math.isfinite(height):
            raise ValueError("Invalid altitude")

        base = 1.0 - height / 44330.0

        if base <= 0.0:
            raise ValueError("Altitude outside model")

        pressure = round(
            SEA_LEVEL_PRESSURE_PA * base ** 5.255
        )

        temperature = round(TEMPERATURE_C * 100.0)

        return (
            gyro,
            accel,
            mag,
            pressure,
            temperature,
        )
