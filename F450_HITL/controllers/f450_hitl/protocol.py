import binascii
import struct

from configuration import (
    SENSOR_MAGIC,
    MOTOR_MAGIC,
    PROTOCOL_VERSION,
    REQUIRED_VALIDITY,
    FLAG_ARMED,
    FLAG_FAULT,
    FLAG_VALID,
    MOTOR_STOP_US,
    MOTOR_MAX_US,
)


SENSOR = struct.Struct("<HBBII9hIh6HH")
MOTOR = struct.Struct("<HBBII4HH")

assert SENSOR.size == 50
assert MOTOR.size == 22


class ProtocolError(Exception):
    pass


def crc16(data):
    return binascii.crc_hqx(data, 0xFFFF)


def encode_sensor(
    sequence,
    simulation_time_us,
    gyro,
    accel,
    mag,
    pressure_pa,
    temperature_centi_c,
    rc,
):
    if len(rc) != 6:
        raise ProtocolError("Expected six RC channels")

    if not all(1000 <= value <= 2000 for value in rc):
        raise ProtocolError("Invalid RC channel")

    if not 30000 <= pressure_pa <= 110000:
        raise ProtocolError("Invalid pressure")

    if not -4000 <= temperature_centi_c <= 8500:
        raise ProtocolError("Invalid temperature")

    if not any(mag):
        raise ProtocolError("Invalid magnetic field")

    packet = SENSOR.pack(
        SENSOR_MAGIC,
        PROTOCOL_VERSION,
        REQUIRED_VALIDITY,
        sequence & 0xFFFFFFFF,
        simulation_time_us & 0xFFFFFFFF,
        *gyro,
        *accel,
        *mag,
        pressure_pa,
        temperature_centi_c,
        *rc,
        0,
    )

    return packet[:-2] + struct.pack(
        "<H",
        crc16(packet[:-2]),
    )


def decode_sensor(packet):
    if len(packet) != SENSOR.size:
        raise ProtocolError("Sensor packet length")

    values = SENSOR.unpack(packet)

    if values[0] != SENSOR_MAGIC:
        raise ProtocolError("Sensor magic")

    if values[1] != PROTOCOL_VERSION:
        raise ProtocolError("Sensor version")

    if values[2] != REQUIRED_VALIDITY:
        raise ProtocolError("Sensor validity")

    if crc16(packet[:-2]) != values[-1]:
        raise ProtocolError("Sensor CRC")

    if not any(values[11:14]):
        raise ProtocolError("Sensor magnetometer")

    if not 30000 <= values[14] <= 110000:
        raise ProtocolError("Sensor pressure")

    if not -4000 <= values[15] <= 8500:
        raise ProtocolError("Sensor temperature")

    if not all(
        1000 <= value <= 2000
        for value in values[16:22]
    ):
        raise ProtocolError("Sensor RC")

    return values


def encode_motor(sequence, time_us, flags, motors):
    if len(motors) != 4:
        raise ProtocolError("Expected four motors")

    packet = MOTOR.pack(
        MOTOR_MAGIC,
        PROTOCOL_VERSION,
        flags,
        sequence & 0xFFFFFFFF,
        time_us & 0xFFFFFFFF,
        *motors,
        0,
    )

    return packet[:-2] + struct.pack(
        "<H",
        crc16(packet[:-2]),
    )


def decode_motor(packet, expected_sequence):
    if len(packet) != MOTOR.size:
        raise ProtocolError("Motor packet length")

    values = MOTOR.unpack(packet)

    magic = values[0]
    version = values[1]
    flags = values[2]
    sequence = values[3]
    controller_time = values[4]
    motors = values[5:9]

    if magic != MOTOR_MAGIC:
        raise ProtocolError("Motor magic")

    if version != PROTOCOL_VERSION:
        raise ProtocolError("Motor version")

    if crc16(packet[:-2]) != values[-1]:
        raise ProtocolError("Motor CRC")

    if sequence != (expected_sequence & 0xFFFFFFFF):
        raise ProtocolError("Unexpected sequence")

    known_flags = FLAG_VALID | FLAG_ARMED | FLAG_FAULT

    if flags & ~known_flags:
        raise ProtocolError("Unknown motor flags")

    if flags & FLAG_FAULT:
        raise ProtocolError("Controller fault")

    if not flags & FLAG_VALID:
        raise ProtocolError("Invalid controller output")

    for value in motors:
        if not MOTOR_STOP_US <= value <= MOTOR_MAX_US:
            raise ProtocolError("Motor range")

    armed = bool(flags & FLAG_ARMED)

    if not armed and any(
        value != MOTOR_STOP_US for value in motors
    ):
        raise ProtocolError("Disarmed motor output")

    return armed, motors, controller_time
