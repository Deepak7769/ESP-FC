import json
import struct
import time

from pathlib import Path

from protocol import ProtocolError, crc16


MAGIC = 0x5048
VERSION = 1

READ = 1
APPLY = 2
RESPONSE = 3

PACKET = struct.Struct("<HBB30BH")

assert PACKET.size == 36


GROUPS = (
    "Roll",
    "Pitch",
    "Yaw",
    "Level",
    "Magnetometer",
    "Altitude",
    "Vertical velocity",
    "Position",
    "Position rate",
    "Navigation rate",
)

TERMS = ("P", "I", "D")

DEFAULTS = (
    (45, 80, 24),
    (47, 84, 27),
    (45, 80, 0),
    (45, 0, 0),
    (0, 0, 0),
    (80, 0, 0),
    (80, 60, 40),
    (0, 0, 0),
    (0, 0, 0),
    (0, 0, 0),
)

FEEDFORWARD = (
    88, 92, 88, 0, 0,
    0, 20, 0, 0, 0,
)

MAX_GAIN = 250


def editable(group, term):
    if group in (0, 1, 2, 3, 6):
        return True

    return group == 5 and term == 0


def validate(gains):
    if not isinstance(gains, (tuple, list)):
        raise ValueError("Invalid PID profile")

    if len(gains) != len(GROUPS):
        raise ValueError("Expected ten PID groups")

    result = []

    for group, row in enumerate(gains):
        if not isinstance(row, (tuple, list)):
            raise ValueError("Invalid PID row")

        if len(row) != 3:
            raise ValueError("Expected three PID terms")

        values = []

        for term, value in enumerate(row):
            if type(value) is not int:
                raise ValueError(
                    f"{GROUPS[group]} {TERMS[term]} "
                    "must be an integer"
                )

            if not 0 <= value <= MAX_GAIN:
                raise ValueError(
                    f"{GROUPS[group]} {TERMS[term]} "
                    "must be between 0 and 250"
                )

            values.append(value)

        result.append(tuple(values))

    return tuple(result)


def save_profile(path, gains):
    data = {
        "schema": 1,
        "groups": list(GROUPS),
        "gains": validate(gains),
    }

    path = Path(path)

    path.parent.mkdir(
        parents=True,
        exist_ok=True,
    )

    temporary = path.with_suffix(".tmp")

    temporary.write_text(
        json.dumps(data, indent=2),
        encoding="utf-8",
    )

    temporary.replace(path)


def load_profile(path):
    data = json.loads(
        Path(path).read_text(
            encoding="utf-8"
        )
    )

    if data.get("schema") != 1:
        raise ValueError("Unsupported profile schema")

    if data.get("groups") != list(GROUPS):
        raise ValueError("PID group order mismatch")

    return validate(data["gains"])


def encode(command, gains):
    values = validate(gains)

    flat = [
        value
        for row in values
        for value in row
    ]

    packet = PACKET.pack(
        MAGIC,
        VERSION,
        command,
        *flat,
        0,
    )

    return packet[:-2] + struct.pack(
        "<H",
        crc16(packet[:-2]),
    )


def decode(packet):
    if len(packet) != PACKET.size:
        raise ProtocolError("PID packet length")

    values = PACKET.unpack(packet)

    if values[0] != MAGIC:
        raise ProtocolError("PID magic")

    if values[1] != VERSION:
        raise ProtocolError("PID version")

    if values[2] != RESPONSE:
        raise ProtocolError("PID request rejected")

    if crc16(packet[:-2]) != values[-1]:
        raise ProtocolError("PID CRC")

    flat = values[3:-1]

    return validate([
        flat[index:index + 3]
        for index in range(0, 30, 3)
    ])


def request(stream, command, gains):
    packet = encode(command, gains)

    if stream.in_waiting:
        raise ProtocolError(
            "Unexpected startup serial data"
        )

    if stream.write(packet) != len(packet):
        raise ProtocolError(
            "Incomplete PID transmission"
        )

    deadline = time.monotonic() + 1.0

    data = bytearray()

    while len(data) < PACKET.size:
        if time.monotonic() >= deadline:
            raise ProtocolError(
                "PID interface unavailable or timed out"
            )

        chunk = stream.read(
            PACKET.size - len(data)
        )

        if chunk:
            data.extend(chunk)
        else:
            time.sleep(0.001)

    return decode(bytes(data))


def configure(stream, requested):
    requested = validate(requested)

    empty = ((0, 0, 0),) * 10

    original = request(
        stream,
        READ,
        empty,
    )

    merged = [
        list(row)
        for row in original
    ]

    for group in range(10):
        for term in range(3):
            if editable(group, term):
                merged[group][term] = (
                    requested[group][term]
                )

    merged = validate(merged)

    applied = request(
        stream,
        APPLY,
        merged,
    )

    if applied != merged:
        raise ProtocolError(
            "Applied PID values differ"
        )

    readback = request(
        stream,
        READ,
        empty,
    )

    if readback != merged:
        raise ProtocolError(
            "Firmware PID readback mismatch"
        )

    return original, readback
