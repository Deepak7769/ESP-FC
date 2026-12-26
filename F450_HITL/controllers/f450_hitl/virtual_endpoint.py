from configuration import (
    FLAG_ARMED,
    FLAG_VALID,
    STEP_US,
)

from protocol import (
    ProtocolError,
    decode_sensor,
    encode_motor,
)


class VirtualEndpoint:
    def __init__(self):
        self.expected_sequence = 0
        self.expected_time = 0
        self.started = False

    def exchange(self, packet):
        values = decode_sensor(packet)

        sequence = values[3]
        simulation_time = values[4]
        rc = values[16:22]

        if sequence != self.expected_sequence:
            raise ProtocolError("Sensor sequence")

        if simulation_time != self.expected_time:
            raise ProtocolError("Sensor time")

        if not self.started:
            if rc[4] >= 1700 or rc[2] > 1050:
                raise ProtocolError("Unsafe initial RC")

            self.started = True

        self.expected_sequence = (
            sequence + 1
        ) & 0xFFFFFFFF

        self.expected_time = (
            simulation_time + STEP_US
        ) & 0xFFFFFFFF

        armed = rc[4] >= 1700

        flags = FLAG_VALID

        if armed:
            flags |= FLAG_ARMED
            motors = (rc[2],) * 4
        else:
            motors = (1000,) * 4

        return encode_motor(
            sequence,
            simulation_time,
            flags,
            motors,
        )
