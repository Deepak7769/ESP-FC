import unittest

from configuration import (
    FLAG_ARMED,
    FLAG_FAULT,
    FLAG_VALID,
    SAFE_RC,
)

from firmware_endpoint import FirmwareEndpoint
from flight_controls import FlightControls

from protocol import (
    ProtocolError,
    encode_motor,
    encode_sensor,
)


class FakeClock:
    def __init__(self):
        self.now = 0

    def clock(self):
        self.now += 10_000
        return self.now

    def sleep(self, seconds):
        self.now += int(
            seconds * 1_000_000_000
        )


class FakeStream:
    def __init__(self):
        self.response = b""
        self.pending = bytearray()

        self.closed = False
        self.partial_write = False

        self.chunk_size = 22
        self.sent = []

    @property
    def in_waiting(self):
        return len(self.pending)

    def write(self, packet):
        self.sent.append(bytes(packet))

        if self.partial_write:
            return len(packet) - 1

        self.pending.extend(self.response)

        return len(packet)

    def read(self, length):
        length = min(
            length,
            self.chunk_size,
        )

        result = bytes(
            self.pending[:length]
        )

        del self.pending[:length]

        return result

    def close(self):
        self.closed = True


class FirmwareEndpointTests(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.stream = FakeStream()

        self.endpoint = FirmwareEndpoint(
            self.stream,
            self.clock.clock,
            self.clock.sleep,
        )

    def sensor(self, sequence=0, rc=SAFE_RC):
        return encode_sensor(
            sequence,
            sequence * 4000,
            (0, 0, 0),
            (0, 0, 2048),
            (250, 0, 400),
            101325,
            2500,
            rc,
        )

    def motor(
        self,
        sequence=0,
        flags=FLAG_VALID,
    ):
        return encode_motor(
            sequence,
            sequence * 4000,
            flags,
            (1000,) * 4,
        )

    def test_normal_exchange(self):
        self.stream.response = self.motor()

        result = self.endpoint.exchange(
            self.sensor()
        )

        self.assertEqual(
            result,
            self.stream.response,
        )

        self.assertEqual(
            self.endpoint.frames,
            1,
        )

    def test_fragmented_response(self):
        self.stream.chunk_size = 3
        self.stream.response = self.motor()

        result = self.endpoint.exchange(
            self.sensor()
        )

        self.assertEqual(
            result,
            self.stream.response,
        )

    def test_no_response(self):
        with self.assertRaises(ProtocolError):
            self.endpoint.exchange(
                self.sensor()
            )

        self.assertTrue(
            self.endpoint.faulted
        )

    def test_partial_write(self):
        self.stream.partial_write = True

        with self.assertRaises(ProtocolError):
            self.endpoint.exchange(
                self.sensor()
            )

    def test_wrong_sequence(self):
        self.stream.response = self.motor(1)

        with self.assertRaises(ProtocolError):
            self.endpoint.exchange(
                self.sensor()
            )

    def test_corrupt_response(self):
        packet = bytearray(self.motor())

        packet[12] ^= 1

        self.stream.response = bytes(packet)

        with self.assertRaises(ProtocolError):
            self.endpoint.exchange(
                self.sensor()
            )

    def test_fault_response(self):
        self.stream.response = self.motor(
            flags=FLAG_FAULT
        )

        with self.assertRaises(ProtocolError):
            self.endpoint.exchange(
                self.sensor()
            )

    def test_fault_latched(self):
        with self.assertRaises(ProtocolError):
            self.endpoint.exchange(
                self.sensor()
            )

        self.stream.response = self.motor()

        with self.assertRaises(ProtocolError):
            self.endpoint.exchange(
                self.sensor()
            )

        self.assertEqual(
            len(self.stream.sent),
            1,
        )

    def test_unexpected_armed_feedback(self):
        self.stream.response = self.motor(
            flags=FLAG_VALID | FLAG_ARMED
        )

        with self.assertRaises(ProtocolError):
            self.endpoint.exchange(
                self.sensor()
            )

    def test_unsafe_initial_arm(self):
        rc = list(SAFE_RC)
        rc[4] = 2000

        with self.assertRaises(ProtocolError):
            self.endpoint.exchange(
                self.sensor(rc=rc)
            )

        self.assertEqual(
            len(self.stream.sent),
            0,
        )

    def test_unsafe_initial_throttle(self):
        rc = list(SAFE_RC)
        rc[2] = 1500

        with self.assertRaises(ProtocolError):
            self.endpoint.exchange(
                self.sensor(rc=rc)
            )

    def test_unexpected_queued_data(self):
        self.stream.pending.extend(
            b"\x01\x02"
        )

        with self.assertRaises(ProtocolError):
            self.endpoint.exchange(
                self.sensor()
            )

    def test_frame_pacing(self):
        self.stream.response = self.motor(0)

        self.endpoint.exchange(
            self.sensor(0)
        )

        self.stream.response = self.motor(1)

        self.endpoint.exchange(
            self.sensor(1)
        )

        self.assertGreaterEqual(
            self.endpoint.send_intervals[0],
            4000,
        )

    def test_late_host_step(self):
        self.stream.response = self.motor()

        self.endpoint.exchange(
            self.sensor()
        )

        self.clock.now += 12_000_000

        with self.assertRaises(ProtocolError):
            self.endpoint.exchange(
                self.sensor(1)
            )

    def test_close(self):
        self.endpoint.close()

        self.assertTrue(self.stream.closed)

        with self.assertRaises(ProtocolError):
            self.endpoint.exchange(
                self.sensor()
            )


class FlightControlTests(unittest.TestCase):
    def test_startup_disarmed(self):
        controls = FlightControls()

        rc = controls.update(
            {ord("A"), ord("W")},
            0,
        )

        self.assertEqual(rc[4], 1000)
        self.assertEqual(rc[2], 1000)

    def test_arm_low_throttle(self):
        controls = FlightControls()

        rc = controls.update(
            {ord("A"), ord("W")},
            250,
        )

        self.assertEqual(rc[4], 2000)
        self.assertEqual(rc[2], 1000)

    def test_throttle_after_confirmation(self):
        controls = FlightControls()

        controls.update(
            {ord("A")},
            250,
        )

        controls.feedback(True)

        rc = controls.update(
            {ord("W")},
            251,
        )

        self.assertEqual(rc[2], 1001)

    def test_space_stops(self):
        controls = FlightControls()

        controls.update(
            {ord("A")},
            250,
        )

        controls.feedback(True)

        rc = controls.update(
            {32},
            251,
        )

        self.assertEqual(rc[4], 1000)
        self.assertEqual(rc[2], 1000)

    def test_lost_arm_feedback(self):
        controls = FlightControls()

        controls.update(
            {ord("A")},
            250,
        )

        controls.feedback(True)
        controls.feedback(False)

        self.assertFalse(
            controls.arm_requested
        )

        self.assertEqual(
            controls.throttle,
            1000,
        )


if __name__ == "__main__":
    unittest.main()
