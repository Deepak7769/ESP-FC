import unittest

from configuration import (
    FLAG_ARMED,
    FLAG_VALID,
    FLAG_FAULT,
    SAFE_RC,
)

from protocol import (
    SENSOR,
    MOTOR,
    ProtocolError,
    crc16,
    decode_sensor,
    decode_motor,
    encode_sensor,
    encode_motor,
)

from virtual_endpoint import VirtualEndpoint


class ProtocolTests(unittest.TestCase):
    def sensor(self, sequence=0, time_us=0, rc=SAFE_RC):
        return encode_sensor(
            sequence,
            time_us,
            (0, 0, 0),
            (0, 0, 2048),
            (250, 0, 400),
            101325,
            2500,
            rc,
        )

    def test_packet_sizes(self):
        self.assertEqual(SENSOR.size, 50)
        self.assertEqual(MOTOR.size, 22)

    def test_crc_reference(self):
        self.assertEqual(
            crc16(b"123456789"),
            0x29B1,
        )

    def test_sensor_magic(self):
        self.assertEqual(
            self.sensor()[:2],
            b"\x48\x53",
        )

    def test_sensor_contents(self):
        values = decode_sensor(self.sensor())

        self.assertEqual(values[3], 0)
        self.assertEqual(values[4], 0)
        self.assertEqual(values[10], 2048)
        self.assertEqual(values[14], 101325)
        self.assertEqual(values[15], 2500)
        self.assertEqual(values[16:22], SAFE_RC)

    def test_corrupt_sensor(self):
        packet = bytearray(self.sensor())
        packet[15] ^= 1

        with self.assertRaises(ProtocolError):
            decode_sensor(packet)

    def test_disarmed_response(self):
        packet = encode_motor(
            0,
            100,
            FLAG_VALID,
            (1000,) * 4,
        )

        armed, motors, _ = decode_motor(packet, 0)

        self.assertFalse(armed)
        self.assertEqual(motors, (1000,) * 4)

    def test_armed_response(self):
        packet = encode_motor(
            1,
            4000,
            FLAG_VALID | FLAG_ARMED,
            (1200, 1300, 1400, 1500),
        )

        armed, motors, _ = decode_motor(packet, 1)

        self.assertTrue(armed)
        self.assertEqual(
            motors,
            (1200, 1300, 1400, 1500),
        )

    def test_disarmed_nonzero_thrust(self):
        packet = encode_motor(
            0,
            0,
            FLAG_VALID,
            (1200,) * 4,
        )

        with self.assertRaises(ProtocolError):
            decode_motor(packet, 0)

    def test_motor_fault(self):
        packet = encode_motor(
            0,
            0,
            FLAG_FAULT,
            (1000,) * 4,
        )

        with self.assertRaises(ProtocolError):
            decode_motor(packet, 0)

    def test_motor_crc(self):
        packet = bytearray(
            encode_motor(
                0,
                0,
                FLAG_VALID,
                (1000,) * 4,
            )
        )

        packet[10] ^= 1

        with self.assertRaises(ProtocolError):
            decode_motor(packet, 0)

    def test_wrong_sequence(self):
        packet = encode_motor(
            3,
            12000,
            FLAG_VALID,
            (1000,) * 4,
        )

        with self.assertRaises(ProtocolError):
            decode_motor(packet, 2)

    def test_session_start(self):
        endpoint = VirtualEndpoint()

        endpoint.exchange(self.sensor())
        endpoint.exchange(self.sensor(1, 4000))

    def test_session_rejects_gap(self):
        endpoint = VirtualEndpoint()

        endpoint.exchange(self.sensor())

        with self.assertRaises(ProtocolError):
            endpoint.exchange(self.sensor(2, 8000))

    def test_session_rejects_wrong_time(self):
        endpoint = VirtualEndpoint()

        endpoint.exchange(self.sensor())

        with self.assertRaises(ProtocolError):
            endpoint.exchange(self.sensor(1, 5000))

    def test_session_rejects_armed_start(self):
        endpoint = VirtualEndpoint()

        rc = list(SAFE_RC)
        rc[4] = 2000

        with self.assertRaises(ProtocolError):
            endpoint.exchange(self.sensor(rc=rc))


if __name__ == "__main__":
    unittest.main()
