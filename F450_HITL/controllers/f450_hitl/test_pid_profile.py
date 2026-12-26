import tempfile
import unittest

from pathlib import Path

from pid_profile import (
    APPLY,
    DEFAULTS,
    PACKET,
    READ,
    RESPONSE,
    configure,
    decode,
    editable,
    encode,
    load_profile,
    save_profile,
    validate,
)

from protocol import ProtocolError


class FakePidStream:
    def __init__(self):
        self.config = DEFAULTS
        self.pending = bytearray()
        self.commands = []
        self.bad_readback = False

    @property
    def in_waiting(self):
        return len(self.pending)

    def write(self, packet):
        data = PACKET.unpack(packet)

        command = data[2]

        self.commands.append(command)

        if command == APPLY:
            flat = data[3:-1]

            self.config = tuple(
                tuple(flat[i:i + 3])
                for i in range(0, 30, 3)
            )

        result = self.config

        if (
            self.bad_readback
            and len(self.commands) == 3
        ):
            result = DEFAULTS

        self.pending.extend(
            encode(RESPONSE, result)
        )

        return len(packet)

    def read(self, length):
        length = min(length, 5)

        data = bytes(
            self.pending[:length]
        )

        del self.pending[:length]

        return data


class PidProfileTests(unittest.TestCase):
    def test_packet_size(self):
        self.assertEqual(PACKET.size, 36)

    def test_default_roundtrip(self):
        packet = encode(
            RESPONSE,
            DEFAULTS,
        )

        self.assertEqual(
            decode(packet),
            DEFAULTS,
        )

    def test_crc_rejected(self):
        packet = bytearray(
            encode(RESPONSE, DEFAULTS)
        )

        packet[8] ^= 1

        with self.assertRaises(ProtocolError):
            decode(packet)

    def test_invalid_range(self):
        gains = list(DEFAULTS)
        gains[0] = (251, 80, 24)

        with self.assertRaises(ValueError):
            validate(gains)

    def test_negative_value(self):
        gains = list(DEFAULTS)
        gains[0] = (-1, 80, 24)

        with self.assertRaises(ValueError):
            validate(gains)

    def test_fractional_value(self):
        gains = list(DEFAULTS)
        gains[0] = (45.5, 80, 24)

        with self.assertRaises(ValueError):
            validate(gains)

    def test_invalid_group_count(self):
        with self.assertRaises(ValueError):
            validate(DEFAULTS[:-1])

    def test_editable_groups(self):
        self.assertTrue(editable(0, 0))
        self.assertTrue(editable(1, 1))
        self.assertTrue(editable(2, 2))
        self.assertTrue(editable(3, 0))
        self.assertTrue(editable(5, 0))
        self.assertTrue(editable(6, 2))

        self.assertFalse(editable(4, 0))
        self.assertFalse(editable(5, 1))
        self.assertFalse(editable(5, 2))
        self.assertFalse(editable(7, 0))
        self.assertFalse(editable(8, 1))
        self.assertFalse(editable(9, 2))

    def test_profile_file(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "profile.json"

            save_profile(path, DEFAULTS)

            self.assertEqual(
                load_profile(path),
                DEFAULTS,
            )

    def test_apply_and_readback(self):
        stream = FakePidStream()

        gains = list(DEFAULTS)
        gains[0] = (50, 85, 25)

        original, result = configure(
            stream,
            gains,
        )

        self.assertEqual(original, DEFAULTS)

        self.assertEqual(
            result[0],
            (50, 85, 25),
        )

        self.assertEqual(
            stream.commands,
            [READ, APPLY, READ],
        )

    def test_readonly_preserved(self):
        stream = FakePidStream()

        gains = list(DEFAULTS)
        gains[7] = (50, 60, 70)

        _, result = configure(
            stream,
            gains,
        )

        self.assertEqual(
            result[7],
            DEFAULTS[7],
        )

    def test_readback_mismatch(self):
        stream = FakePidStream()

        stream.bad_readback = True

        gains = list(DEFAULTS)
        gains[0] = (50, 85, 25)

        with self.assertRaises(ProtocolError):
            configure(stream, gains)


if __name__ == "__main__":
    unittest.main()
