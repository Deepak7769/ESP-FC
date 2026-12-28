import unittest
from unittest.mock import patch

from offline import DEFAULTS, describe, profile, replay, snapshot
from protocol import ProtocolError, encode_sensor
from configuration import SAFE_RC


class OfflineTests(unittest.TestCase):
    def setUp(self):
        self.packet = encode_sensor(4, 16000, (1, -2, 3), (0, 0, 2048),
                                    (250, 0, -400), 101325, 2500, SAFE_RC)

    def test_mock_is_never_serial(self):
        data = snapshot("virtual", self.packet, 16000, 10)
        title, body = describe(data, 10.1)
        self.assertIn("mock", title)
        self.assertIn("16000", body)
        self.assertIn("0x1F", body)
        self.assertIn("101325", body)
        self.assertIn("STALE", describe(data, 11)[1])

    def test_serial_status_ages_out(self):
        data = snapshot("monitor", self.packet, 123, 10)
        self.assertIn("Validated serial", describe(data, 10)[0])
        self.assertIn("unknown", describe(data, 10)[0])
        self.assertIn("stale", describe(data, 11)[0])

    def test_bad_crc(self):
        packet = bytearray(self.packet)
        packet[20] ^= 1
        with self.assertRaises(ProtocolError):
            snapshot("virtual", packet, 0, 0)

    def test_no_sample_and_fault(self):
        self.assertIn("No valid", describe({}, 0)[1])
        self.assertIn("FAULT", describe({"error": "timeout"}, 0)[0])

    def test_staged_values_do_not_change_prior_replay(self):
        rows = list(DEFAULTS)
        prior = replay(rows)
        rows[0] = (1, 2, 3)
        self.assertEqual(replay(rows)[0], (6, 5, 1))
        self.assertEqual(prior, replay(DEFAULTS))
        self.assertNotEqual(prior[0], replay(rows)[0])

    def test_reserved_fields(self):
        rows = list(DEFAULTS)
        rows[5] = (40, 20, 20)
        self.assertEqual(profile(rows)[5], (40, 0, 0))

    def test_profile_environment_cannot_open_device(self):
        from firmware_endpoint import FirmwareEndpoint
        with patch.dict("os.environ", {"F450_PID_PROFILE": "fixture.json"}):
            with patch("serial.Serial") as port:
                with self.assertRaises(ValueError):
                    FirmwareEndpoint.open("fixture")
                port.assert_not_called()
