import struct
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import MagicMock

import motortest


def make_msp_response(cmd_id: int, payload: bytes = b"", direction: bytes = b">") -> bytes:
    chk = len(payload) ^ cmd_id
    for b in payload:
        chk ^= b
    return b"$M" + direction + struct.pack("<BB", len(payload), cmd_id) + payload + bytes([chk])


class FakeSerial:
    def __init__(self, rx_bytes: bytes = b"") -> None:
        self._rx = bytearray(rx_bytes)
        self.tx_packets = []
        self.is_open = True

    def reset_input_buffer(self) -> None:
        pass

    def reset_output_buffer(self) -> None:
        pass

    def write(self, data: bytes) -> int:
        self.tx_packets.append(data)
        return len(data)

    def flush(self) -> None:
        pass

    def read(self, n: int = 1) -> bytes:
        chunk = bytes(self._rx[:n])
        del self._rx[:n]
        return chunk

    def close(self) -> None:
        self.is_open = False


class TestMotortestExhaustive(unittest.TestCase):
    def _make_fake_client(self, fake_ser: FakeSerial) -> motortest.SafeMSPClient:
        client = object.__new__(motortest.SafeMSPClient)
        client._ser = fake_ser
        client._lock = threading.Lock()
        client.timeout = 0.2
        return client

    def test_01_msp_packet_checksum(self) -> None:
        pkt = motortest.build_msp_v1_packet(motortest.MSP_FC_VARIANT, b"")
        self.assertEqual(pkt, b"$M<\x00\x02\x02")
        with self.assertRaises(ValueError):
            motortest.build_msp_v1_packet(300, b"")
        with self.assertRaises(ValueError):
            motortest.build_msp_v1_packet(1, b"x" * 256)

    def test_02_corrupted_truncated_and_garbage_frames(self) -> None:
        # Checksum invalide
        client = self._make_fake_client(FakeSerial(b"$M>\x04\x02BTFL\xff"))
        with self.assertRaises(motortest.MSPProtocolError):
            client.get_fc_variant()

        # Payload tronqué
        client2 = self._make_fake_client(FakeSerial(b"$M>\x04\x02BT"))
        with self.assertRaises(motortest.MSPProtocolError):
            client2.get_fc_variant()

        # Bruit avant une trame valide + mauvaise commande ignorée
        noise = b"\x00\xffjunk" + make_msp_response(99, b"\x01") + make_msp_response(motortest.MSP_FC_VARIANT, b"BTFL")
        client3 = self._make_fake_client(FakeSerial(noise))
        self.assertEqual(client3.get_fc_variant(), "BTFL")

    def test_03_disconnected_port_raises_protocol_error(self) -> None:
        ser = FakeSerial()
        ser.is_open = False
        client = self._make_fake_client(ser)
        with self.assertRaises(motortest.MSPProtocolError):
            client.get_fc_variant()

    def test_04_security_blocks_forbidden_commands(self) -> None:
        client = self._make_fake_client(FakeSerial())
        for bad_cmd in (68, 250, 200, 210, 215, 254):
            with self.assertRaises(motortest.SecurityViolationError):
                client._validate_command_security(bad_cmd)

    def test_05_throttle_ceiling_and_length_enforced(self) -> None:
        client = self._make_fake_client(FakeSerial())
        with self.assertRaises(motortest.SecurityViolationError):
            client.set_motors([1501, 1000, 1000, 1000])
        with self.assertRaises(motortest.SecurityViolationError):
            client.set_motors([999, 1000, 1000, 1000])
        with self.assertRaises(ValueError):
            client.set_motors([1000, 1000])

    def test_06_stage_duration_ceiling_enforced(self) -> None:
        runner = motortest.MotorTestRunner(MagicMock(), [1])
        with self.assertRaises(motortest.SecurityViolationError):
            runner._run_stage(1, 1000, 1200, 3.1, 1, (0.0, 0.0, 0.0), (1.0, 1.0, 1.0), 4.1, 10.0)

    def test_07_all_profiles_respect_hard_ceilings(self) -> None:
        for prof in motortest.DRONE_PROFILES.values():
            self.assertLessEqual(prof.friction_throttle, motortest.MAX_THROTTLE_SAFE)
            self.assertLessEqual(prof.low_throttle, motortest.MAX_THROTTLE_SAFE)
            self.assertLessEqual(prof.mid_throttle, motortest.MAX_THROTTLE_SAFE)
            self.assertLessEqual(prof.low_duration_s, motortest.MAX_STAGE_DURATION_SAFE)
            self.assertLessEqual(prof.mid_duration_s, motortest.MAX_STAGE_DURATION_SAFE)

    def test_08_emergency_stop_recovers_from_serial_write_errors(self) -> None:
        ser = FakeSerial()
        ser.write = MagicMock(side_effect=OSError("USB unplugged"))
        client = self._make_fake_client(ser)
        # Ne doit JAMAIS lever d'exception même si le port USB est arraché
        client.emergency_stop()
        self.assertGreaterEqual(ser.write.call_count, 3)

    def test_09_analog_7byte_vs_9byte_parsing(self) -> None:
        p7 = struct.pack("<BHHh", 41, 120, 900, 150)  # 4.1V legacy, 1.50A
        c1 = self._make_fake_client(FakeSerial(make_msp_response(motortest.MSP_ANALOG, p7)))
        a1 = c1.get_analog()
        self.assertAlmostEqual(a1.vbat, 4.1, places=2)
        self.assertAlmostEqual(a1.current_a, 1.5, places=2)

        p9 = struct.pack("<BHHhH", 42, 120, 900, 245, 426)  # 4.26V précis
        c2 = self._make_fake_client(FakeSerial(make_msp_response(motortest.MSP_ANALOG, p9)))
        a2 = c2.get_analog()
        self.assertAlmostEqual(a2.vbat, 4.26, places=2)

    def test_10_motor_telemetry_edge_cases(self) -> None:
        c_unsup = self._make_fake_client(FakeSerial(make_msp_response(motortest.MSP_MOTOR_TELEMETRY, b"", b"!")))
        self.assertIsNone(c_unsup.get_motor_telemetry())

        c_empty = self._make_fake_client(FakeSerial(make_msp_response(motortest.MSP_MOTOR_TELEMETRY, b"")))
        self.assertIsNone(c_empty.get_motor_telemetry())

        c_trunc = self._make_fake_client(FakeSerial(make_msp_response(motortest.MSP_MOTOR_TELEMETRY, b"\x04\x01\x02")))
        self.assertIsNone(c_trunc.get_motor_telemetry())

    def test_11_multicell_lipo_validation(self) -> None:
        self.assertEqual(motortest.validate_lipo_voltage(4.15), 1)
        self.assertEqual(motortest.validate_lipo_voltage(8.20), 2)
        self.assertEqual(motortest.validate_lipo_voltage(12.30), 3)
        self.assertEqual(motortest.validate_lipo_voltage(15.60), 4)
        self.assertEqual(motortest.validate_lipo_voltage(21.60), 6)
        for bad_v in (0.0, 3.49, 4.41, 13.8, 26.8):
            with self.assertRaises(motortest.SafetyAbortError):
                motortest.validate_lipo_voltage(bad_v)

    def test_12_parse_motor_selection_validation(self) -> None:
        self.assertEqual(motortest.parse_motor_selection("1,4,1"), [1, 4])
        for bad in ("", "0", "5", "abc", "1,x"):
            with self.assertRaises(ValueError):
                motortest.parse_motor_selection(bad)

    def test_13_detect_connected_motors_rpm_and_overcurrent(self) -> None:
        mock_client = MagicMock()
        mock_client.get_analog.return_value = motortest.AnalogSample(4.15, 0.2, 0, 0)
        mock_client.get_raw_imu.return_value = motortest.ImuSample(10, 10, 10)
        active = {"m": 0}
        mock_client.set_motors.side_effect = lambda vals: active.__setitem__(
            "m", next((i for i, v in enumerate(vals, 1) if v > 1000), 0)
        )
        mock_client.get_motor_telemetry.side_effect = lambda: [
            motortest.MotorTelemetrySample(12000 if (active["m"] == m and m in (1, 4)) else 0, 0.0, None, 4.1, 0.2)
            for m in (1, 2, 3, 4)
        ]
        self.assertEqual(motortest.detect_connected_motors(mock_client, log_fn=lambda _m: None), [1, 4])

        # Surintensité durant auto-détection -> SafetyAbortError
        mock_client.get_analog.side_effect = [
            motortest.AnalogSample(4.15, 0.2, 0, 0),
            motortest.AnalogSample(4.15, 9.5, 0, 0),
        ]
        with self.assertRaises(motortest.SafetyAbortError):
            motortest.detect_connected_motors(mock_client, log_fn=lambda _m: None)

    def test_14_runner_stop_event_aborts_cleanly(self) -> None:
        ev = threading.Event()
        ev.set()
        runner = motortest.MotorTestRunner(MagicMock(), [1], log_fn=lambda _m: None, stop_event=ev)
        with self.assertRaises(KeyboardInterrupt):
            runner.calibrate_baseline()

    def test_15_runner_aborts_on_all_watchdogs(self) -> None:
        # 1. Startup overcurrent
        mc = MagicMock()
        mc.get_analog.return_value = motortest.AnalogSample(4.15, 5.5, 0, 0)
        r = motortest.MotorTestRunner(mc, [1], log_fn=lambda _m: None)
        with self.assertRaises(motortest.SafetyAbortError):
            r._test_friction_startup(1)

        # 2. ESC overtemp
        mc.get_motor_telemetry.return_value = [motortest.MotorTelemetrySample(10000, 0.0, 86, 4.1, 1.0)]
        with self.assertRaises(motortest.SafetyAbortError):
            r._wait_esc_cooldown_if_needed(1)

        # 3. DShot desync
        mc.get_analog.return_value = motortest.AnalogSample(4.15, 0.5, 0, 0)
        mc.get_raw_imu.return_value = motortest.ImuSample(1, 1, 1)
        mc.get_motor_telemetry.return_value = [motortest.MotorTelemetrySample(12000, 25.0, 40, 4.1, 0.5)]
        with self.assertRaises(motortest.SafetyAbortError):
            r._run_stage(1, 1000, 1200, 0.3, 1, (0.0, 0.0, 0.0), (1.0, 1.0, 1.0), 4.15, 10.0)

        # 4. Voltage sag critique
        mc.get_analog.return_value = motortest.AnalogSample(3.20, 0.5, 0, 0)
        with self.assertRaises(motortest.SafetyAbortError):
            r._run_stage(1, 1000, 1200, 0.3, 1, (0.0, 0.0, 0.0), (1.0, 1.0, 1.0), 4.15, 10.0)

    def test_16_single_motor_aborted_and_multirun_exports(self) -> None:
        s_res = motortest.StageMetrics(
            1200, 2.0, 40, 30.0, 30.0, 30.0, 52.0, 2.0, "Équilibré",
            4.2, 4.15, 4.10, 0.05, 0.0, 0.0, None, None, None, None, None
        )
        s_clean = motortest.StageMetrics(
            1450, 2.5, 50, 12.0, 12.0, 12.0, 20.8, 1.8, "Équilibré",
            4.2, 4.15, 4.10, 0.05, 0.36, 0.40, 44800, 1.0, 0.0, None, None
        )
        r_single = motortest.MotorTestResult(4, True, "OK", s_res, s_clean, cells_detected=1)
        r_abort = motortest.MotorTestResult(1, True, "OK", s_res, s_clean, cells_detected=1, aborted_reason="Bloqué")

        agg = motortest.aggregate_session_runs([[r_single, r_abort]], lang="fr")
        by_idx = {r.motor_index: r for r in agg}
        self.assertEqual(by_idx[1].verdict, "VIBRATION ANORMALE / ROULEMENT SUSPECT")
        self.assertEqual(by_idx[4].verdict, "SAIN")
        self.assertTrue(any("Résonance" in d.symptome for d in by_idx[4].diagnostics))

        tbl = motortest.format_comparison_table(agg, lang="fr")
        syn = motortest.format_synthesis(agg, lang="fr")
        self.assertIn("M4", tbl)
        self.assertIn("Bloqué", syn)

        with tempfile.TemporaryDirectory() as tmp:
            html_file = motortest.export_results_html(agg, Path(tmp), lang="fr")
            csv_file = motortest.export_results_csv(agg, Path(tmp), lang="fr")
            self.assertTrue(html_file.exists())
            self.assertTrue(csv_file.exists())


if __name__ == "__main__":
    unittest.main()
