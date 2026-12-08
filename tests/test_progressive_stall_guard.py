"""Unit tests for progressive speed-based stop_free_m and ΔI(ly) electrical stall guard."""
import sys
import time
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).parents[1] / "app"))
import ebo_server as S  # noqa: E402


class ProgressiveAndStallGuardTests(unittest.TestCase):
    def test_progressive_stop_free_m_scales_smoothly_with_throttle(self):
        # Default base 0.25 m: crawl <=0.25 -> 0.15 m, 0.35 -> 0.17 m, 0.60 -> 0.22 m, 1.00 -> 0.30 m
        self.assertAlmostEqual(S.progressive_stop_free_m(0.25, None), 0.25)
        self.assertAlmostEqual(S.progressive_stop_free_m(0.25, 0.0), 0.25)
        self.assertAlmostEqual(S.progressive_stop_free_m(0.25, 0.25), 0.15)
        self.assertAlmostEqual(S.progressive_stop_free_m(0.25, 0.35), 0.17)
        self.assertAlmostEqual(S.progressive_stop_free_m(0.25, 0.60), 0.22)
        self.assertAlmostEqual(S.progressive_stop_free_m(0.25, 1.00), 0.30)
        # Respects explicit higher base config override (e.g. 0.50 m -> 2x scaled)
        self.assertAlmostEqual(S.progressive_stop_free_m(0.50, 0.25), 0.30)
        self.assertAlmostEqual(S.progressive_stop_free_m(0.50, 1.00), 0.60)

    def test_stall_threshold_separates_free_roll_from_stall(self):
        # Phase 4A max free-roll ΔI was +0.224 A; Phase 2 stalls were +0.33 (0.55), +0.39 (0.75), +0.52 (1.00)
        self.assertGreater(S.stall_delta_threshold_a(0.55), 0.25)
        self.assertLess(S.stall_delta_threshold_a(0.55), 0.32)
        self.assertGreater(S.stall_delta_threshold_a(0.75), 0.30)
        self.assertLess(S.stall_delta_threshold_a(0.75), 0.38)
        self.assertGreater(S.stall_delta_threshold_a(1.00), 0.36)
        self.assertLess(S.stall_delta_threshold_a(1.00), 0.48)

    def test_electrical_stall_aborts_move_regardless_of_ir_led_offset(self):
        # Simulate IR LEDs ON (-0.71 A idle baseline), then motor stalls to -1.08 A (ΔI = +0.37 A >= 0.292 A)
        fake_bridge = mock.Mock()
        fake_bridge.charge = 0
        now0 = time.time()
        fake_bridge.telemetry = {"battery": {"current": -0.71, "charge_status": 0}}
        fake_bridge.telemetry_updated = {"battery": now0}

        sent = []

        def fake_send_motor(ly=0.0, rx=0.0, lx=0.0, ry=0.0, buttons=0):
            sent.append((ly, rx))
            # After ~42 frames (~0.84s), simulate stalled battery telemetry arriving
            if len(sent) == 42:
                fake_bridge.telemetry["battery"]["current"] = -1.08
                fake_bridge.telemetry_updated["battery"] = time.time() + 0.30

        with mock.patch.object(S, "bridge", fake_bridge), \
             mock.patch.object(S, "guard", None), \
             mock.patch.object(S, "warmup_if_idle", return_value=0.0), \
             mock.patch.object(S, "send_motor", side_effect=fake_send_motor), \
             mock.patch.object(S, "STALL_WARMUP_S", 0.05), \
             mock.patch.object(S, "MOTOR_FRAME_S", 0.002):
            res = S._do_move_core(-0.55, 0.0, 0.20)

        self.assertFalse(res["ok"])
        self.assertTrue(res.get("stopped_by_stall"))
        self.assertAlmostEqual(res["delta_current_a"], 0.37, delta=0.01)
        self.assertEqual(sent[-1], (0.0, 0.0))

    def test_free_roll_does_not_trip_electrical_stall(self):
        fake_bridge = mock.Mock()
        fake_bridge.charge = 0
        now0 = time.time()
        fake_bridge.telemetry = {"battery": {"current": -0.42, "charge_status": 0}}
        fake_bridge.telemetry_updated = {"battery": now0}

        def fake_send_motor(ly=0.0, rx=0.0, lx=0.0, ry=0.0, buttons=0):
            # Normal free rolling: -0.63 A (ΔI = +0.21 A < 0.292 A threshold)
            fake_bridge.telemetry["battery"]["current"] = -0.63
            fake_bridge.telemetry_updated["battery"] = time.time()

        with mock.patch.object(S, "bridge", fake_bridge), \
             mock.patch.object(S, "guard", None), \
             mock.patch.object(S, "warmup_if_idle", return_value=0.0), \
             mock.patch.object(S, "send_motor", side_effect=fake_send_motor), \
             mock.patch.object(S, "STALL_WARMUP_S", 0.01), \
             mock.patch.object(S, "MOTOR_FRAME_S", 0.002):
            res = S._do_move_core(-0.55, 0.0, 0.08)

        self.assertTrue(res["ok"])
        self.assertNotIn("stopped_by_stall", res)

    def test_final_approach_stop_threshold_allows_dock_tower_nose_alignment(self):
        # Firmware dock weave noses to ~0.03-0.05 m of the dock IR tower before spinning 180°
        self.assertLessEqual(S.DOCKWATCH_FINAL_STOP_M, 0.025)
        self.assertGreater(S.DOCKWATCH_FINAL_STOP_M, 0.0)


if __name__ == "__main__":
    unittest.main()
