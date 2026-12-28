"""Comprehensive unit tests for Upgrade #3:
- Faster adaptive single-pulse /turn sizing ([0.15, 0.95] s) & tighter settle
- Automatic blank-wall detection & calibrated timed fallback (rx=±0.85, [0.15, 1.2] s)
- Real physical wheel jam (high electrical ΔI spike) fail-closed separation
- Optional arena-tracker /calib/summary auto-calibration ([0.75, 1.35] clamping, 60 s cache, offline no-op)
- Zero leaked 'turn' video leases across normal, blank-wall, and error paths + dock/_servo_lock safety."""
import atexit
import io
import json
import math
import os
import shutil
import sys
import tempfile
import threading
import time
import types
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).parents[1] / "app"))
_EBO_LOG_TMPDIR = None
if "EBO_LOG_DIR" not in os.environ:
    _EBO_LOG_TMPDIR = tempfile.mkdtemp(prefix="ebolog-fast-turn-")
    os.environ["EBO_LOG_DIR"] = _EBO_LOG_TMPDIR

import ebo_server as S  # noqa: E402
import ebo_turn  # noqa: E402

if _EBO_LOG_TMPDIR is not None:
    def _cleanup(d=_EBO_LOG_TMPDIR):
        try:
            S.cmdlog.ENABLED = False
            S.cmdlog.flush(0.5)
            for f in list(S.cmdlog._files.values()):
                try:
                    f.close()
                except Exception:
                    pass
            S.cmdlog._files.clear()
        except Exception:
            pass
        shutil.rmtree(d, ignore_errors=True)
    atexit.register(_cleanup)


class _LinearTurnSim:
    """Deterministic robot + camera simulator turning at true_dps deg/s with realistic 70 deg strip_ncc limit."""

    def __init__(self, true_dps=125.0, max_direct_yaw=70.0, chain_scale=1.0,
                 std_luma=42.0, delta_i=0.18, use_settle=False):
        self.true_dps = float(true_dps)
        self.max_direct_yaw = float(max_direct_yaw)
        self.chain_scale = float(chain_scale)
        self.std_luma = std_luma
        self.delta_i = delta_i
        self.use_settle = use_settle
        self.heading = 0.0
        self.t = 100.0
        self.next_id = 1
        self.frames = {}
        self.calls = []
        self.settle_cfgs = []

    def pulse(self, rx, secs):
        sign = 1.0 if rx > 0 else -1.0
        deg = sign * float(secs) * self.true_dps
        self.heading += deg
        self.t += float(secs)
        self.calls.append((rx, secs, deg))
        info = {"ok": True}
        if self.delta_i is not None:
            info["delta_current_a"] = self.delta_i
        return True, info, self.t

    def still(self, after, max_wait, hold_s=0.0, hold_n=2):
        i = self.next_id
        self.next_id += 1
        self.frames[i] = self.heading
        out = {"ok": True, "id": i, "t": self.t}
        if self.std_luma is not None:
            out["std_luma"] = self.std_luma
        return out

    def settle(self, before_id, t_start, t_end, cfg):
        self.settle_cfgs.append(dict(cfg))
        i = self.next_id
        self.next_id += 1
        self.frames[i] = self.heading
        dt = max(cfg["settle_min_s"], 0.45)
        self.t = t_end + dt
        out = {"ok": True, "id": i, "t": self.t, "moved": True,
               "latency_s": 0.20, "latency_end_s": 0.15, "settle_s": dt}
        if self.std_luma is not None:
            out["std_luma"] = self.std_luma
        return out

    def yaw(self, a, b):
        d = self.frames[b] - self.frames[a]
        if abs(d) > self.max_direct_yaw:
            out = {"ok": False, "deg": 0.0, "ncc": 0.15}
            if self.std_luma is not None:
                out["std_luma"] = self.std_luma
            return out
        out = {"ok": True, "deg": round(d, 2), "ncc": 0.85}
        if self.std_luma is not None:
            out["std_luma"] = self.std_luma
        return out

    def chain(self, a, b, t0, t1):
        d = (self.frames[b] - self.frames[a]) * self.chain_scale
        return {"ok": True, "deg": round(d, 2), "method": "chain"}


class AdaptiveFastTurnTests(unittest.TestCase):
    def setUp(self):
        ebo_turn.RECENT_LAT.clear()

    def test_adaptive_single_pulse_60_and_90_deg_land_in_one_pulse(self):
        cfg = ebo_turn.load_config("/nonexistent")
        for target in (60.0, -60.0, 90.0, -90.0):
            sim = _LinearTurnSim(true_dps=125.0, max_direct_yaw=70.0, chain_scale=0.98)
            res = ebo_turn.run_turn(target, 5.0, 10, sim.pulse, sim, cfg, log=lambda m: None)
            self.assertTrue(res["ok"], (target, res))
            self.assertEqual(len(res["pulses"]), 1, f"{target} deg should finish in 1 pulse: {res}")
            self.assertFalse(res.get("blank_wall_fallback", False), f"textured {target} deg must NOT trigger blank wall")
            self.assertAlmostEqual(sim.heading, target, delta=2.0)
            self.assertAlmostEqual(res["turned_deg"], target, delta=3.0)
            expected_dur = round(abs(target) / 125.0, 3)
            self.assertAlmostEqual(res["pulses"][0]["dur"], expected_dur, places=3)
            self.assertGreaterEqual(res["pulses"][0]["dur"], 0.15)
            self.assertLessEqual(res["pulses"][0]["dur"], 0.95)
            # 60 deg uses direct strip_ncc; 90 deg (>70 deg overlap) cleanly chains without false blank wall!
            expected_method = "strip_ncc" if abs(target) <= 70.0 else "chain"
            self.assertEqual(res["pulses"][0]["method"], expected_method)

    def test_adaptive_pulse_bounds_and_residual_trim_blip(self):
        # 180 deg clamps pulse #1 to 0.95 s (118.75 deg) and lands in 2 pulses!
        cfg = ebo_turn.load_config("/nonexistent")
        sim180 = _LinearTurnSim(true_dps=125.0, max_direct_yaw=70.0, chain_scale=1.0)
        res180 = ebo_turn.run_turn(180.0, 5.0, 10, sim180.pulse, sim180, cfg, log=lambda m: None)
        self.assertTrue(res180["ok"], res180)
        self.assertEqual(res180["pulses"][0]["dur"], 0.95)
        self.assertEqual(len(res180["pulses"]), 2)
        self.assertAlmostEqual(sim180.heading, 180.0, delta=3.0)

        # Robot slightly slower than nominal (105 deg/s vs 125 deg/s): pulse #1 lands ~75.6 deg,
        # pulse #2 sends 1 short trim blip to hit 90 deg within tol=5 deg!
        sim_slow = _LinearTurnSim(true_dps=105.0, max_direct_yaw=100.0)
        res_slow = ebo_turn.run_turn(90.0, 5.0, 10, sim_slow.pulse, sim_slow, cfg, log=lambda m: None)
        self.assertTrue(res_slow["ok"], res_slow)
        self.assertEqual(len(res_slow["pulses"]), 2, res_slow)
        self.assertEqual(res_slow["pulses"][1]["kind"], "blip")
        self.assertLessEqual(abs(sim_slow.heading - 90.0), 5.0)

    def test_env_deg_per_s_override_and_tighter_settle_windows(self):
        with mock.patch.dict(os.environ, {"EBO_TURN_DEG_PER_S": "150"}):
            cfg = ebo_turn.load_config("/nonexistent")
        self.assertEqual(cfg["deg_per_s"], 150.0)
        self.assertEqual(ebo_turn.adaptive_pulse_duration(90.0, cfg["deg_per_s"], cfg), 0.6)
        self.assertEqual(ebo_turn.adaptive_pulse_duration(10.0, cfg["deg_per_s"], cfg), 0.15)
        self.assertEqual(ebo_turn.adaptive_pulse_duration(300.0, cfg["deg_per_s"], cfg), 0.95)
        # Tighter settle defaults cut multi-second waits while keeping distinct-frame rest check
        self.assertLessEqual(cfg["settle_min_s"], 0.4)
        self.assertLessEqual(cfg["stable_s"], 0.3)
        self.assertLessEqual(cfg["start_still_s"], 0.3)
        # Verify settle_pick accepts promptly once changed + 3 distinct still frames span >= 0.25 s
        frames = [
            (1.05, False, True),
            (1.15, True, False),
            (1.25, True, True),
            (1.38, True, True),
            (1.52, True, True),
        ]
        st, idx, info = ebo_turn.settle_pick(frames, 1.52, 0.5, 1.0, cfg)
        self.assertEqual(st, "ok")
        self.assertEqual(idx, 4)
        self.assertTrue(info["moved"])
        # And fresh settle_min_s does NOT force a 2.0 s wait
        sim = _LinearTurnSim(true_dps=150.0, max_direct_yaw=100.0, use_settle=True)
        res = ebo_turn.run_turn(90.0, 5.0, 5, sim.pulse, sim, cfg, log=lambda m: None)
        self.assertTrue(res["ok"])
        self.assertEqual(len(res["pulses"]), 1)
        self.assertLessEqual(sim.settle_cfgs[0]["settle_min_s"], 0.6)


class BlankWallFallbackTests(unittest.TestCase):
    def setUp(self):
        ebo_turn.RECENT_LAT.clear()

    def test_post_pulse_blank_wall_ncc_0993_low_texture_accounts_for_pulse1_and_no_double_turn(self):
        """Facing a blank white wall (ncc=0.993, measured_deg=0.0, std_luma=6.5, normal motor current):
        pulse #1 (0.72 s @ 125 deg/s = 90 deg) already rotated EBO -> returns ok=True,
        blank_wall_fallback=True, method='blank_wall_timed', turned_deg=90.0 without double-turning!"""
        calls = []

        def pulse(rx, secs):
            calls.append((rx, secs))
            return True, {"ok": True, "delta_current_a": 0.18}, 10.0 + secs

        class _BlankWallVision:
            def __init__(self):
                self.n = 0

            def still(self, after, max_wait, hold_s=0.0, hold_n=2):
                self.n += 1
                # Initial ref has no std_luma so post-pulse detection path is exercised
                return {"ok": True, "id": self.n, "t": 10.0 + self.n}

            def settle(self, before, t_start, t_end, cfg):
                self.n += 1
                return {"ok": True, "id": self.n, "t": t_end + 1.0, "moved": False, "std_luma": 6.5}

            def yaw(self, a, b):
                return {"ok": True, "deg": 0.0, "ncc": 0.993, "std_luma": 6.5}

            def chain(self, a, b, t0, t1):
                return {"ok": False}

        cfg = ebo_turn.load_config("/nonexistent")
        res = ebo_turn.run_turn(90.0, 5.0, 10, pulse, _BlankWallVision(), cfg, log=lambda m: None)
        self.assertTrue(res["ok"], res)
        self.assertTrue(res["blank_wall_fallback"])
        self.assertEqual(res["method"], "blank_wall_timed")
        self.assertTrue(res["uncertain"])
        self.assertEqual(res["reason"], "blank_wall_timed_fallback")
        self.assertFalse(res.get("stalled", False))
        self.assertAlmostEqual(res["turned_deg"], 90.0, delta=0.5)
        self.assertEqual(len(calls), 1, f"must not double-turn when pulse #1 already covered 90 deg: {calls}")

    def test_post_pulse_blank_wall_sends_calibrated_remaining_timed_turn_at_rx_085(self):
        """When pulse #1 only covered part of target (e.g. 0.30 s = 37.5 deg of 90 deg), blank-wall fallback
        sends remaining 52.5 deg at rx=+0.85 for 0.42 s -> turned_deg=90.0!"""
        calls = []

        def pulse(rx, secs):
            calls.append((rx, secs))
            return True, {"ok": True, "delta_current_a": 0.17}, 10.0 + secs

        class _Vision:
            def __init__(self):
                self.n = 0

            def still(self, after, max_wait, hold_s=0.0, hold_n=2):
                self.n += 1
                return {"ok": True, "id": self.n, "t": float(self.n)}

            def yaw(self, a, b):
                return {"ok": True, "deg": 0.0, "ncc": 0.993, "std_luma": 7.0}

            def chain(self, a, b, t0, t1):
                return {"ok": False}

        cfg = dict(ebo_turn.load_config("/nonexistent"), adaptive_pulse=False, settle_mode="still")
        res = ebo_turn.run_turn(90.0, 5.0, 10, pulse, _Vision(), cfg, log=lambda m: None)
        self.assertTrue(res["ok"], res)
        self.assertTrue(res["blank_wall_fallback"])
        self.assertEqual(res["method"], "blank_wall_timed")
        self.assertEqual(res["reason"], "blank_wall_timed_fallback")
        self.assertAlmostEqual(res["turned_deg"], 90.0, delta=0.5)
        self.assertEqual(len(calls), 2)
        self.assertEqual(calls[0], (1.0, 0.30))
        self.assertEqual(calls[1], (0.85, 0.42))

    def test_post_pulse_moved_true_with_zero_deg_triggers_blank_wall_fallback(self):
        calls = []

        def pulse(rx, secs):
            calls.append((rx, secs))
            return True, {"ok": True}, 10.0 + secs

        class _MovedZeroVision:
            def __init__(self):
                self.n = 0

            def still(self, after, max_wait, hold_s=0.0, hold_n=2):
                self.n += 1
                return {"ok": True, "id": self.n, "t": float(self.n)}

            def settle(self, before, t_start, t_end, cfg):
                self.n += 1
                return {"ok": True, "id": self.n, "t": t_end + 0.5, "moved": True}

            def yaw(self, a, b):
                return {"ok": True, "deg": 0.0, "ncc": 0.80}

            def chain(self, a, b, t0, t1):
                return {"ok": False}

        cfg = ebo_turn.load_config("/nonexistent")
        res = ebo_turn.run_turn(-60.0, 5.0, 10, pulse, _MovedZeroVision(), cfg, log=lambda m: None)
        self.assertTrue(res["ok"], res)
        self.assertTrue(res["blank_wall_fallback"])
        self.assertEqual(res["method"], "blank_wall_timed")
        self.assertAlmostEqual(res["turned_deg"], -60.0, delta=0.5)

    def test_pre_pulse_blank_wall_via_std_luma_and_depth_view_blocked(self):
        # 1) Pre-pulse std_luma < 14.0 -> immediate calibrated timed turn at rx=-0.85
        calls_luma = []
        v_luma = mock.Mock()
        v_luma.still.return_value = {"ok": True, "id": 1, "t": 1.0, "std_luma": 8.2}
        res_luma = ebo_turn.run_turn(
            -90.0, 5.0, 10,
            lambda rx, s: (calls_luma.append((rx, s)) or True, {"ok": True, "delta_current_a": 0.16}, 2.0),
            v_luma, ebo_turn.load_config("/nonexistent"), log=lambda m: None,
        )
        self.assertTrue(res_luma["ok"], res_luma)
        self.assertTrue(res_luma["blank_wall_fallback"])
        self.assertEqual(res_luma["method"], "blank_wall_timed")
        self.assertAlmostEqual(res_luma["turned_deg"], -90.0, delta=0.5)
        self.assertEqual(calls_luma, [(-0.85, 0.72)])
        v_luma.yaw.assert_not_called()

        # 2) Pre-pulse depth view_blocked with free_ahead_m=0.18 (<=0.25) -> immediate timed turn
        calls_depth = []
        v_depth = mock.Mock()
        v_depth.still.return_value = {"ok": True, "id": 1, "t": 1.0}
        res_depth = ebo_turn.run_turn(
            75.0, 5.0, 10,
            lambda rx, s: (calls_depth.append((rx, s)) or True, {"ok": True, "delta_current_a": 0.19}, 2.0),
            v_depth, ebo_turn.load_config("/nonexistent"), log=lambda m: None,
            depth=lambda: [[0.0, 0.18, "blocked"]],
            depth_meta=lambda: {"view_blocked": True, "free_ahead_m": 0.18, "free_ahead_kind": "blocked"},
        )
        self.assertTrue(res_depth["ok"], res_depth)
        self.assertTrue(res_depth["blank_wall_fallback"])
        self.assertEqual(res_depth["method"], "blank_wall_timed")
        self.assertAlmostEqual(res_depth["turned_deg"], 75.0, delta=0.5)
        self.assertEqual(calls_depth, [(0.85, 0.6)])


class RealJamElectricalStallTests(unittest.TestCase):
    def setUp(self):
        ebo_turn.RECENT_LAT.clear()

    def test_real_jam_high_delta_i_fails_closed_even_when_ncc_looks_like_blank_wall(self):
        """High electrical ΔI spike (+0.48 A >= 0.35 A) MUST fail closed (ok=False, stalled=True),
        NEVER falling back to blank_wall_timed!"""
        v = mock.Mock()
        v.still.return_value = {"ok": True, "id": 1, "t": 1.0}
        v.yaw.return_value = {"ok": True, "deg": 0.0, "ncc": 0.995, "std_luma": 5.0}

        # Case 1: pulse itself returned ok=False, stopped_by_stall=True
        res1 = ebo_turn.run_turn(
            90.0, 5.0, 10,
            lambda rx, s: (False, {"ok": False, "stopped_by_stall": True, "delta_current_a": 0.48,
                                   "reason": "electrical stall: ΔI +0.48 A >= 0.35 A"}, 2.0),
            v, ebo_turn.load_config("/nonexistent"), log=lambda m: None,
        )
        self.assertFalse(res1["ok"])
        self.assertTrue(res1.get("stalled"))
        self.assertFalse(res1.get("blank_wall_fallback", False))
        self.assertIn("electrical stall", res1["reason"])

        # Case 2: pulse returned ok=True but info carries high ΔI spike (+0.42 A >= 0.35 A)
        res2 = ebo_turn.run_turn(
            90.0, 5.0, 10,
            lambda rx, s: (True, {"ok": True, "delta_current_a": 0.42}, 2.0),
            v, ebo_turn.load_config("/nonexistent"), log=lambda m: None,
        )
        self.assertFalse(res2["ok"])
        self.assertTrue(res2.get("stalled"))
        self.assertFalse(res2.get("blank_wall_fallback", False))

        # Case 3: pre-pulse blank wall detected, fallback timed pulse hits real wheel jam -> fails closed!
        v_bw = mock.Mock()
        v_bw.still.return_value = {"ok": True, "id": 1, "t": 1.0, "std_luma": 6.0}
        res3 = ebo_turn.run_turn(
            90.0, 5.0, 10,
            lambda rx, s: (False, {"ok": False, "stopped_by_stall": True, "delta_current_a": 0.51,
                                   "reason": "electrical stall: ΔI +0.51 A >= 0.35 A"}, 2.0),
            v_bw, ebo_turn.load_config("/nonexistent"), log=lambda m: None,
        )
        self.assertFalse(res3["ok"])
        self.assertTrue(res3.get("stalled"))
        self.assertFalse(res3.get("blank_wall_fallback", False))

    def test_do_move_core_pure_turn_electrical_stall_aborts_while_free_spin_passes(self):
        fake_bridge = mock.Mock()
        fake_bridge.charge = 0
        fake_bridge.telemetry = {"battery": {"current": -0.50, "charge_status": 0}}
        fake_bridge.telemetry_updated = {"battery": time.time()}
        sent = []

        # 1) Jammed pure turn: ΔI = +0.46 A (>= 0.35 A) -> aborts immediately with stopped_by_stall=True
        def send_jam(ly=0.0, rx=0.0, lx=0.0, ry=0.0, buttons=0):
            sent.append((ly, rx))
            if rx != 0.0 and len(sent) >= 5:
                fake_bridge.telemetry["battery"]["current"] = -0.96
                fake_bridge.telemetry_updated["battery"] = time.time() + 0.30

        with mock.patch.object(S, "bridge", fake_bridge), \
             mock.patch.object(S, "guard", None), \
             mock.patch.object(S, "warmup_if_idle", return_value=0.0), \
             mock.patch.object(S, "send_motor", side_effect=send_jam), \
             mock.patch.object(S, "STALL_TURN_WARMUP_S", 0.01), \
             mock.patch.object(S, "MOTOR_FRAME_S", 0.002):
            r_jam = S._do_move_core(0.0, 1.0, 0.12)

        self.assertFalse(r_jam["ok"])
        self.assertTrue(r_jam.get("stopped_by_stall"))
        self.assertGreaterEqual(r_jam["delta_current_a"], 0.45)
        self.assertEqual(sent[-1], (0.0, 0.0))

        # 2) Free-spinning pure turn: ΔI = +0.18 A (< 0.35 A) -> succeeds and reports delta_current_a
        fake_bridge.telemetry["battery"]["current"] = -0.50
        fake_bridge.telemetry_updated["battery"] = time.time()

        def send_free(ly=0.0, rx=0.0, lx=0.0, ry=0.0, buttons=0):
            if rx != 0.0:
                fake_bridge.telemetry["battery"]["current"] = -0.68
                fake_bridge.telemetry_updated["battery"] = time.time() + 0.30

        with mock.patch.object(S, "bridge", fake_bridge), \
             mock.patch.object(S, "guard", None), \
             mock.patch.object(S, "warmup_if_idle", return_value=0.0), \
             mock.patch.object(S, "send_motor", side_effect=send_free), \
             mock.patch.object(S, "STALL_TURN_WARMUP_S", 0.01), \
             mock.patch.object(S, "MOTOR_FRAME_S", 0.002):
            r_ok = S._do_move_core(0.0, 1.0, 0.06)

        self.assertTrue(r_ok["ok"], r_ok)
        self.assertNotIn("stopped_by_stall", r_ok)
        self.assertAlmostEqual(r_ok["delta_current_a"], 0.18, delta=0.01)

    def test_textured_scene_jam_without_battery_telemetry_still_stalls_closed(self):
        """High-texture room (std_luma=45.0), moved=False, ncc=0.995, deg=0.0, no telemetry ->
        MUST NOT falsely trigger blank wall; fails closed after 2 lost full pulses."""
        class _JammedTexturedVision:
            def __init__(self):
                self.n = 0

            def still(self, after, max_wait, hold_s=0.0, hold_n=2):
                self.n += 1
                return {"ok": True, "id": self.n, "t": float(self.n), "std_luma": 45.0}

            def yaw(self, a, b):
                return {"ok": True, "deg": 0.0, "ncc": 0.995, "std_luma": 45.0}

            def chain(self, a, b, t0, t1):
                return {"ok": False}

        cfg = dict(ebo_turn.load_config("/nonexistent"), settle_mode="still")
        res = ebo_turn.run_turn(
            90.0, 5.0, 10, lambda rx, s: (True, {"ok": True}, 1.0), _JammedTexturedVision(), cfg, log=lambda m: None,
        )
        self.assertFalse(res["ok"])
        self.assertTrue(res.get("stalled"))
        self.assertFalse(res.get("blank_wall_fallback", False))


class ArenaTrackerAutoCalibTests(unittest.TestCase):
    def test_scale_clamping_min_samples_and_non_finite_rejection(self):
        # 1) < 3 turn samples -> uncalibrated (1.0), even if forward has 10 samples
        s_few = {
            "robots": {
                "ebo": {
                    "sample_count": 12,
                    "turn_scale": 1.25,
                    "dist_scale": 0.92,
                    "by_action": {
                        "turn": {"count": 2, "turn_scale": 1.25},
                        "forward": {"count": 10, "dist_scale": 0.92},
                    },
                }
            }
        }
        p_few = S.parse_arena_calib_summary(s_few)
        self.assertFalse(p_few["turn_calibrated"])
        self.assertEqual(p_few["turn_scale"], 1.0)
        self.assertTrue(p_few["dist_calibrated"])
        self.assertAlmostEqual(p_few["dist_scale"], 0.92, places=4)

        # 2) Extreme high & low scales strictly clamped to [0.75, 1.35]
        s_hi = {"robots": {"ebo": {"by_action": {
            "turn": {"count": 5, "turn_scale": 2.40},
            "forward": {"count": 4, "dist_scale": 3.10},
        }}}}
        p_hi = S.parse_arena_calib_summary(s_hi)
        self.assertTrue(p_hi["turn_calibrated"])
        self.assertEqual(p_hi["turn_scale"], 1.35)
        self.assertTrue(p_hi["dist_calibrated"])
        self.assertEqual(p_hi["dist_scale"], 1.35)

        s_lo = {"robots": {"ebo": {"by_action": {
            "turn": {"count": 3, "turn_scale": 0.40},
            "forward": {"count": 3, "dist_scale": 0.50},
        }}}}
        p_lo = S.parse_arena_calib_summary(s_lo)
        self.assertTrue(p_lo["turn_calibrated"])
        self.assertEqual(p_lo["turn_scale"], 0.75)
        self.assertTrue(p_lo["dist_calibrated"])
        self.assertEqual(p_lo["dist_scale"], 0.75)

        # 3) Non-finite / zero / negative / bool / None safely rejected
        for bad in (float("nan"), float("inf"), float("-inf"), 0.0, -1.2, None, True):
            s_bad = {"robots": {"ebo": {"by_action": {"turn": {"count": 6, "turn_scale": bad}}}}}
            p_bad = S.parse_arena_calib_summary(s_bad)
            self.assertFalse(p_bad["turn_calibrated"], bad)
            self.assertEqual(p_bad["turn_scale"], 1.0, bad)

    def test_caching_60s_and_offline_graceful_zero_error_backoff(self):
        now = {"t": 1000.0}
        calls = {"n": 0}
        payload = {"robots": {"ebo": {"by_action": {"turn": {"count": 4, "turn_scale": 1.20}}}}}

        class _Resp(io.BytesIO):
            def __enter__(self):
                return self

            def __exit__(self, *args):
                return False

        def fake_open(req, timeout=0.2):
            calls["n"] += 1
            if calls["n"] == 1:
                return _Resp(json.dumps(payload).encode())
            if calls["n"] == 2:
                payload2 = {"robots": {"ebo": {"by_action": {"turn": {"count": 6, "turn_scale": 0.88}}}}}
                return _Resp(json.dumps(payload2).encode())
            raise OSError("connection refused")

        cli = S.ArenaCalibClient(
            url="http://127.0.0.1:18042", timeout_s=0.20, cache_s=60.0,
            clock=lambda: now["t"], opener=mock.Mock(open=mock.Mock(side_effect=fake_open)),
        )
        eff1, meta1 = cli.effective_deg_per_s(125.0)
        self.assertEqual(eff1, 150.0)
        self.assertTrue(meta1["turn_calibrated"])
        self.assertEqual(calls["n"], 1)

        # Within 60 s cache window -> zero additional HTTP fetches!
        now["t"] += 30.0
        eff1b, _ = cli.effective_deg_per_s(125.0)
        self.assertEqual(eff1b, 150.0)
        self.assertEqual(calls["n"], 1)

        # After 60 s -> refreshes cleanly
        now["t"] += 31.0
        eff2, _ = cli.effective_deg_per_s(125.0)
        self.assertEqual(eff2, 110.0)
        self.assertEqual(calls["n"], 2)

        # Offline client: fails once, backs off 60 s -> < 1 ms overhead and zero errors!
        off_calls = {"n": 0}

        def fail_open(req, timeout=0.2):
            off_calls["n"] += 1
            raise OSError("connection refused")

        off_cli = S.ArenaCalibClient(
            url="http://127.0.0.1:18043", timeout_s=0.20, cache_s=60.0,
            clock=lambda: now["t"], opener=mock.Mock(open=mock.Mock(side_effect=fail_open)),
        )
        eff_off, meta_off = off_cli.effective_deg_per_s(125.0)
        self.assertEqual(eff_off, 125.0)
        self.assertFalse(meta_off["online"])
        self.assertFalse(meta_off["turn_calibrated"])
        self.assertEqual(off_calls["n"], 1)

        t0 = time.perf_counter()
        for _ in range(20):
            e_loop, _ = off_cli.effective_deg_per_s(125.0)
            self.assertEqual(e_loop, 125.0)
            self.assertIsNone(off_cli.start_calib("turn", cmd_deg=-90.0))
            self.assertFalse(off_cli.finish_calib("tok123", async_send=False))
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        self.assertEqual(off_calls["n"], 1, "must not hit socket again during 60 s offline backoff")
        self.assertLess(elapsed_ms, 10.0, f"20 offline calls should be < 1 ms each, took {elapsed_ms:.2f} ms")

    def test_end_to_end_local_arena_tracker_info_and_turn_move_calib_loop(self):
        from fastapi.testclient import TestClient

        recorded = {"starts": [], "finishes": []}
        finish_ev = threading.Event()
        summary_data = {
            "total_samples": 10,
            "robots": {
                "ebo": {
                    "sample_count": 10,
                    "dist_scale": 0.94,
                    "turn_scale": 1.16,
                    "by_action": {
                        "turn": {"count": 5, "turn_scale": 1.16, "dist_scale": None},
                        "forward": {"count": 5, "dist_scale": 0.94, "turn_scale": None},
                    },
                }
            },
        }

        class _Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt, *args):
                pass

            def do_GET(self):
                if self.path.startswith("/calib/summary"):
                    raw = json.dumps(summary_data).encode()
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Length", str(len(raw)))
                    self.end_headers()
                    self.wfile.write(raw)
                    return
                self.send_response(404)
                self.end_headers()

            def do_POST(self):
                n = int(self.headers.get("Content-Length") or 0)
                body = json.loads(self.rfile.read(n).decode()) if n else {}
                if self.path == "/calib/start":
                    recorded["starts"].append(body)
                    raw = json.dumps({"ok": True, "token": f"tok-{len(recorded['starts'])}"}).encode()
                elif self.path == "/calib/finish":
                    recorded["finishes"].append(body)
                    finish_ev.set()
                    raw = json.dumps({"ok": True}).encode()
                else:
                    self.send_response(404)
                    self.end_headers()
                    return
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)

        srv = ThreadingHTTPServer(("127.0.0.1", 0), _Handler)
        port = srv.server_address[1]
        t_srv = threading.Thread(target=srv.serve_forever, daemon=True)
        t_srv.start()
        self.addCleanup(lambda: (srv.shutdown(), srv.server_close()))

        b = _make_fake_bridge()
        cli = S.ArenaCalibClient(url=f"http://127.0.0.1:{port}", timeout_s=0.5, cache_s=60.0)
        sim = _LinearTurnSim(true_dps=145.0, max_direct_yaw=100.0)

        with mock.patch.object(S, "bridge", b), \
             mock.patch.object(S, "guard", None), \
             mock.patch.object(S, "dockwatch", None), \
             mock.patch.object(S, "WEB_USER", None), \
             mock.patch.object(S, "arena_calib", cli), \
             mock.patch.object(S, "turn_vision", return_value=sim), \
             mock.patch.object(S, "_turn_pulse", side_effect=sim.pulse), \
             mock.patch.object(S, "do_move", return_value={"ok": True, "moved_s": 0.5}):
            client = TestClient(S.app)

            # 1) GET /info exposes calibrated turn_scale, dist_scale, eff_deg_per_s
            r_info = client.get("/info").json()
            self.assertIn("calib", r_info)
            self.assertTrue(r_info["calib"]["online"])
            self.assertAlmostEqual(r_info["calib"]["turn_scale"], 1.16, places=4)
            self.assertAlmostEqual(r_info["calib"]["dist_scale"], 0.94, places=4)
            self.assertAlmostEqual(r_info["calib"]["eff_deg_per_s"], 145.0, places=2)

            # 2) POST /turn uses eff_deg_per_s=145.0 -> 90/145 = 0.621 s, lands in 1 pulse, records start+finish
            finish_ev.clear()
            r_turn = client.post("/turn", json={"deg": 90.0, "tol": 5.0}).json()
            self.assertTrue(r_turn["ok"], r_turn)
            self.assertEqual(len(r_turn["pulses"]), 1)
            self.assertAlmostEqual(r_turn["pulses"][0]["dur"], round(90.0 / 145.0, 3), places=3)
            self.assertTrue(finish_ev.wait(2.0), "expected async POST /calib/finish after clean /turn")
            self.assertEqual(recorded["starts"][0]["action"], "turn")
            self.assertEqual(recorded["starts"][0]["cmd_deg"], -90.0)  # CW -> CCW sign conversion
            self.assertEqual(recorded["finishes"][0]["token"], "tok-1")

            # 3) Clean forward POST /move records start+finish
            finish_ev.clear()
            r_move = client.post("/move", json={"ly": 0.6, "rx": 0.0, "duration": 0.5}).json()
            self.assertTrue(r_move["ok"], r_move)
            self.assertTrue(finish_ev.wait(2.0), "expected async POST /calib/finish after clean /move")
            self.assertEqual(recorded["starts"][1]["action"], "forward")
            self.assertGreater(recorded["starts"][1]["cmd_dist_m"], 0.04)
            self.assertEqual(recorded["finishes"][1]["token"], "tok-2")


def _make_fake_bridge(charge: int = 0):
    b = S.Bridge.__new__(S.Bridge)
    b.connected = True
    b.paused = False
    b.charge = charge
    b.battery = 85
    b.frame_count = 10
    b.last_frame = time.time()
    b.codec_name = "hevc"
    b.video_enabled = True
    b.video_quality = "auto"
    b.audio_enabled = True
    b.audio_codec = None
    b.audio_flags = None
    b.audio_count = 0
    b.last_audio = 0.0
    b.parameters = {}
    b.telemetry = {"battery": {"current": -0.45, "charge_status": charge}}
    b.telemetry_updated = {"battery": time.time()}
    b._idle_power_save = False
    b._video_leases = {}
    b._video_lease_lock = threading.Lock()
    b._video_last_use = time.monotonic()
    b.video_ready = lambda: True
    b.set_video = lambda en, timeout=12.0: True
    return b


class TurnEndpointSafetyAndLeaseTests(unittest.TestCase):
    def setUp(self):
        ebo_turn.RECENT_LAT.clear()

    def test_zero_leaked_turn_video_leases_on_normal_blank_wall_and_error_paths(self):
        from fastapi.testclient import TestClient

        b = _make_fake_bridge(charge=0)
        off_cli = S.ArenaCalibClient(url="")
        seen_leases = []

        # 1) Normal turn
        sim = _LinearTurnSim(true_dps=125.0, max_direct_yaw=100.0)
        orig_pulse = sim.pulse

        def tracking_pulse(rx, secs):
            seen_leases.append("turn" in b._video_leases)
            return orig_pulse(rx, secs)

        with mock.patch.object(S, "bridge", b), \
             mock.patch.object(S, "guard", None), \
             mock.patch.object(S, "dockwatch", None), \
             mock.patch.object(S, "WEB_USER", None), \
             mock.patch.object(S, "arena_calib", off_cli), \
             mock.patch.object(S, "turn_vision", return_value=sim), \
             mock.patch.object(S, "_turn_pulse", side_effect=tracking_pulse):
            client = TestClient(S.app)
            r_ok = client.post("/turn", json={"deg": 60.0}).json()
            self.assertTrue(r_ok["ok"], r_ok)
            self.assertEqual(seen_leases, [True])
            self.assertNotIn("turn", b._video_leases)
            self.assertFalse(S._turn_lock.locked())

        # 2) Blank-wall turn via non-holding depth (hold=False) -> ok=True, zero leaked leases
        dw = mock.Mock()
        dw.take_notice.return_value = None
        dw.fetch.return_value = {
            "frame_t": time.time(),
            "free_ahead_m": 0.16,
            "free_ahead_kind": "blocked",
            "view_blocked": True,
            "sectors": [[0.0, 0.16, "blocked"]],
        }
        v_bw = mock.Mock()
        v_bw.still.return_value = {"ok": True, "id": 1, "t": 1.0}
        bw_calls = []

        with mock.patch.object(S, "bridge", b), \
             mock.patch.object(S, "guard", None), \
             mock.patch.object(S, "dockwatch", dw), \
             mock.patch.object(S, "WEB_USER", None), \
             mock.patch.object(S, "arena_calib", off_cli), \
             mock.patch.object(S, "turn_vision", return_value=v_bw), \
             mock.patch.object(S, "_turn_pulse", side_effect=lambda rx, s: (bw_calls.append((rx, s)) or True, {"ok": True}, 2.0)):
            client = TestClient(S.app)
            r_bw = client.post("/turn", json={"deg": 90.0}).json()
            self.assertTrue(r_bw["ok"], r_bw)
            self.assertTrue(r_bw.get("blank_wall_fallback"))
            self.assertEqual(r_bw.get("method"), "blank_wall_timed")
            self.assertEqual(bw_calls, [(0.85, 0.72)])
            dw.fetch.assert_called_once_with(hold=False)
            self.assertNotIn("turn", b._video_leases)
            self.assertFalse(S._turn_lock.locked())

        # 3) Vision TurnError path -> zero leaked leases + lock released
        with mock.patch.object(S, "bridge", b), \
             mock.patch.object(S, "guard", None), \
             mock.patch.object(S, "dockwatch", None), \
             mock.patch.object(S, "WEB_USER", None), \
             mock.patch.object(S, "arena_calib", off_cli), \
             mock.patch.object(S, "send_motor", lambda **kw: None), \
             mock.patch.object(S, "turn_vision", return_value=mock.Mock()), \
             mock.patch.object(ebo_turn, "run_turn", side_effect=ebo_turn.TurnError("helper crashed")):
            client = TestClient(S.app)
            r_err = client.post("/turn", json={"deg": 45.0}).json()
            self.assertFalse(r_err["ok"])
            self.assertIn("helper crashed", r_err["reason"])
            self.assertNotIn("turn", b._video_leases)
            self.assertFalse(S._turn_lock.locked())

        # 4) Video not ready path -> zero leaked leases + lock released
        b_no_vid = _make_fake_bridge(charge=0)
        b_no_vid.video_ready = lambda: False
        b_no_vid.set_video = lambda en, timeout=12.0: False
        with mock.patch.object(S, "bridge", b_no_vid), \
             mock.patch.object(S, "guard", None), \
             mock.patch.object(S, "dockwatch", None), \
             mock.patch.object(S, "WEB_USER", None), \
             mock.patch.object(S, "arena_calib", off_cli), \
             mock.patch.object(S.time, "sleep", lambda _s: None):
            client = TestClient(S.app)
            r_nv = client.post("/turn", json={"deg": 45.0}).json()
            self.assertFalse(r_nv["ok"])
            self.assertNotIn("turn", b_no_vid._video_leases)
            self.assertFalse(S._turn_lock.locked())

    def test_dock_refusal_and_servo_lock_mutual_exclusion_preserved(self):
        from fastapi.testclient import TestClient

        off_cli = S.ArenaCalibClient(url="")
        # 1) Docked (charge == 1) -> refused before touching video leases
        b_docked = _make_fake_bridge(charge=1)
        with mock.patch.object(S, "bridge", b_docked), \
             mock.patch.object(S, "guard", None), \
             mock.patch.object(S, "dockwatch", None), \
             mock.patch.object(S, "WEB_USER", None), \
             mock.patch.object(S, "arena_calib", off_cli):
            client = TestClient(S.app)
            r_doc = client.post("/turn", json={"deg": 90.0}).json()
            self.assertFalse(r_doc["ok"])
            self.assertTrue(r_doc.get("dock_guard"))
            self.assertNotIn("turn", b_docked._video_leases)

        # 2) Active _servo_lock -> /turn returns busy without leaking leases or deadlocking
        b_free = _make_fake_bridge(charge=0)
        with mock.patch.object(S, "bridge", b_free), \
             mock.patch.object(S, "guard", None), \
             mock.patch.object(S, "dockwatch", None), \
             mock.patch.object(S, "WEB_USER", None), \
             mock.patch.object(S, "arena_calib", off_cli):
            client = TestClient(S.app)
            with S._servo_lock:
                r_busy = client.post("/turn", json={"deg": 90.0}).json()
                self.assertFalse(r_busy["ok"])
                self.assertIn("servo_approach", r_busy["reason"])
            self.assertNotIn("turn", b_free._video_leases)
            self.assertFalse(S._turn_lock.locked())


class StandaloneLocalCalibAndZeroTrackerDefaultTests(unittest.TestCase):
    def test_default_client_is_off_and_makes_zero_network_calls(self):
        """Production default MUST have ARENA_TRACKER_URL_DEFAULT == '' and make ZERO HTTP calls."""
        self.assertEqual(S.ARENA_TRACKER_URL_DEFAULT, "")
        net_calls = {"n": 0}

        def boom_open(req, timeout=0.2):
            net_calls["n"] += 1
            raise AssertionError(f"Default ArenaCalibClient MUST NOT hit network: {req.full_url}")

        with tempfile.TemporaryDirectory(prefix="ebo-local-calib-") as td:
            calib_path = os.path.join(td, "ebo_local_calib.json")
            env_clean = {k: v for k, v in os.environ.items()
                         if k not in ("EBO_ARENA_TRACKER_URL", "EBO_TURN_SCALE", "EBO_DIST_SCALE", "EBO_CALIB_FILE")}
            env_clean["EBO_CALIB_FILE"] = calib_path
            with mock.patch.dict(os.environ, env_clean, clear=True):
                cli = S.ArenaCalibClient(opener=mock.Mock(open=mock.Mock(side_effect=boom_open)))
                self.assertEqual(cli.url, "")
                self.assertFalse(cli.info()["enabled"])
                self.assertFalse(cli.info()["tracker_enabled"])
                self.assertFalse(cli.info()["online"])
                self.assertEqual(cli.info()["turn_source"], "default")
                self.assertEqual(cli.info()["turn_scale"], 1.0)
                self.assertEqual(cli.info()["dist_scale"], 1.0)
                eff, meta = cli.effective_deg_per_s(125.0)
                self.assertEqual(eff, 125.0)
                self.assertFalse(meta["turn_calibrated"])
                self.assertIsNone(cli.get_summary(force=True))
                self.assertIsNone(cli.start_calib("turn", cmd_deg=-90.0))
                self.assertFalse(cli.finish_calib("tok-never", async_send=False))
                self.assertEqual(net_calls["n"], 0, "Default client must make ZERO network requests!")

    def test_local_persisted_calib_endpoint_clamping_reload_and_env_override(self):
        from fastapi.testclient import TestClient

        net_calls = {"n": 0}

        def boom_open(req, timeout=0.2):
            net_calls["n"] += 1
            raise AssertionError(f"Standalone local calib MUST NOT hit network: {req.full_url}")

        with tempfile.TemporaryDirectory(prefix="ebo-local-calib-http-") as td:
            calib_path = os.path.join(td, "state", "ebo_local_calib.json")
            env_clean = {k: v for k, v in os.environ.items()
                         if k not in ("EBO_ARENA_TRACKER_URL", "EBO_TURN_SCALE", "EBO_DIST_SCALE", "EBO_CALIB_FILE")}
            env_clean["EBO_CALIB_FILE"] = calib_path

            with mock.patch.dict(os.environ, env_clean, clear=True):
                cli = S.ArenaCalibClient(local_calib_file=calib_path,
                                         opener=mock.Mock(open=mock.Mock(side_effect=boom_open)))
                b = _make_fake_bridge(charge=0)
                sim = _LinearTurnSim(true_dps=140.0, max_direct_yaw=100.0)

                with mock.patch.object(S, "bridge", b), \
                     mock.patch.object(S, "guard", None), \
                     mock.patch.object(S, "dockwatch", None), \
                     mock.patch.object(S, "WEB_USER", None), \
                     mock.patch.object(S, "arena_calib", cli), \
                     mock.patch.object(S, "turn_vision", return_value=sim), \
                     mock.patch.object(S, "_turn_pulse", side_effect=sim.pulse):
                    client = TestClient(S.app)

                    # 1) POST /calib/local persists turn_scale & dist_scale to disk
                    r_set = client.post("/calib/local", json={"turn_scale": 1.12, "dist_scale": 0.96})
                    self.assertEqual(r_set.status_code, 200, r_set.text)
                    c1 = r_set.json()["calib"]
                    self.assertTrue(c1["turn_calibrated"])
                    self.assertTrue(c1["dist_calibrated"])
                    self.assertAlmostEqual(c1["turn_scale"], 1.12, places=4)
                    self.assertAlmostEqual(c1["dist_scale"], 0.96, places=4)
                    self.assertEqual(c1["turn_source"], "local_file")
                    self.assertEqual(c1["dist_source"], "local_file")
                    self.assertAlmostEqual(c1["eff_deg_per_s"], 140.0, places=2)
                    self.assertTrue(os.path.isfile(calib_path))

                    # 2) POST /turn immediately uses persisted local eff_deg_per_s=140.0 with ZERO external camera calls!
                    r_turn = client.post("/turn", json={"deg": 70.0, "tol": 5.0}).json()
                    self.assertTrue(r_turn["ok"], r_turn)
                    self.assertEqual(len(r_turn["pulses"]), 1)
                    self.assertAlmostEqual(r_turn["pulses"][0]["dur"], round(70.0 / 140.0, 3), places=3)

                    # 3) Clamping strictly enforced to [0.75, 1.35] & partial update preserves other field
                    r_hi = client.post("/calib/local", json={"turn_scale": 3.5}).json()["calib"]
                    self.assertEqual(r_hi["turn_scale"], 1.35)
                    self.assertAlmostEqual(r_hi["dist_scale"], 0.96, places=4)

                    r_lo = client.post("/calib/local", json={"dist_scale": 0.25}).json()["calib"]
                    self.assertEqual(r_lo["turn_scale"], 1.35)
                    self.assertEqual(r_lo["dist_scale"], 0.75)

                    # 4) Invalid / empty payloads rejected cleanly with HTTP 400
                    self.assertEqual(client.post("/calib/local", json={}).status_code, 400)
                    self.assertEqual(client.post("/calib/local", json={"turn_scale": -0.5}).status_code, 400)
                    self.assertEqual(client.post("/calib/local", json={"dist_scale": 0.0}).status_code, 400)

                    # 5) Simulate bridge restart in an apartment -> fresh ArenaCalibClient reloads persisted file!
                    cli_restarted = S.ArenaCalibClient(
                        local_calib_file=calib_path,
                        opener=mock.Mock(open=mock.Mock(side_effect=boom_open)),
                    )
                    info_r = cli_restarted.info()
                    self.assertEqual(info_r["turn_scale"], 1.35)
                    self.assertEqual(info_r["dist_scale"], 0.75)
                    self.assertEqual(info_r["turn_source"], "local_file")
                    self.assertFalse(info_r["enabled"])

                    # 6) Env overrides EBO_TURN_SCALE / EBO_DIST_SCALE take precedence over local file (also clamped)
                    with mock.patch.dict(os.environ, {"EBO_TURN_SCALE": "1.08", "EBO_DIST_SCALE": "0.50"}):
                        info_env = cli_restarted.info()
                        self.assertAlmostEqual(info_env["turn_scale"], 1.08, places=4)
                        self.assertEqual(info_env["turn_source"], "env")
                        self.assertEqual(info_env["dist_scale"], 0.75)
                        self.assertEqual(info_env["dist_source"], "env")

                    self.assertEqual(net_calls["n"], 0, "Zero external tracker calls allowed in standalone mode!")


class StripNccLateSignGuardTest(unittest.TestCase):
    def test_strip_ncc_late_rejects_opposite_sign_false_match(self):
        """2026-12-09 regression: opposite-sign strip_ncc_late (+72.6 deg on a left turn) must be
        discarded as a false repeating-wall match and fall back to nominal instead of aborting."""
        class FakeVision:
            def __init__(self):
                self.yaw_calls = 0
                self.still_calls = 0
            def still(self, *a, **kw):
                self.still_calls += 1
                return {"ok": True, "id": self.still_calls, "t": time.monotonic(), "std_luma": 25.0}
            def settle(self, *a, **kw):
                return {"ok": True, "id": 2, "t": time.monotonic(), "moved": True, "latency_s": 0.1, "settle_s": 0.2}
            def yaw(self, a, b):
                self.yaw_calls += 1
                if self.yaw_calls == 1:
                    return {"ok": False, "ncc": 0.12}   # initial strip_ncc misses
                return {"ok": True, "deg": +72.6, "ncc": 0.72}  # spurious opposite-sign late match on left turn!
            def chain(self, *a, **kw):
                return {"ok": False}

        cfg = {**ebo_turn.load_config("/nonexistent"), "deg_per_s": 170.0, "max_pulses": 1,
               "settle_wait_s": 0.1, "start_wait_s": 0.1, "start_still_s": 0.05}
        res = ebo_turn.run_turn(-90.0, 12.0, 1, lambda rx, d: (True, {"ok": True}, time.monotonic()),
                                FakeVision(), cfg, log=lambda m: None)
        self.assertTrue(res["ok"], res)
        self.assertEqual(res["pulses"][0]["method"], "nominal", res["pulses"])
        self.assertLess(res["turned_deg"], -60.0, res)

    def test_strip_ncc_primary_rejects_opposite_sign_wall_alias(self):
        """2026-12-28 regression: opposite-sign primary strip_ncc (-74.5 deg on a +120 deg right turn)
        must recover via vision.chain() when available, or fall back to calibrated nominal on >=55 deg
        wall aliases when chain fails, instead of aborting with 'pulse turned the wrong way'."""
        class FakeVision:
            def __init__(self, chain_res):
                self.chain_res = chain_res
                self.still_calls = 0
            def still(self, *a, **kw):
                self.still_calls += 1
                return {"ok": True, "id": self.still_calls, "t": time.monotonic(), "std_luma": 25.0}
            def settle(self, *a, **kw):
                return {"ok": True, "id": 2, "t": time.monotonic(), "moved": True, "latency_s": 0.1, "settle_s": 0.2}
            def yaw(self, a, b):
                return {"ok": True, "deg": -74.5, "ncc": 0.68}
            def chain(self, *a, **kw):
                return dict(self.chain_res)

        cfg = {**ebo_turn.load_config("/nonexistent"), "deg_per_s": 125.0, "max_pulses": 1,
               "settle_wait_s": 0.1, "start_wait_s": 0.1, "start_still_s": 0.05}
        # Case 1: chain tracks the real +82 deg right turn -> chain_anti_alias
        res1 = ebo_turn.run_turn(+120.0, 45.0, 1, lambda rx, d: (True, {"ok": True}, time.monotonic()),
                                 FakeVision({"ok": True, "deg": +82.0}), cfg, log=lambda m: None)
        self.assertTrue(res1["ok"], res1)
        self.assertEqual(res1["pulses"][0]["method"], "chain_anti_alias", res1["pulses"])
        self.assertAlmostEqual(res1["turned_deg"], 82.0, delta=1.0)

        # Case 2: chain fails on blank wall -> nominal_anti_alias (never trusts -74.5 deg!)
        res2 = ebo_turn.run_turn(+120.0, 45.0, 1, lambda rx, d: (True, {"ok": True}, time.monotonic()),
                                 FakeVision({"ok": False}), cfg, log=lambda m: None)
        self.assertTrue(res2["ok"], res2)
        self.assertEqual(res2["pulses"][0]["method"], "nominal_anti_alias", res2["pulses"])
        self.assertGreater(res2["turned_deg"], 80.0, res2)


if __name__ == "__main__":
    unittest.main()
