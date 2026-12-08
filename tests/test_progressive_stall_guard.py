"""Unit tests for progressive speed-based stop_free_m, ΔI(ly) electrical stall guard,
EBO SE power-saving fixes, DockWatch stuck/final_approach guards, and VisionClient reaping."""
import atexit
import io
import json
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import types
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).parents[1] / "app"))
_EBO_LOG_TMPDIR = None
if "EBO_LOG_DIR" not in os.environ:
    _EBO_LOG_TMPDIR = tempfile.mkdtemp(prefix="ebolog-test-")
    os.environ["EBO_LOG_DIR"] = _EBO_LOG_TMPDIR
import ebo_server as S  # noqa: E402
import ebo_turn  # noqa: E402

if _EBO_LOG_TMPDIR is not None:
    def _cleanup_ebo_log_dir(d=_EBO_LOG_TMPDIR):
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
    atexit.register(_cleanup_ebo_log_dir)


def _make_power_bridge(tmp_dir: str):
    b = S.Bridge.__new__(S.Bridge)
    b.connected = True
    b.paused = False
    b.video_enabled = True
    b.audio_enabled = True
    b.parameters = {"video-night_vision": 0.0, "display-enable": 1.0}
    b._idle_power_save = False
    b._saved_night_vision = None
    b._saved_eyes = None
    b._saved_audio_enabled = None
    b._initial_refresh_started = True
    b._video_leases = {}
    b._video_lease_lock = threading.Lock()
    b._video_last_use = time.monotonic()
    b._state_condition = threading.Condition()
    b._speaker_state_lock = threading.Lock()
    b._speaker_ready = threading.Event()
    b._speaker_lost = threading.Event()
    b._speaker_error = None
    b.proc = mock.Mock()
    b.proc.poll.return_value = None
    b.sent_rdt = []
    b.sent_ioctl = []
    b.send_rdt = lambda data: b.sent_rdt.append(data)
    b.send_ioctl = lambda io_type, data=b"": b.sent_ioctl.append((io_type, data))
    b._ps_state_path = lambda: os.path.join(tmp_dir, "power_save_saved.json")
    return b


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


class PowerSavingsTests(unittest.TestCase):
    def test_dockwatch_fetch_hold_false_appends_query_param(self):
        seen_urls = []

        class _Resp(io.BytesIO):
            def __enter__(self):
                return self

            def __exit__(self, *args):
                return False

        def fake_open(req, timeout=0.5):
            seen_urls.append(req.full_url)
            return _Resp(json.dumps({"reading": {"frame_t": time.time(), "sectors": [[0, 1.0, "obstacle"]]}}).encode())

        dw = S.DockWatch("http://127.0.0.1:8040/depth/live", None, None)
        dw.op = mock.Mock(open=mock.Mock(side_effect=fake_open))

        dw.fetch()
        dw.fetch(hold=False)
        dw2 = S.DockWatch("http://127.0.0.1:8040/depth/live?camera=ebo_se", None, None)
        dw2.op = mock.Mock(open=mock.Mock(side_effect=fake_open))
        dw2.fetch(hold=False)

        self.assertEqual(seen_urls[0], "http://127.0.0.1:8040/depth/live")
        self.assertEqual(seen_urls[1], "http://127.0.0.1:8040/depth/live?hold=0")
        self.assertEqual(seen_urls[2], "http://127.0.0.1:8040/depth/live?camera=ebo_se&hold=0")

    def test_turn_depth_uses_hold_false_and_returns_none_immediately_when_idle(self):
        dw = mock.Mock()
        dw.fetch.return_value = None
        t0 = time.monotonic()
        with mock.patch.object(S, "dockwatch", dw):
            res = S._turn_depth()
        elapsed = time.monotonic() - t0
        self.assertIsNone(res)
        dw.fetch.assert_called_once_with(hold=False)
        self.assertLess(elapsed, 0.25)

        # Warm reading is returned with safety_scale undone
        dw.fetch.reset_mock()
        dw.fetch.return_value = {
            "frame_t": time.time(),
            "safety_scale": 0.5,
            "sectors": [[-15, 0.5, "obstacle"], [0, 1.0, "clear"]],
        }
        with mock.patch.object(S, "dockwatch", dw):
            res2 = S._turn_depth()
        dw.fetch.assert_called_once_with(hold=False)
        self.assertEqual(res2, [[-15.0, 1.0, "obstacle"], [0.0, 2.0, "clear"]])

    def test_audio_endpoints_and_info_tracking(self):
        from fastapi.testclient import TestClient

        with tempfile.TemporaryDirectory() as tmp:
            b = _make_power_bridge(tmp)
            b.frame_count = 0
            b.last_frame = 0.0
            b.codec_name = None
            b.video_quality = None
            b.audio_codec = None
            b.audio_flags = None
            b.audio_count = 0
            b.last_audio = 0.0
            b.battery = 80
            b.charge = 1
            b.telemetry = {}
            b.video_ready = lambda: False

            with mock.patch.object(S, "bridge", b), \
                 mock.patch.object(S, "dockwatch", None), \
                 mock.patch.object(S, "WEB_USER", None):
                client = TestClient(S.app)
                r_stop = client.post("/audio/stop")
                self.assertEqual(r_stop.status_code, 200)
                self.assertEqual(r_stop.json()["audio_enabled"], False)
                self.assertEqual(b.sent_ioctl[-1], (0x0301, bytes(8)))

                r_info1 = client.get("/info")
                self.assertEqual(r_info1.status_code, 200)
                self.assertIs(r_info1.json()["audio_enabled"], False)

                r_start = client.post("/audio/start")
                self.assertEqual(r_start.status_code, 200)
                self.assertEqual(r_start.json()["audio_enabled"], True)
                self.assertEqual(b.sent_ioctl[-1], (0x0300, bytes(8)))

                r_info2 = client.get("/info")
                self.assertEqual(r_info2.status_code, 200)
                self.assertIs(r_info2.json()["audio_enabled"], True)

                r_bad = client.post("/audio/invalid")
                self.assertEqual(r_bad.status_code, 400)

    def test_idle_audio_off_opt_in_power_save(self):
        with tempfile.TemporaryDirectory() as tmp:
            # Default EBO_IDLE_AUDIO_OFF=0 leaves audio completely untouched
            b0 = _make_power_bridge(tmp)
            with mock.patch.dict(os.environ, {"EBO_IDLE_AUDIO_OFF": "0"}):
                b0._enter_video_power_save()
                self.assertTrue(b0.audio_enabled)
                self.assertEqual(b0.sent_ioctl, [])
                b0._exit_video_power_save()
                self.assertTrue(b0.audio_enabled)
                self.assertEqual(b0.sent_ioctl, [])

            # Opt-in EBO_IDLE_AUDIO_OFF=1 sends 0x0301 on enter and 0x0300 on exit
            b1 = _make_power_bridge(tmp)
            with mock.patch.dict(os.environ, {"EBO_IDLE_AUDIO_OFF": "1"}):
                b1._enter_video_power_save()
                self.assertFalse(b1.audio_enabled)
                self.assertEqual(b1.sent_ioctl, [(0x0301, bytes(8))])
                b1._exit_video_power_save()
                self.assertTrue(b1.audio_enabled)
                self.assertEqual(b1.sent_ioctl, [(0x0301, bytes(8)), (0x0300, bytes(8))])

    def test_log_stderr_reconnect_while_idle_reapplies_power_save_and_tracks_disconnect(self):
        with tempfile.TemporaryDirectory() as tmp:
            b = _make_power_bridge(tmp)
            b.video_enabled = False
            b._idle_power_save = True
            b._saved_night_vision = 0.0
            b._saved_eyes = 1.0
            # Cached parameters already look like power-save values before disconnect/reboot
            b.parameters = {"video-night_vision": 1.0, "display-enable": 0.0}

            # First verify session lost / IOTC connect clears connected
            proc_lost = types.SimpleNamespace(stderr=io.BytesIO(b"[bridge] session lost -20015\n"))
            b.proc = mock.Mock()  # not proc_lost so EOF block doesn't mask line handling
            b._log_stderr(proc_lost)
            self.assertFalse(b.connected)

            b.connected = True
            proc_iotc = types.SimpleNamespace(stderr=io.BytesIO(b"[bridge] IOTC connect -15, retry in 3s\n"))
            b._log_stderr(proc_iotc)
            self.assertFalse(b.connected)

            # Now reconnect while video_enabled=False: must send 0x02ff AND force IR/eyes off again
            proc_conn = types.SimpleNamespace(
                stderr=io.BytesIO(b"[bridge] session lost -20015\n[bridge] connected SID=0 av=0 rdt=0\n")
            )
            with mock.patch.dict(os.environ, {"EBO_IDLE_IR_OFF": "1", "EBO_IDLE_EYES_OFF": "1", "EBO_IDLE_AUDIO_OFF": "0"}):
                b._log_stderr(proc_conn)

            self.assertTrue(b.connected)
            self.assertTrue(b._idle_power_save)
            self.assertEqual(b._saved_night_vision, 0.0)
            self.assertEqual(b._saved_eyes, 1.0)
            self.assertIn((0x02ff, bytes(8)), b.sent_ioctl)
            # Both night_vision=1.0 and display-enable=0.0 must be forced over RDT
            self.assertEqual(len(b.sent_rdt), 2)

    def test_goto_releases_turn_video_lease(self):
        with tempfile.TemporaryDirectory() as tmp:
            b = _make_power_bridge(tmp)
            b.charge = 0
            b.telemetry_updated = {"battery": time.time()}
            b.video_ready = lambda: True
            held_during_turn = []

            def fake_run_turn(*args, **kwargs):
                held_during_turn.append("turn" in b._video_leases)
                return {"ok": True, "turned_deg": 30.0, "error_deg": 0.0, "reason": "within tolerance"}

            req = types.SimpleNamespace(client=types.SimpleNamespace(host="127.0.0.1"))
            body = S.GotoReq(bearing_deg=30.0, range_m=0.25, stop_m=0.28, tol_deg=5.0)

            with mock.patch.object(S, "bridge", b), \
                 mock.patch.object(S, "guard", None), \
                 mock.patch.object(S, "dockwatch", None), \
                 mock.patch.object(S, "turn_vision", return_value=mock.Mock()), \
                 mock.patch.object(ebo_turn, "run_turn", side_effect=fake_run_turn):
                res = S.goto(body, req)

            self.assertTrue(res["ok"])
            self.assertEqual(held_during_turn, [True])
            self.assertNotIn("turn", b._video_leases)

            # Also verify lease is released when run_turn raises an exception
            with mock.patch.object(S, "bridge", b), \
                 mock.patch.object(S, "guard", None), \
                 mock.patch.object(S, "dockwatch", None), \
                 mock.patch.object(S, "turn_vision", return_value=mock.Mock()), \
                 mock.patch.object(ebo_turn, "run_turn", side_effect=RuntimeError("boom")):
                with self.assertRaises(RuntimeError):
                    S.goto(body, req)
            self.assertNotIn("turn", b._video_leases)

    def test_ebo_turn_skips_post_final_pulse_depth_poll_and_vision_idle_25s(self):
        depth_calls = 0

        def fake_depth():
            nonlocal depth_calls
            depth_calls += 1
            return [[0.0, 2.0, "obstacle"]]

        class _OnePulseVision:
            def __init__(self):
                self.n = 0
                self.yaw_calls = []

            def still(self, after, max_wait, hold_s=0.0, hold_n=2):
                self.n += 1
                return {"ok": True, "id": self.n, "t": float(self.n)}

            def yaw(self, a, b):
                self.yaw_calls.append((a, b))
                return {"ok": True, "deg": 45.0, "ncc": 0.95}

            def chain(self, a, b, t0, t1):
                return {"ok": False}

        v = _OnePulseVision()
        cfg = dict(ebo_turn.load_config("/nonexistent"), settle_mode="still", parallax=True)
        res = ebo_turn.run_turn(
            45.0, 5.0, 5, lambda rx, s: (True, {"ok": True}, 1.0), v, cfg,
            log=lambda m: None, depth=fake_depth,
        )
        self.assertTrue(res["ok"])
        # Direct total yaw check against start_id still ran
        self.assertIn((1, 2), v.yaw_calls)
        # Only initial start_sec poll ran; post-final-pulse ref_sec poll was skipped
        self.assertEqual(depth_calls, 1)

        # VisionClient default idle_s is 25.0s
        with mock.patch.object(threading.Thread, "start", lambda self: None):
            vc = ebo_turn.VisionClient("python3", "script.py", "rtsp://x", "lens.json", 15.0)
        self.assertEqual(vc.idle_s, 25.0)


class AuditBugFixTests(unittest.TestCase):
    """Regression tests for Bugs #2 (DockWatch stuck/final_approach), #3 (ΔI baseline + arc rx),
    and #5 (VisionClient zombie process reaping)."""

    def _run_dockwatch_script(self, readings, stop_m=None, final_approach=False, stuck_n=5,
                              timeout_s=2.0, final_timeout_s=45.0):
        idx = {"i": 0}
        sent = []
        fake_bridge = types.SimpleNamespace(charge=0, battery=80, paused=False, send_rdt=lambda f: sent.append(f))

        class _ScriptedDW(S.DockWatch):
            def fetch(self, hold: bool = True):
                k = idx["i"]
                idx["i"] += 1
                item = readings[min(k, len(readings) - 1)]
                rd = dict(item)
                rd.setdefault("seq", k)
                rd.setdefault("frame_t", time.time())
                return rd

        dw = _ScriptedDW("http://127.0.0.1:9/depth/live", None, None)
        with mock.patch.object(S, "bridge", fake_bridge), \
             mock.patch.object(S, "guard", None), \
             mock.patch.object(S, "dockwatch", dw), \
             mock.patch.object(S, "send_motor", side_effect=lambda **kw: sent.append(("motor", kw))), \
             mock.patch.object(S, "DOCKWATCH_POLL_S", 0.005), \
             mock.patch.object(S, "DOCKWATCH_CONFIRM_S", 0.05), \
             mock.patch.object(S, "DOCKWATCH_TIMEOUT_S", timeout_s), \
             mock.patch.object(S, "DOCKWATCH_FINAL_TIMEOUT_S", final_timeout_s), \
             mock.patch.object(S, "DOCKWATCH_STUCK_N", stuck_n), \
             mock.patch.object(S, "DOCKWATCH_RECOVER", False):
            started = dw.start(stop_m=stop_m, final_approach=final_approach)
            t0 = time.monotonic()
            while dw.status()["active"] and time.monotonic() - t0 < 2.5:
                time.sleep(0.01)
        return dw, started, sent

    def test_dockwatch_stops_on_persistent_zero_free_without_shrink(self):
        # Constant 0.0 m (no monotonic shrink) must still fire STOP after DOCKWATCH_STUCK_N polls
        readings = [{"free_ahead_wide_m": 0.0, "free_ahead_wide_kind": "obstacle",
                     "free_ahead_m": 0.0, "free_ahead_kind": "obstacle"}] * 20
        dw, started, sent = self._run_dockwatch_script(
            readings, stop_m=S.DOCKWATCH_FINAL_STOP_M, final_approach=True, stuck_n=5,
        )
        ev = dw.status()["last_event"]
        self.assertEqual(ev["kind"], "stopped", ev)
        self.assertEqual(ev["free_m"], 0.0)
        self.assertEqual(ev.get("stuck_polls"), 5)
        self.assertGreaterEqual(len([s for s in sent if s[0] == "motor"]), 5)
        self.assertEqual(started["timeout_s"], 2.0)  # min(timeout_s=2.0, final_timeout_s=45.0)

    def test_dockwatch_stops_on_persistent_blocked_kind_and_resets_when_clear(self):
        blocked = {"free_ahead_wide_m": None, "free_ahead_wide_kind": "blocked",
                   "free_ahead_m": None, "free_ahead_kind": "blocked", "view_blocked": True}
        clear = {"free_ahead_wide_m": 0.6, "free_ahead_wide_kind": "obstacle",
                 "free_ahead_m": 0.6, "free_ahead_kind": "obstacle", "view_blocked": False}
        # 3 blocked -> 1 clear (resets counter) -> 6 blocked (triggers at poll 5 of second streak)
        readings = [blocked] * 3 + [clear] + [blocked] * 12
        dw, _, sent = self._run_dockwatch_script(readings, stop_m=0.25, final_approach=False, stuck_n=5)
        ev = dw.status()["last_event"]
        self.assertEqual(ev["kind"], "stopped", ev)
        self.assertEqual(ev["free_m"], 0.0)
        self.assertTrue(ev.get("view_blocked"))
        self.assertEqual(ev.get("stuck_polls"), 5)
        # Must have read at least 3 + 1 + 5 = 9 frames before stopping (proving counter reset)
        self.assertGreaterEqual(ev["readings"], 9)
        self.assertGreaterEqual(len([s for s in sent if s[0] == "motor"]), 5)

    def test_dockwatch_final_approach_caps_timeout_and_refuses_blocked_prewake(self):
        from fastapi.testclient import TestClient

        # 1) DockWatch.start caps timeout_s to min(DOCKWATCH_TIMEOUT_S, DOCKWATCH_FINAL_TIMEOUT_S)
        clear = [{"free_ahead_wide_m": 0.5, "free_ahead_wide_kind": "obstacle",
                  "free_ahead_m": 0.5, "free_ahead_kind": "obstacle"}] * 50
        dw_cap, started_cap, _ = self._run_dockwatch_script(
            clear, stop_m=S.DOCKWATCH_FINAL_STOP_M, final_approach=True,
            timeout_s=120.0, final_timeout_s=0.12,
        )
        self.assertEqual(started_cap["timeout_s"], 0.12)
        self.assertEqual(dw_cap.status()["last_event"]["kind"], "timeout")

        # Verify default constants cap final_approach at 45.0 s
        self.assertEqual(S.DOCKWATCH_FINAL_TIMEOUT_S, 45.0)
        self.assertEqual(S.DOCKWATCH_STUCK_N, 15)

        # 2) POST /action/dock?final_approach=1 refuses free_ahead_m == 0.0 and view_blocked prewake,
        #    while allowing normal 0.03..0.60 m final approaches cleanly.
        sent_rdt = []
        fake_bridge = types.SimpleNamespace(charge=0, battery=80, paused=False, send_rdt=lambda f: sent_rdt.append(f))
        fake_guard = mock.Mock()

        class _StubDW(S.DockWatch):
            def __init__(self):
                super().__init__("http://127.0.0.1:9/depth/live", None, None)
                self.started_calls = []

            def start(self, client="-", prewake=None, stop_m=None, final_approach=False):
                timeout_s = (min(S.DOCKWATCH_TIMEOUT_S, S.DOCKWATCH_FINAL_TIMEOUT_S)
                             if final_approach else S.DOCKWATCH_TIMEOUT_S)
                self.started_calls.append((stop_m, final_approach, timeout_s))
                self.current = {"watch_id": 1, "started": time.time(), "stop_m": stop_m,
                                "timeout_s": timeout_s, "final_approach": final_approach}
                return {"watching": True, "watch_id": 1, "stop_m": stop_m,
                        "timeout_s": timeout_s, "final_approach": final_approach}

        dw_stub = _StubDW()
        with mock.patch.object(S, "bridge", fake_bridge), \
             mock.patch.object(S, "guard", fake_guard), \
             mock.patch.object(S, "dockwatch", dw_stub), \
             mock.patch.object(S, "DOCK_PREWAKE_S", 2.0), \
             mock.patch.object(S, "WEB_USER", None), \
             mock.patch.object(S.time, "sleep", lambda _s: None):
            client = TestClient(S.app)

            # Refused on 0.0 m prewake
            fake_guard.wait_reading.return_value = {
                "waited_s": 0.1, "woke": False, "reading": True, "scaled": True,
                "free_ahead_m": 0.0, "free_ahead_kind": "obstacle", "view_blocked": False,
            }
            r0 = client.post("/action/dock?final_approach=1").json()
            self.assertFalse(r0["ok"])
            self.assertTrue(r0["refused"])
            self.assertEqual(r0["reason"], "final_approach refused: view blocked / 0.0m ahead")
            self.assertFalse(r0["dockwatch"]["watching"])
            self.assertEqual(sent_rdt, [])
            self.assertEqual(dw_stub.started_calls, [])

            # Refused on view_blocked / free_ahead_kind == "blocked"
            fake_guard.wait_reading.return_value = {
                "waited_s": 0.1, "woke": False, "reading": True, "scaled": False,
                "free_ahead_m": None, "free_ahead_kind": "blocked", "view_blocked": True,
            }
            r_blk = client.post("/action/dock?final_approach=1").json()
            self.assertFalse(r_blk["ok"])
            self.assertTrue(r_blk["refused"])
            self.assertEqual(r_blk["reason"], "final_approach refused: view blocked / 0.0m ahead")
            self.assertEqual(sent_rdt, [])
            self.assertEqual(dw_stub.started_calls, [])

            # Allowed on normal 0.03 m dock nose alignment, with timeout capped to 45.0 s
            fake_guard.wait_reading.return_value = {
                "waited_s": 0.1, "woke": False, "reading": True, "scaled": True,
                "free_ahead_m": 0.03, "free_ahead_kind": "obstacle", "view_blocked": False,
            }
            r_ok = client.post("/action/dock?final_approach=1").json()
            self.assertTrue(r_ok["ok"], r_ok)
            self.assertTrue(r_ok["dockwatch"]["watching"])
            self.assertEqual(r_ok["dockwatch"]["timeout_s"], 45.0)
            self.assertEqual(len(sent_rdt), 5)
            self.assertEqual(dw_stub.started_calls[-1], (S.DOCKWATCH_FINAL_STOP_M, True, 45.0))

    def test_stall_threshold_accounts_for_curved_arc_rx(self):
        # eff = min(1.0, 0.56 + 0.5 * 0.65) = 0.885 -> 0.16 + 0.24 * 0.885 = 0.3724 -> 0.372 A
        self.assertAlmostEqual(S.stall_delta_threshold_a(0.56, -0.65), 0.372, places=3)
        self.assertAlmostEqual(S.stall_delta_threshold_a(0.56, 0.65), 0.372, places=3)
        # Capped at eff = 1.0 -> 0.400 A so real stalls (+0.40..+0.55 A) always trip
        self.assertAlmostEqual(S.stall_delta_threshold_a(0.80, -0.80), 0.400, places=3)
        # Single-argument callers remain compatible (rx=0.0 default)
        self.assertAlmostEqual(S.stall_delta_threshold_a(0.55), 0.292, places=3)

        # Curved arc on open floor with ΔI = +0.34 A (< 0.372 A) must NOT false-trip
        fake_bridge = mock.Mock()
        fake_bridge.charge = 0
        fake_bridge.telemetry = {"battery": {"current": -0.45, "charge_status": 0}}
        fake_bridge.telemetry_updated = {"battery": time.time()}

        def send_arc(ly=0.0, rx=0.0, lx=0.0, ry=0.0, buttons=0):
            if ly != 0.0:
                fake_bridge.telemetry["battery"]["current"] = -0.79  # ΔI = +0.34 A
                fake_bridge.telemetry_updated["battery"] = time.time() + 0.30

        with mock.patch.object(S, "bridge", fake_bridge), \
             mock.patch.object(S, "guard", None), \
             mock.patch.object(S, "warmup_if_idle", return_value=0.0), \
             mock.patch.object(S, "send_motor", side_effect=send_arc), \
             mock.patch.object(S, "STALL_WARMUP_S", 0.01), \
             mock.patch.object(S, "MOTOR_FRAME_S", 0.002):
            res_ok = S._do_move_core(0.56, -0.65, 0.08)
        self.assertTrue(res_ok["ok"], res_ok)
        self.assertNotIn("stopped_by_stall", res_ok)

        # Real curved-arc stall with ΔI = +0.42 A (>= 0.372 A) MUST still trip cleanly
        fake_bridge.telemetry["battery"]["current"] = -0.45
        fake_bridge.telemetry_updated["battery"] = time.time()

        def send_arc_stall(ly=0.0, rx=0.0, lx=0.0, ry=0.0, buttons=0):
            if ly != 0.0:
                fake_bridge.telemetry["battery"]["current"] = -0.87  # ΔI = +0.42 A
                fake_bridge.telemetry_updated["battery"] = time.time() + 0.30

        with mock.patch.object(S, "bridge", fake_bridge), \
             mock.patch.object(S, "guard", None), \
             mock.patch.object(S, "warmup_if_idle", return_value=0.0), \
             mock.patch.object(S, "send_motor", side_effect=send_arc_stall), \
             mock.patch.object(S, "STALL_WARMUP_S", 0.01), \
             mock.patch.object(S, "MOTOR_FRAME_S", 0.002):
            res_stall = S._do_move_core(0.56, -0.65, 0.12)
        self.assertFalse(res_stall["ok"])
        self.assertTrue(res_stall.get("stopped_by_stall"))
        self.assertAlmostEqual(res_stall["stall_threshold_a"], 0.372, places=3)

    def test_stall_baseline_sampled_after_guard_wait_ready_avoids_ir_wake_false_trip(self):
        # Before wait_ready(): IR LEDs are OFF (-0.42 A).
        # During wait_ready(): waking video turns IR LEDs + eyes ON (-0.71 A, +0.29 A jump).
        # During move: normal rolling draws -0.89 A (+0.18 A above post-wake baseline,
        # which would falsely look like +0.47 A if baseline were sampled before wait_ready()).
        fake_bridge = mock.Mock()
        fake_bridge.charge = 0
        fake_bridge.telemetry = {"battery": {"current": -0.42, "charge_status": 0}}
        fake_bridge.telemetry_updated = {"battery": time.time()}

        fake_guard = mock.Mock()
        fake_guard.lock = threading.Lock()
        fake_guard.move_id = 0
        fake_guard.trip = None
        fake_guard.verdict = (True, {"free_ahead_m": 1.0, "stop_free_m": 0.22}, time.monotonic())

        def fake_wait_ready(timeout):
            # Simulate IR LEDs + eyes turning on while waking the stream
            fake_bridge.telemetry["battery"]["current"] = -0.71
            fake_bridge.telemetry_updated["battery"] = time.time()
            return True, {"free_ahead_m": 1.0, "stop_free_m": 0.22, "woke": True, "waited_s": 0.8}

        fake_guard.wait_ready.side_effect = fake_wait_ready

        def fake_send_motor(ly=0.0, rx=0.0, lx=0.0, ry=0.0, buttons=0):
            if ly != 0.0:
                fake_bridge.telemetry["battery"]["current"] = -0.89  # +0.18 A above -0.71 A
                fake_bridge.telemetry_updated["battery"] = time.time() + 0.30

        with mock.patch.object(S, "bridge", fake_bridge), \
             mock.patch.object(S, "guard", fake_guard), \
             mock.patch.object(S, "warmup_if_idle", return_value=0.0), \
             mock.patch.object(S, "send_motor", side_effect=fake_send_motor), \
             mock.patch.object(S, "STALL_WARMUP_S", 0.01), \
             mock.patch.object(S, "MOTOR_FRAME_S", 0.002):
            res = S._do_move_core(0.55, 0.0, 0.10)

        self.assertTrue(res["ok"], res)
        self.assertNotIn("stopped_by_stall", res)

        # Now verify a real stall (+0.37 A above the -0.71 A post-wake baseline -> -1.08 A) trips
        fake_bridge.telemetry["battery"]["current"] = -0.42
        fake_bridge.telemetry_updated["battery"] = time.time()

        def fake_send_motor_stall(ly=0.0, rx=0.0, lx=0.0, ry=0.0, buttons=0):
            if ly != 0.0:
                fake_bridge.telemetry["battery"]["current"] = -1.08  # +0.37 A above -0.71 A
                fake_bridge.telemetry_updated["battery"] = time.time() + 0.30

        with mock.patch.object(S, "bridge", fake_bridge), \
             mock.patch.object(S, "guard", fake_guard), \
             mock.patch.object(S, "warmup_if_idle", return_value=0.0), \
             mock.patch.object(S, "send_motor", side_effect=fake_send_motor_stall), \
             mock.patch.object(S, "STALL_WARMUP_S", 0.01), \
             mock.patch.object(S, "MOTOR_FRAME_S", 0.002):
            res_stall = S._do_move_core(0.55, 0.0, 0.12)

        self.assertFalse(res_stall["ok"])
        self.assertTrue(res_stall.get("stopped_by_stall"))
        self.assertAlmostEqual(res_stall["baseline_current_a"], -0.71, places=2)
        self.assertAlmostEqual(res_stall["delta_current_a"], 0.37, places=2)

    def test_vision_client_reap_fallback_and_zero_zombie_leak(self):
        # 1) Unit test _reap fallback when proc.wait(2.0) times out -> kill() + wait(1.0)
        fake_proc = mock.Mock()
        fake_proc.stdin = mock.Mock()
        fake_proc.stdout = mock.Mock()
        fake_proc.wait.side_effect = [subprocess.TimeoutExpired(cmd="py", timeout=2.0), 0]
        ebo_turn.VisionClient._reap(fake_proc)
        fake_proc.stdin.close.assert_called_once()
        fake_proc.stdout.close.assert_called_once()
        fake_proc.kill.assert_called_once()
        self.assertEqual(fake_proc.wait.call_args_list, [mock.call(timeout=2.0), mock.call(timeout=1.0)])

        # Helper to assert a real child PID has been reaped (no <defunct> zombie in kernel table)
        def assert_reaped(proc):
            self.assertTrue(proc.stdin.closed)
            self.assertTrue(proc.stdout.closed)
            self.assertIsNotNone(proc.returncode)
            with self.assertRaises(ChildProcessError):
                os.waitpid(proc.pid, os.WNOHANG)

        with mock.patch.object(threading.Thread, "start", lambda self: None):
            vc = ebo_turn.VisionClient(sys.executable, "unused.py", "rtsp://x", "lens.json", 15.0, idle_s=1.0)

        # 2) Idle-stop path: real child responds to {"cmd": "stop"} and exits on stdin EOF
        serve_code = (
            "import sys, json\n"
            "for line in sys.stdin:\n"
            "    sys.stdout.write(json.dumps({'ok': True}) + '\\n')\n"
            "    sys.stdout.flush()\n"
        )
        p_idle = subprocess.Popen([sys.executable, "-u", "-c", serve_code],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.addCleanup(ebo_turn.VisionClient._reap, p_idle)
        vc.proc = p_idle
        vc.last = time.monotonic() - 10.0
        vc._check_idle()
        self.assertIsNone(vc.proc)
        assert_reaped(p_idle)

        # 3) _kill() path: real sleeping child is killed, pipes closed, and reaped
        p_kill = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)"],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.addCleanup(ebo_turn.VisionClient._reap, p_kill)
        vc.proc = p_kill
        vc._kill()
        self.assertIsNone(vc.proc)
        assert_reaped(p_kill)

        # 4) _req() timeout path: real silent child times out -> killed, pipes closed, and reaped
        p_to = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)"],
                                stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.addCleanup(ebo_turn.VisionClient._reap, p_to)
        vc.proc = p_to
        with self.assertRaises(ebo_turn.TurnError):
            vc._req({"cmd": "still"}, 0.05)
        self.assertIsNone(vc.proc)
        assert_reaped(p_to)


if __name__ == "__main__":
    unittest.main()
