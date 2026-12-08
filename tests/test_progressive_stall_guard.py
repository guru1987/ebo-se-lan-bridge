"""Unit tests for progressive speed-based stop_free_m, ΔI(ly) electrical stall guard,
and EBO SE power-saving fixes."""
import io
import json
import os
import sys
import tempfile
import threading
import time
import types
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).parents[1] / "app"))
os.environ.setdefault("EBO_LOG_DIR", tempfile.mkdtemp(prefix="ebolog-test-"))
import ebo_server as S  # noqa: E402
import ebo_turn  # noqa: E402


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


if __name__ == "__main__":
    unittest.main()
