"""Comprehensive unit tests for 10-12 Hz visual servoing (app/ebo_visual_servo.py)
and FastAPI POST /servo_approach integration in app/ebo_server.py."""
import atexit
import math
import os
import shutil
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).parents[1] / "app"))
_EBO_LOG_TMPDIR = None
if "EBO_LOG_DIR" not in os.environ:
    _EBO_LOG_TMPDIR = tempfile.mkdtemp(prefix="ebolog-servo-test-")
    os.environ["EBO_LOG_DIR"] = _EBO_LOG_TMPDIR

import ebo_visual_servo as VS  # noqa: E402
import ebo_server as S  # noqa: E402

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


def _synth_frame(
    w: int = 160,
    h: int = 90,
    *,
    rect: tuple[float, float, int, int, tuple[int, int, int]] | None = None,
    extra_rects: list[tuple[float, float, int, int, tuple[int, int, int]]] | None = None,
    bg: tuple[int, int, int] = (88, 90, 94),
    textured: bool = True,
    seq: int = 1,
) -> VS.RgbFrame:
    """Render a synthetic 160x90 RGB24 frame with optional colored target rectangles."""
    buf = bytearray(w * h * 3)
    rects = []
    if rect is not None:
        rects.append(rect)
    if extra_rects:
        rects.extend(extra_rects)
    px_rects = [(int(round(u * (w - 1))), int(round(v * (h - 1))), hw, hh, col) for (u, v, hw, hh, col) in rects]
    for y in range(h):
        row = y * w * 3
        for x in range(w):
            i = row + x * 3
            hit = None
            for cx, cy, hw, hh, col in px_rects:
                if abs(x - cx) <= hw and abs(y - cy) <= hh:
                    hit = col
            if hit is not None:
                buf[i], buf[i + 1], buf[i + 2] = hit
            elif textured:
                dv = ((x * 7 + y * 13) % 17) - 8
                buf[i] = max(0, min(255, bg[0] + dv))
                buf[i + 1] = max(0, min(255, bg[1] + dv))
                buf[i + 2] = max(0, min(255, bg[2] + dv))
            else:
                buf[i], buf[i + 1], buf[i + 2] = bg
    return VS.RgbFrame(w, h, bytes(buf), ts=time.monotonic(), seq=seq)


class FakeClock:
    """Deterministic virtual clock so 12 Hz closed-loop tests run in milliseconds."""

    def __init__(self, start_mono: float = 100.0, start_wall: float = 1700000000.0):
        self.mono = start_mono
        self.wall = start_wall

    def monotonic(self) -> float:
        return self.mono

    def time(self) -> float:
        return self.wall

    def sleep(self, dt: float) -> None:
        if dt > 0:
            self.mono += dt
            self.wall += dt


class TrackerUnitTests(unittest.TestCase):
    def test_patch_tracker_tracks_drifting_and_growing_yellow_cube(self):
        u0, v0 = 0.72, 0.58
        fr0 = _synth_frame(rect=(u0, v0, 8, 8, (238, 214, 32)), seq=1)
        tr = VS.PatchTracker(u0, v0, color_hint="yellow")
        r0 = tr.init_from_frame(fr0)
        self.assertTrue(r0["ok"])

        u_cur = u0
        for step in range(1, 16):
            u_cur -= 0.022  # drifts steadily right -> center -> left
            size = 8 + step // 3
            fr = _synth_frame(rect=(u_cur, v0, size, size, (238, 214, 32)), seq=step + 1)
            res = tr.update(fr)
            self.assertTrue(res["ok"], f"lost cube at step {step}: {res}")
            self.assertGreaterEqual(res["conf"], 0.65)
            err_deg = abs(res["u"] - u_cur) * 92.0
            self.assertLess(err_deg, 4.5, f"tracking drift too large at step {step}: {err_deg:.2f} deg")

    def test_patch_tracker_supports_bbox_and_no_color_hint(self):
        fr0 = _synth_frame(rect=(0.35, 0.55, 10, 10, (215, 55, 50)), seq=1)
        tr = VS.PatchTracker(bbox=[0.28, 0.44, 0.42, 0.66])
        r0 = tr.init_from_frame(fr0)
        self.assertTrue(r0["ok"])
        fr1 = _synth_frame(rect=(0.48, 0.55, 11, 11, (215, 55, 50)), seq=2)
        r1 = tr.update(fr1)
        self.assertTrue(r1["ok"])
        self.assertLess(abs(r1["u"] - 0.48) * 92.0, 5.0)

    def test_dock_detector_tracks_white_arch_and_rejects_blue_led_and_white_wall(self):
        # White dock at u=0.68 PLUS bright blue/purple EBO front-LED reflection at u=0.25!
        fr0 = _synth_frame(
            rect=(0.68, 0.56, 9, 18, (238, 238, 236)),
            extra_rects=[(0.25, 0.55, 12, 16, (150, 165, 250))],
            bg=(72, 74, 78),
            seq=1,
        )
        dtk = VS.DockDetectorTracker()
        r0 = dtk.init_from_frame(fr0)
        self.assertTrue(r0["ok"], f"failed to detect white dock: {r0}")
        self.assertLess(abs(r0["u"] - 0.68) * 92.0, 3.0, f"locked onto wrong blob: {r0}")

        # Shift dock toward dead center (u=0.50)
        for k, u_pos in enumerate((0.62, 0.56, 0.51, 0.50), start=2):
            fr = _synth_frame(
                rect=(u_pos, 0.56, 10, 19, (238, 238, 236)),
                extra_rects=[(0.20, 0.55, 12, 16, (155, 155, 255))],
                bg=(72, 74, 78),
                seq=k,
            )
            rk = dtk.update(fr)
            self.assertTrue(rk["ok"])
            self.assertLess(abs(rk["u"] - u_pos) * 92.0, 3.5)

        # Full-width uniform white wall MUST be rejected (not a compact dock silhouette!)
        wall_fr = _synth_frame(bg=(235, 235, 235), textured=False, seq=9)
        dtk_wall = VS.DockDetectorTracker()
        self.assertFalse(dtk_wall.init_from_frame(wall_fr)["ok"])


class VfhSteeringUnitTests(unittest.TestCase):
    def test_obstacle_repulsion_steers_away_from_close_side_obstacle(self):
        # Target straight ahead (err=0), close obstacle on left (-17° @ 0.28 m) -> steer RIGHT (+rx)
        secs_left = [(-34, 1.2, "clear", None), (-17, 0.28, "obstacle", None), (0, 1.2, "clear", None), (17, 1.2, "clear", None)]
        c_l = VS.compute_vfh_control(err_deg=0.0, free_ahead_m=1.2, target_dist_m=1.2, sectors=secs_left, stop_m=0.30, mode="bearing")
        self.assertGreater(c_l["rx_repulse"], 0.10)
        self.assertGreater(c_l["rx"], 0.10)
        self.assertGreater(c_l["ly"], 0.0)

        # Close obstacle on right (+17° @ 0.28 m) -> steer LEFT (-rx)
        secs_right = [(-17, 1.2, "clear", None), (0, 1.2, "clear", None), (17, 0.28, "obstacle", None), (34, 1.2, "clear", None)]
        c_r = VS.compute_vfh_control(err_deg=0.0, free_ahead_m=1.2, target_dist_m=1.2, sectors=secs_right, stop_m=0.30, mode="bearing")
        self.assertLess(c_r["rx_repulse"], -0.10)
        self.assertLess(c_r["rx"], -0.10)

    def test_overhang_repulsion_respects_avoid_overhangs_flag(self):
        # Raised sofa overhang at 0.34 m directly ahead & left, open corridor on right
        secs = [
            (-25, 1.5, "clear", 0.34),
            (-8, 1.5, "clear", 0.34),
            (0, 1.5, "clear", 0.34),
            (8, 1.5, "clear", None),
            (25, 1.6, "clear", None),
        ]
        c_avoid = VS.compute_vfh_control(
            err_deg=0.0, free_ahead_m=1.5, target_dist_m=1.5, sectors=secs, stop_m=0.30,
            mode="bearing", avoid_overhangs=True,
        )
        c_allow = VS.compute_vfh_control(
            err_deg=0.0, free_ahead_m=1.5, target_dist_m=1.5, sectors=secs, stop_m=0.30,
            mode="bearing", avoid_overhangs=False,
        )
        self.assertAlmostEqual(c_avoid["eff_free_m"], 0.34)
        self.assertGreater(c_avoid["rx_repulse"], 0.10, "should bias right toward open corridor away from overhang")
        self.assertAlmostEqual(c_allow["eff_free_m"], 1.5)
        self.assertAlmostEqual(c_allow["rx_repulse"], 0.0)

    def test_smooth_speed_curve_turns_in_place_above_32deg_and_decelerates_into_stop_m(self):
        secs = [(d, 1.5, "clear", None) for d in (-34, -17, 0, 17, 34)]
        # > 32 deg -> turn in place (ly == 0)
        c_wide = VS.compute_vfh_control(err_deg=40.0, free_ahead_m=1.5, target_dist_m=1.5, sectors=secs, stop_m=0.30)
        self.assertEqual(c_wide["ly"], 0.0)
        self.assertGreater(c_wide["rx"], 0.25)

        # Monotonic deceleration as distance closes from 1.20 -> 0.60 -> 0.40 -> 0.30 m
        lys = []
        for d in (1.20, 0.70, 0.50, 0.38, 0.30):
            c = VS.compute_vfh_control(
                err_deg=0.0, free_ahead_m=d, target_dist_m=d, sectors=secs, stop_m=0.30, prev_ly=0.68,
            )
            lys.append(c["ly"])
        self.assertGreater(lys[0], lys[2])
        self.assertGreater(lys[2], lys[3])
        self.assertEqual(lys[-1], 0.0)

    def test_parse_depth_live_supports_tuple_dict_and_overhang_sectors(self):
        # 1. Compact list + separate overhang_sectors
        rd1 = {
            "reading": {
                "frame_t": 123.0,
                "free_ahead_m": 1.2,
                "sectors": [[-17, 1.4, "clear"], [0, 1.2, "clear"], [17, 1.5, "clear"]],
                "overhang_sectors": [[0, 0.38], {"deg": -17, "overhang_m": 0.41}],
            }
        }
        p1 = VS.parse_depth_live(rd1)
        self.assertTrue(p1["ok"])
        by_deg = {s[0]: s for s in p1["sectors"]}
        self.assertAlmostEqual(by_deg[0.0][3], 0.38)
        self.assertAlmostEqual(by_deg[-17.0][3], 0.41)
        self.assertIsNone(by_deg[17.0][3])

        # 2. Dict sector schema (matching /depth/scan)
        rd2 = {
            "frame_t": 124.0,
            "free_ahead_m": 0.9,
            "sectors": [{"deg": 0, "m": 0.9, "kind": "obstacle", "overhang_m": 0.42}],
        }
        p2 = VS.parse_depth_live(rd2)
        self.assertTrue(p2["ok"])
        self.assertAlmostEqual(p2["sectors"][0][3], 0.42)


class ClosedLoopControllerTests(unittest.TestCase):
    def _make_open_sectors(self, dist_m: float):
        return [[d, round(dist_m, 3), "obstacle" if dist_m < 0.8 else "clear"] for d in (-42, -34, -25, -17, -8, 0, 8, 17, 25, 34, 42)]

    def test_patch_mode_closed_loop_glide_to_yellow_cube(self):
        clk = FakeClock()
        state = {"dist": 1.15, "err_deg": 20.0, "seq": 0, "leases": set(), "motors": []}

        def send_motor(ly=0.0, rx=0.0, lx=0.0, ry=0.0, buttons=0):
            state["motors"].append((ly, rx))
            dt = 0.02
            if ly > 0:
                state["dist"] = max(0.18, state["dist"] - VS.calibrated_speed_mps(ly) * dt)
            if rx != 0:
                state["err_deg"] -= VS.calibrated_yaw_rate_dps(ly, rx) * dt

        def frame_src(wait_s, after_seq):
            state["seq"] += 1
            u = max(0.12, min(0.88, 0.5 + state["err_deg"] / 92.0))
            sz = max(7, min(16, int(round(9.5 / max(0.35, state["dist"])))))
            return _synth_frame(rect=(u, 0.58, sz, sz, (238, 214, 32)), seq=state["seq"])

        def depth_live():
            return {"reading": {
                "seq": state["seq"],
                "frame_t": clk.time(),
                "free_ahead_m": round(state["dist"], 3),
                "free_ahead_kind": "obstacle",
                "view_blocked": False,
                "sectors": self._make_open_sectors(state["dist"]),
            }}

        def depth_point(u_val, v_val):
            return {"ok": True, "range_m": round(state["dist"], 3), "bearing_deg": round(state["err_deg"], 1), "view_blocked": False}

        ctrl = VS.VisualServoController(
            send_motor_fn=send_motor,
            depth_live_fn=depth_live,
            depth_point_fn=depth_point,
            frame_source=frame_src,
            acquire_video_fn=lambda ttl: (state["leases"].add("servo") or True),
            release_video_fn=lambda: state["leases"].discard("servo"),
            clock=clk.monotonic,
            wall_clock=clk.time,
            sleep_fn=clk.sleep,
            tick_hz=12.0,
            motor_frame_s=0.02,
        )
        u0 = 0.5 + 20.0 / 92.0
        res = ctrl.run(mode="patch", u=u0, v=0.58, color_hint="yellow", stop_m=0.30, max_s=12.0)

        self.assertTrue(res["ok"], res)
        self.assertTrue(res["arrived"], res)
        self.assertEqual(res["reason"], "arrived")
        self.assertLessEqual(abs(res["final_err_deg"]), 8.0)
        self.assertLessEqual(res["end_dist_m"], 0.35)
        self.assertGreaterEqual(res["mean_hz"], 8.0)
        self.assertGreater(res["path_est_m"], 0.65)
        self.assertEqual(state["leases"], set(), "video lease must be released in finally")
        self.assertEqual(state["motors"][-1], (0.0, 0.0), "final motor command must be hard stop")

    def test_dock_mode_dead_center_homing_from_far_and_from_close_offcenter(self):
        # Case A: approach dock from 0.95 m off-center -18 deg -> arrive at 0.45 m within +-6 deg!
        clk = FakeClock()
        st = {"dist": 0.95, "err_deg": -18.0, "seq": 0, "motors": []}

        def send_a(ly=0.0, rx=0.0, lx=0.0, ry=0.0, buttons=0):
            st["motors"].append((ly, rx))
            dt = 0.02
            if ly > 0:
                st["dist"] = max(0.20, st["dist"] - VS.calibrated_speed_mps(ly) * dt)
            if rx != 0:
                st["err_deg"] -= VS.calibrated_yaw_rate_dps(ly, rx) * dt

        def fr_a(wait_s, after_seq):
            st["seq"] += 1
            u = max(0.12, min(0.88, 0.5 + st["err_deg"] / 92.0))
            return _synth_frame(rect=(u, 0.56, 10, 18, (238, 238, 238)), bg=(72, 74, 78), seq=st["seq"])

        def dl_a():
            return {"reading": {
                "seq": st["seq"], "frame_t": clk.time(),
                "free_ahead_m": round(st["dist"], 3), "free_ahead_kind": "obstacle",
                "view_blocked": False, "sectors": self._make_open_sectors(st["dist"]),
            }}

        ctrl = VS.VisualServoController(
            send_motor_fn=send_a, depth_live_fn=dl_a, frame_source=fr_a,
            clock=clk.monotonic, wall_clock=clk.time, sleep_fn=clk.sleep,
        )
        res_a = ctrl.run(mode="dock", stop_m=0.45, max_s=10.0, center_tol_deg=6.0)
        self.assertTrue(res_a["ok"], res_a)
        self.assertTrue(res_a["arrived"], res_a)
        self.assertLessEqual(abs(res_a["final_err_deg"]), 6.0)
        self.assertAlmostEqual(res_a["end_dist_m"], 0.45, delta=0.05)

        # Case B: already at 0.45 m, off-center +16 deg -> MUST keep ly==0 and align cleanly within +-6 deg!
        clk2 = FakeClock()
        st2 = {"dist": 0.45, "err_deg": 16.0, "seq": 0, "motors": []}

        def send_b(ly=0.0, rx=0.0, lx=0.0, ry=0.0, buttons=0):
            st2["motors"].append((ly, rx))
            if rx != 0:
                st2["err_deg"] -= VS.calibrated_yaw_rate_dps(ly, rx) * 0.02

        def fr_b(wait_s, after_seq):
            st2["seq"] += 1
            u = max(0.12, min(0.88, 0.5 + st2["err_deg"] / 92.0))
            return _synth_frame(rect=(u, 0.56, 11, 19, (238, 238, 238)), bg=(72, 74, 78), seq=st2["seq"])

        def dl_b():
            return {"reading": {
                "seq": st2["seq"], "frame_t": clk2.time(),
                "free_ahead_m": 0.45, "free_ahead_kind": "obstacle",
                "view_blocked": False, "sectors": self._make_open_sectors(0.45),
            }}

        ctrl2 = VS.VisualServoController(
            send_motor_fn=send_b, depth_live_fn=dl_b, frame_source=fr_b,
            clock=clk2.monotonic, wall_clock=clk2.time, sleep_fn=clk2.sleep,
        )
        res_b = ctrl2.run(mode="dock", stop_m=0.45, max_s=6.0, center_tol_deg=6.0)
        self.assertTrue(res_b["ok"], res_b)
        self.assertTrue(res_b["arrived"], res_b)
        self.assertLessEqual(abs(res_b["final_err_deg"]), 6.0)
        self.assertTrue(all(ly == 0.0 for ly, _ in st2["motors"]), f"must not roll forward when already at 0.45m: {st2['motors']}")

    def test_bearing_mode_curved_glide_without_frame_source(self):
        clk = FakeClock()
        motors = []
        ctrl = VS.VisualServoController(
            send_motor_fn=lambda ly=0.0, rx=0.0, **kw: motors.append((ly, rx)),
            depth_live_fn=lambda: {"reading": {
                "seq": 1, "frame_t": clk.time(), "free_ahead_m": 1.60, "free_ahead_kind": "clear",
                "view_blocked": False, "sectors": self._make_open_sectors(1.60),
            }},
            frame_source=None,
            clock=clk.monotonic, wall_clock=clk.time, sleep_fn=clk.sleep,
        )
        res = ctrl.run(mode="bearing", bearing_deg=14.0, dist_m=0.50, stop_m=0.28, max_s=8.0)
        self.assertTrue(res["ok"], res)
        self.assertTrue(res["arrived"], res)
        self.assertGreaterEqual(res["path_est_m"], 0.46)
        self.assertEqual(motors[-1], (0.0, 0.0))

    def test_target_lost_fail_closed_after_5_consecutive_ticks(self):
        clk = FakeClock()
        seq = {"n": 0}
        leases = set()
        motors = []

        def fr_src(wait_s, after_seq):
            seq["n"] += 1
            if seq["n"] <= 2:
                return _synth_frame(rect=(0.55, 0.58, 9, 9, (238, 214, 32)), seq=seq["n"])
            # Target vanished -> plain textured floor
            return _synth_frame(rect=None, bg=(95, 95, 100), seq=seq["n"])

        ctrl = VS.VisualServoController(
            send_motor_fn=lambda ly=0.0, rx=0.0, **kw: motors.append((ly, rx)),
            depth_live_fn=lambda: {"reading": {
                "seq": seq["n"], "frame_t": clk.time(), "free_ahead_m": 1.4, "free_ahead_kind": "clear",
                "view_blocked": False, "sectors": self._make_open_sectors(1.4),
            }},
            frame_source=fr_src,
            acquire_video_fn=lambda ttl: (leases.add("servo") or True),
            release_video_fn=lambda: leases.discard("servo"),
            clock=clk.monotonic, wall_clock=clk.time, sleep_fn=clk.sleep,
            target_lost_ticks=5,
        )
        res = ctrl.run(mode="patch", u=0.55, v=0.58, color_hint="yellow", max_s=6.0)
        self.assertFalse(res["ok"])
        self.assertFalse(res["arrived"])
        self.assertEqual(res["reason"], "target_lost")
        self.assertEqual(leases, set())
        self.assertEqual(motors[-1], (0.0, 0.0))

    def test_view_blocked_and_depth_guard_abort_fail_closed(self):
        # 1. view_blocked -> immediate fail-closed
        clk = FakeClock()
        motors = []
        ctrl = VS.VisualServoController(
            send_motor_fn=lambda ly=0.0, rx=0.0, **kw: motors.append((ly, rx)),
            depth_live_fn=lambda: {"reading": {"seq": 1, "frame_t": clk.time(), "free_ahead_m": 0.0, "view_blocked": True, "sectors": []}},
            clock=clk.monotonic, wall_clock=clk.time, sleep_fn=clk.sleep,
        )
        r_vb = ctrl.run(mode="bearing", bearing_deg=0.0, dist_m=0.80, max_s=4.0)
        self.assertFalse(r_vb["ok"])
        self.assertEqual(r_vb["reason"], "view_blocked")
        self.assertTrue(r_vb.get("stopped_by_guard"))
        self.assertEqual(motors[-1], (0.0, 0.0))

        # 2. Sudden obstacle pops to 0.14 m mid-glide -> progressive DepthGuard stops immediately
        clk2 = FakeClock()
        polls = {"n": 0}

        def dl_pop():
            polls["n"] += 1
            d = 1.20 if polls["n"] <= 3 else 0.14
            return {"reading": {
                "seq": polls["n"], "frame_t": clk2.time(), "free_ahead_m": d, "free_ahead_kind": "obstacle",
                "view_blocked": False, "sectors": self._make_open_sectors(d),
            }}

        ctrl2 = VS.VisualServoController(
            send_motor_fn=lambda ly=0.0, rx=0.0, **kw: None,
            depth_live_fn=dl_pop,
            clock=clk2.monotonic, wall_clock=clk2.time, sleep_fn=clk2.sleep,
        )
        r_dg = ctrl2.run(mode="bearing", bearing_deg=0.0, dist_m=1.0, max_s=6.0)
        self.assertFalse(r_dg["ok"])
        self.assertFalse(r_dg["arrived"])
        self.assertTrue(r_dg.get("stopped_by_guard"))
        self.assertIn("depth_guard", r_dg["reason"])

    def test_electrical_stall_guard_post_wait_ready_with_arc_rx_weighting(self):
        clk = FakeClock()
        # IR LEDs turn ON during wait_depth_ready (-0.42 -> -0.71 A); baseline MUST be sampled AFTER!
        bat = {"cur": -0.42, "ts": clk.time()}
        motors = []
        leases = set()

        def wait_ready():
            clk.sleep(0.2)
            bat["cur"] = -0.71  # IR LEDs on (+0.29 A step BEFORE motor start!)
            bat["ts"] = clk.time()
            return True, {"free_ahead_m": 1.4}

        def send_m(ly=0.0, rx=0.0, **kw):
            motors.append((ly, rx))
            if len(motors) <= 45:
                # Normal curved rolling: ΔI = +0.21 A < threshold -> must NOT trip!
                bat["cur"] = -0.92
                bat["ts"] = clk.time()
            else:
                # Hard wheel stall: ΔI = +0.46 A >= threshold -> MUST abort!
                bat["cur"] = -1.17
                bat["ts"] = clk.time()

        ctrl = VS.VisualServoController(
            send_motor_fn=send_m,
            depth_live_fn=lambda: {"reading": {
                "seq": 1, "frame_t": clk.time(), "free_ahead_m": 1.4, "free_ahead_kind": "clear",
                "view_blocked": False, "sectors": self._make_open_sectors(1.4),
            }},
            wait_depth_ready_fn=wait_ready,
            acquire_video_fn=lambda ttl: (leases.add("servo") or True),
            release_video_fn=lambda: leases.discard("servo"),
            battery_sample_fn=lambda: (bat["cur"], bat["ts"], 0),
            stall_threshold_fn=S.stall_delta_threshold_a,
            clock=clk.monotonic, wall_clock=clk.time, sleep_fn=clk.sleep,
            stall_warmup_s=0.35,
        )
        res = ctrl.run(mode="bearing", bearing_deg=15.0, dist_m=1.2, max_s=6.0)
        self.assertFalse(res["ok"])
        self.assertFalse(res["arrived"])
        self.assertTrue(res.get("stopped_by_stall"))
        self.assertIn("electrical stall", res["reason"])
        self.assertGreaterEqual(res["stall_delta_a"], 0.44)
        self.assertEqual(leases, set())
        self.assertEqual(motors[-1], (0.0, 0.0))

    def test_video_lease_released_on_stop_abort(self):
        clk = FakeClock()
        leases = set()
        motors = []
        stop_flag = {"on": False}

        def send_m(ly=0.0, rx=0.0, **kw):
            motors.append((ly, rx))
            if len(motors) >= 5:
                stop_flag["on"] = True

        ctrl = VS.VisualServoController(
            send_motor_fn=send_m,
            depth_live_fn=lambda: {"reading": {
                "seq": 1, "frame_t": clk.time(), "free_ahead_m": 1.5, "free_ahead_kind": "clear",
                "view_blocked": False, "sectors": self._make_open_sectors(1.5),
            }},
            acquire_video_fn=lambda ttl: (leases.add("servo") or True),
            release_video_fn=lambda: leases.discard("servo"),
            is_stopped_fn=lambda: stop_flag["on"],
            clock=clk.monotonic, wall_clock=clk.time, sleep_fn=clk.sleep,
        )
        res = ctrl.run(mode="bearing", bearing_deg=0.0, dist_m=1.2, max_s=5.0)
        self.assertFalse(res["ok"])
        self.assertTrue(res.get("stopped"))
        self.assertEqual(res["reason"], "stopped by /stop")
        self.assertEqual(leases, set())
        self.assertEqual(motors[-1], (0.0, 0.0))


class FastApiServoEndpointTests(unittest.TestCase):
    def _make_bridge(self, charge: int = 0):
        b = S.Bridge.__new__(S.Bridge)
        b.connected = True
        b.paused = False
        b.charge = charge
        b.battery = 85
        b.video_enabled = True
        b._video_leases = {}
        b._video_lease_lock = threading.Lock()
        b._video_last_use = time.monotonic()
        b.telemetry = {"battery": {"current": -0.45, "charge_status": charge}}
        b.telemetry_updated = {"battery": time.time()}
        b.video_ready = lambda: True
        b.set_video = lambda en, timeout=12.0: True
        return b

    def test_endpoint_validation_dock_guard_and_clean_execution(self):
        from fastapi.testclient import TestClient

        b = self._make_bridge(charge=0)
        sent = []

        class FakeGrabber:
            def __init__(self):
                self.closed = False
                self.seq = 0

            def latest(self, wait_s=0.0, after_seq=0):
                self.seq += 1
                return _synth_frame(rect=(0.50, 0.56, 10, 18, (238, 238, 238)), bg=(72, 74, 78), seq=self.seq)

            def close(self):
                self.closed = True

        grabber_holder = {}

        def fake_make_grabber():
            g = FakeGrabber()
            grabber_holder["g"] = g
            return g

        def fake_dl():
            return {"reading": {
                "seq": 1, "frame_t": time.time(), "free_ahead_m": 0.45, "free_ahead_kind": "obstacle",
                "view_blocked": False,
                "sectors": [[d, 0.45, "obstacle"] for d in (-34, -17, 0, 17, 34)],
            }}

        with mock.patch.object(S, "bridge", b), \
             mock.patch.object(S, "guard", None), \
             mock.patch.object(S, "dockwatch", None), \
             mock.patch.object(S, "WEB_USER", None), \
             mock.patch.object(S, "warmup_if_idle", return_value=0.0), \
             mock.patch.object(S, "send_motor", side_effect=lambda ly=0.0, rx=0.0, **kw: sent.append((ly, rx))), \
             mock.patch.object(S, "_servo_fetch_depth_live", side_effect=fake_dl), \
             mock.patch.object(S, "_fetch_depth_point", return_value={"ok": True, "range_m": 0.45, "bearing_deg": 0.0, "view_blocked": False}), \
             mock.patch.object(S, "_make_servo_grabber", side_effect=fake_make_grabber):
            client = TestClient(S.app)

            # 1. Validation errors -> 400
            self.assertEqual(client.post("/servo_approach", json={"mode": "bogus"}).status_code, 400)
            self.assertEqual(client.post("/servo_approach", json={"mode": "patch"}).status_code, 400)
            self.assertEqual(client.post("/servo_approach", json={"mode": "bearing", "bearing_deg": 10.0}).status_code, 400)

            # 2. Dock mode already centered at 0.45 m -> arrives cleanly & releases lease + closes grabber!
            r_dock = client.post("/servo_approach", json={"mode": "dock", "stop_m": 0.45, "max_s": 3.0})
            self.assertEqual(r_dock.status_code, 200)
            j = r_dock.json()
            self.assertTrue(j["ok"], j)
            self.assertTrue(j["arrived"], j)
            self.assertEqual(j["mode"], "dock")
            self.assertLessEqual(abs(j["final_err_deg"]), 6.0)
            self.assertTrue(grabber_holder["g"].closed, "RTSP grabber must always be closed in finally")
            self.assertNotIn("servo", b._video_leases, "video lease must be released in finally")
            self.assertEqual(sent[-1], (0.0, 0.0))

            # 3. Docked robot (charge == 1) -> refused by dock guard without moving!
            b.charge = 1
            b.telemetry["battery"]["charge_status"] = 1
            r_ref = client.post("/servo_approach", json={"mode": "bearing", "bearing_deg": 10.0, "dist_m": 0.5})
            self.assertEqual(r_ref.status_code, 200)
            jr = r_ref.json()
            self.assertFalse(jr["ok"])
            self.assertTrue(jr.get("dock_guard"))
            self.assertFalse(jr["arrived"])

            # 4. Mutual exclusion with active _turn_lock -> returns busy without leaking locks/leases
            b.charge = 0
            b.telemetry["battery"]["charge_status"] = 0
            with S._turn_lock:
                r_busy = client.post("/servo_approach", json={"mode": "bearing", "bearing_deg": 0.0, "dist_m": 0.4})
                self.assertEqual(r_busy.status_code, 200)
                self.assertFalse(r_busy.json()["ok"])
                self.assertIn("turn", r_busy.json()["reason"])
            self.assertFalse(S._servo_lock.locked())
            self.assertNotIn("servo", b._video_leases)

    def test_video_lease_released_when_wait_depth_ready_refuses(self):
        clk = FakeClock()
        leases = set()
        motors = []
        ctrl = VS.VisualServoController(
            send_motor_fn=lambda ly=0.0, rx=0.0, **kw: motors.append((ly, rx)),
            depth_live_fn=lambda: None,
            acquire_video_fn=lambda ttl: (leases.add("servo") or True),
            release_video_fn=lambda: leases.discard("servo"),
            wait_depth_ready_fn=lambda: (False, {"reason": "no depth reading yet"}),
            clock=clk.monotonic, wall_clock=clk.time, sleep_fn=clk.sleep,
        )
        res = ctrl.run(mode="bearing", bearing_deg=0.0, dist_m=0.6, max_s=4.0)
        self.assertFalse(res["ok"])
        self.assertTrue(res.get("stopped_by_guard"))
        self.assertEqual(leases, set())
        self.assertEqual(motors[-1], (0.0, 0.0))

    def test_idle_power_save_keeps_heartbeat_led_on_when_docked(self):
        import ebo_server as S

        sent_params = []

        class MockBridge:
            connected = True
            paused = False
            audio_enabled = True
            _idle_power_save = False
            _saved_night_vision = None
            _saved_eyes = None
            _saved_audio_enabled = None

            def __init__(self, charge_status: int, eyes_val: float = 1.0):
                self.parameters = {"video-night_vision": 0.0, "display-enable": eyes_val}
                self.telemetry = {
                    "battery": {"charge_status": charge_status},
                    "heartbeat": {"docked_bit": charge_status == 1},
                }

            def _ps_state_path(self):
                return "/tmp/test_ps_state_nonexistent_dir/ps.json"

            def send_rdt(self, payload):
                sent_params.append(payload)

            is_docked = S.Bridge.is_docked
            _enter_video_power_save = S.Bridge._enter_video_power_save

        # 1. Docked with display=0.0 -> restores display-enable=1.0 (heartbeat LED ON) while still turning IR off
        b_docked = MockBridge(charge_status=1, eyes_val=0.0)
        b_docked._enter_video_power_save()
        self.assertTrue(b_docked._idle_power_save)
        self.assertIsNone(b_docked._saved_eyes)
        self.assertEqual(len(sent_params), 2)  # IR off + display restore=1.0

        # 2. Undocked with display=1.0 -> dims display-enable=0.0 AND turns IR off
        sent_params.clear()
        b_free = MockBridge(charge_status=0, eyes_val=1.0)
        b_free._enter_video_power_save()
        self.assertTrue(b_free._idle_power_save)
        self.assertEqual(b_free._saved_eyes, 1.0)
        self.assertEqual(len(sent_params), 2)  # IR off + display off


if __name__ == "__main__":
    unittest.main()
