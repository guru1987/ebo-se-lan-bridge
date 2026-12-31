"""POST /turn: turn the EBO by a measured angle (closed loop).

IMPORTANT — PERMANENT DEPLOYMENT CONSTRAINT (DO NOT VIOLATE):
OVERHEAD CAMERA AND PIXEL 3 ARE NOT PERMANENT INFRASTRUCTURE.
THE LAB ARENA IS NOT A PERMANENT ENVIRONMENT.
IN REAL DEPLOYMENT, ROBOTS MOVE AUTONOMOUSLY ACROSS AN APARTMENT USING ONLY THEIR OWN ONBOARD SENSORS (ONBOARD CAMERA, ONBOARD DEPTH, IMU, ULTRASONIC, ODOMETRY), WITHOUT OVERHEAD CAMERA AND WITHOUT PIXEL 3.
OVERHEAD CAMERA AND PIXEL 3 ARE STRICTLY TEMPORARY CALIBRATION AND TESTING HELPERS ONLY — NEVER REQUIRED RUNTIME DEPENDENCIES AND NEVER TO BE BUILT INTO PERMANENT NAVIGATION OR WORLD-MAP FEATURES.

The EBO firmware cannot turn by an arbitrary angle on command. Measured from above at 446 fps
(tools/turncal, runs 1-8): a turn pulse either ends as a short "blip" (~7-27 deg, never full speed)
or as a full turn (right ~50 deg +-10, left ~61 deg +-4 on bare floor), pulses of 0.12-0.18 s are a
coin flip between the two, and very short pulses are sometimes lost. Timing alone therefore cannot
hit an angle.

So /turn closes the loop with the robot's own camera: grab a still frame, send ONE pulse, wait until
the picture is still again, measure the yaw between the two still frames (tools/ebo_turn_vision.py,
~1 deg while the views overlap), add it up, and choose the next pulse from what is left:
  remaining >= the side's full-turn threshold -> full pulse; otherwise a blip;
  stop when within tolerance, or when no pulse is expected to improve the error, or after max_pulses.
Nominal pulse sizes adapt to what this run actually measures. If a single registration fails (turn
too large for the overlap), the frames recorded during the motion are chained; if that fails too,
the pulse counts with its nominal size and the result is marked "uncertain".
Every pulse goes through the bridge's normal move path (dock guard, warm-up from idle, 20 ms frames).
Sign: + = right (clockwise seen from above), like rx.

This module has no numpy/OpenCV dependency: the vision runs in a helper process (VisionClient).
"""
import json
import math
import os
import subprocess
import threading
import time

DEFAULTS = {
    # Calibrated 2026-12-02 live on laminate floor (control-speed=14, overhead ruler):
    # rx=0.6 at 0.10-0.20s was below stiction (0 deg x10); rx=1.0 gives clean on-the-spot turns (<4.4 mm shift):
    # right 0.20s=+14.7 deg, 0.30s=+50.6 deg; left 0.14s=-5.4 deg, 0.20s=-29.2 deg, 0.30s=-55.8 deg.
    "rx": 1.0,
    # pulse seconds per kind and side; nominal |deg| they usually give (adapted during a run)
    # Calibrated live 2026-12-31 on laminate (control-speed=14, rx=+-1.0, Frank camera + strip_ncc):
    #   0.15s -> 7.9R / 8.5L, 0.20s -> 36.1R / 39.1L, 0.25s -> 71.8R / 69.0L  (<4mm shift!).
    # Exact deadtime + slope model: deg(t) ~= 600 * (t - 0.137). Capping every pulse <= 0.23s (~55 deg)
    # keeps EVERY pulse cleanly inside strip_ncc's high-overlap zone (never hitting the 73-78 deg cliff).
    "dur": {"blip": {"right": 0.14, "left": 0.14}, "full": {"right": 0.22, "left": 0.22}},
    "nominal": {"blip": {"right": 10.0, "left": 10.5}, "full": {"right": 50.0, "left": 51.0}},
    "deg_per_s": 225.0,
    "pulse_dead_s": 0.137,
    "pulse_slope_dps": 600.0,
    "adaptive_pulse": True,
    "adaptive_min_dur": 0.145,
    "adaptive_max_dur": 0.23,
    "adaptive_min_rem_deg": 18.0,
    # Blank-wall detection & chunked calibrated timed fallback (rx=1.0, <=0.22s chunks = ~50 deg on-the-spot,
    # waiting for full stream latency before re-checking vision so motion never leaks into the next pulse)
    "blank_wall_ncc": 0.96,
    "blank_wall_std_luma": 14.0,
    "blank_wall_high_texture_std": 22.0,
    "blank_wall_free_m": 0.25,
    "blank_wall_rx": 1.0,
    "blank_wall_min_dur": 0.145,
    "blank_wall_chunk_dur": 0.22,
    "blank_wall_max_dur": 0.23,
    "blank_wall_pause_s": 0.20,
    "blank_wall_settle_s": 2.0,
    "wake_exposure_wait_s": 1.5,
    # Electrical stall awareness: distinguish real physical wheel jam (high ΔI) from blank wall
    "stall_delta_a": 0.35,
    "motor_spin_min_delta_a": 0.05,
    "blip_min": {"right": 6.0, "left": 5.0},   # smallest blip seen (deg); a blip is only tried if
                                               # some outcome could land within the tolerance
    "full_min_frac": 0.8,       # use a full pulse when remaining >= 0.8 x the side's nominal full turn
    "blip_step": 0.02,          # a lost blip (< lost_deg) lengthens that side's blip by this much,
                                # a blip that became a full turn shortens it by this much
    "blip_max": 0.22,
    "blip_min_dur": 0.11,       # allow shortening down to 0.11 s to prevent 35-deg coin-flip reversals
    "lost_deg": 2.0,
    "stall_pulses": {"full": 2, "blip": 3},   # consecutive <lost_deg pulses -> abort immediately ("stalled")
    "max_flips": 2,             # max left/right overshoot reversals before stopping oscillation
    "settle_s": 0.45,           # legacy fixed wait (settle_mode "still" only)
    "still_wait_s": 3.0,
    # settle detection (live 2026-10-04: the robot stream lags 0.3-1.5 s after a wake, so a fixed wait
    # measured frames from BEFORE the motion and every pulse was counted one pulse late).
    # Tuned 2026-12-09: tighter settle windows keep ~2-3 s total turns while distinct_only +
    # plausibility still reject pre-motion and frozen-stream frames.
    "settle_mode": "settle",    # "settle" (wait until the picture moved and is still again) | "still"
    "settle_min_s": 0.35,       # never accept an after-frame earlier than END + this
    "settle_max_s": 3.0,        # give up (uncertain) when not settled by END + this
    "no_motion_s": 1.0,         # no change seen until END + this -> the pulse was lost (0 deg) ...
    "no_motion_full_s": 1.4,    # ... for a FULL pulse (rarely lost; scaled up with recent stream latency)
    "stable_n": 3,              # settled = >= stable_n consecutive still DISTINCT frames ...
    "stable_s": 0.25,           # ... spanning >= stable_s, all newer than END and than the first change
    "distinct_only": True,      # frames that repeat the previous one (same content, or arriving < dup_gap_s
    "dup_gap_s": 0.012,         # after it: decoder repeats / bursts after a stall) are no evidence of rest
    "plaus_min_deg": {"full": 30.0, "blip": 3.0},   # a pulse that reads smaller than this is "not
    "plaus_hold_s": 1.0,        # settled yet" unless it stays that small until END + plaus_hold_s
    "start_still_s": 0.25,      # before the first pulse: the picture must be still this long ...
    "start_still_n": 3,         # ... over at least this many distinct frames (no leftover motion)
    "start_wait_s": 4.0,        # ... waiting at most this long for it
    "high_latency_s": 1.0,      # log a warning when the stream lags more than this (and keep going)
    "wrong_way_deg": 4.0,       # a pulse that turns the other way by more than this aborts the turn
    "direct_max_deg": 65.0,     # re-measure the total against the start frame while within this
    "direct_agree_deg": 25.0,
    "parallax": True,           # correct each measured yaw for the camera sitting cam_offset_m in front of
    "cam_offset_m": 0.048,      # the turning centre (near objects shift more than the robot turns)
    "strip_half_deg": 50.0,     # the vision strip spans +/- this azimuth (tools/ebo_turn_vision.py AZ)
    "range_min_m": 0.25,        # clamp depth-sector ranges (nearest obstacle per sector) to this ...
    "range_far_m": 10.0,        # ... and treat non-obstacle sectors as this far (~pure rotation)
    "lat_unknown_s": 0.9,       # stream latency assumed before any was measured (fresh bridge start)
}


def load_config(path=None):
    cfg = json.loads(json.dumps(DEFAULTS))
    env_dps = os.environ.get("EBO_TURN_DEG_PER_S", "").strip()
    if env_dps:
        try:
            v = float(env_dps)
            if math.isfinite(v) and v > 0:
                cfg["deg_per_s"] = max(40.0, min(300.0, v))
        except ValueError:
            pass
    path = path or os.environ.get("EBO_TURN_CONFIG")
    if path and os.path.exists(path):
        with open(path) as fh:
            user = json.load(fh)
        for k, v in user.items():
            if isinstance(v, dict) and isinstance(cfg.get(k), dict):
                for k2, v2 in v.items():
                    if isinstance(v2, dict):
                        cfg[k].setdefault(k2, {}).update(v2)
                    else:
                        cfg[k][k2] = v2
            else:
                cfg[k] = v
    return cfg


def _pulse_est_deg(dur, slope_dps=None, cfg=None):
    """Calibrated angle (deg) produced by an rx=+-1.0 pulse of duration `dur` s using the live
    deadtime+slope model: deg = max(4.0, (dur - dead_s) * slope_dps)."""
    cfg = cfg or DEFAULTS
    dead = float(cfg.get("pulse_dead_s", 0.137))
    slope = max(250.0, min(900.0, float(slope_dps or cfg.get("pulse_slope_dps", 600.0))))
    return max(4.0, (float(dur) - dead) * slope)


def adaptive_pulse_duration(rem_deg, slope_dps, cfg=None):
    """Adaptive pulse duration (s) using deadtime+slope model, clamped safely to [0.145, 0.23] s
    so every single pulse turns <=~55 deg inside vision overlap with <4mm drift."""
    cfg = cfg or DEFAULTS
    dead = float(cfg.get("pulse_dead_s", 0.137))
    slope = max(250.0, min(900.0, float(slope_dps or cfg.get("pulse_slope_dps", 600.0))))
    lo = float(cfg.get("adaptive_min_dur", 0.145))
    hi = float(cfg.get("adaptive_max_dur", 0.23))
    return round(max(lo, min(hi, dead + abs(float(rem_deg)) / slope)), 3)


def blank_wall_timed_duration(rem_deg, slope_dps, cfg=None):
    """Single blank-wall timed chunk duration (s) clamped to [blank_wall_min_dur, blank_wall_chunk_dur]."""
    cfg = cfg or DEFAULTS
    dead = float(cfg.get("pulse_dead_s", 0.137))
    slope = max(250.0, min(900.0, float(slope_dps or cfg.get("pulse_slope_dps", 600.0))))
    lo = float(cfg.get("blank_wall_min_dur", 0.145))
    hi = float(cfg.get("blank_wall_chunk_dur", cfg.get("blank_wall_max_dur", 0.22)))
    return round(max(lo, min(hi, dead + abs(float(rem_deg)) / slope)), 3)


def run_timed_turn(target, tol, pulse, cfg=None, log=print, stopped=None, method="camera_unavailable_timed"):
    """Pure chunked timed fallback (rx=+-1.0, <=0.22s on-the-spot chunks) when camera/vision is unavailable.
    Never blocks an in-place turn just because the camera is covered or offline."""
    cfg = cfg or load_config()
    eff_slope = max(250.0, min(900.0, float(cfg.get("pulse_slope_dps", 600.0))))
    rx_mag = float(cfg.get("blank_wall_rx", 1.0))
    pause_s = float(cfg.get("blank_wall_pause_s", 0.20))
    pulses, total, stalled = [], 0.0, False
    for _ in range(12):
        if stopped and stopped():
            return {"ok": False, "target_deg": target, "turned_deg": round(total, 1),
                    "error_deg": round(total - target, 1), "tol_deg": tol, "pulses": pulses,
                    "uncertain": True, "blank_wall_fallback": True, "method": method, "reason": "stopped by /stop"}
        rem = target - total
        if abs(rem) <= tol:
            break
        sign = 1 if rem > 0 else -1
        dur = blank_wall_timed_duration(rem, eff_slope, cfg)
        ok2, info2, _ = pulse(sign * rx_mag, dur)
        elec2, di2, why2 = is_electrical_stall(info2, cfg)
        if elec2 or (not ok2 and isinstance(info2, dict) and info2.get("stopped_by_stall")):
            stalled = True
            p2 = {"kind": "blank_wall_timed", "rx": sign * rx_mag, "dur": dur, "measured_deg": 0.0,
                  "method": "electrical_stall", "stopped_by_stall": True}
            if di2 is not None:
                p2["delta_current_a"] = round(di2, 3)
            pulses.append(p2)
            log(f"[turn] timed turn aborted by electrical stall: {why2}")
            return {"ok": False, "target_deg": target, "turned_deg": round(total, 1),
                    "error_deg": round(total - target, 1), "tol_deg": tol, "pulses": pulses,
                    "uncertain": True, "stalled": True, "method": "electrical_stall", "reason": f"stalled: {why2}"}
        if not ok2:
            return {"ok": False, "target_deg": target, "turned_deg": round(total, 1),
                    "error_deg": round(total - target, 1), "tol_deg": tol, "pulses": pulses,
                    "uncertain": True, "method": method, "reason": "pulse refused: " + str(info2.get("reason") or info2)}
        est = sign * _pulse_est_deg(dur, eff_slope, cfg)
        total += est
        p2 = {"kind": "blank_wall_timed", "rx": sign * rx_mag, "dur": dur,
              "measured_deg": round(est, 1), "estimated_deg": round(est, 1), "method": method}
        if di2 is not None:
            p2["delta_current_a"] = round(di2, 3)
        pulses.append(p2)
        log(f"[turn] {method}: chunk rx={sign * rx_mag:+.2f} {dur:.2f}s -> est {est:+.1f} deg (total {total:+.1f})")
        if abs(target - total) > tol and pause_s > 0:
            time.sleep(pause_s)
    return {"ok": not stalled, "target_deg": target, "turned_deg": round(total, 1),
            "error_deg": round(total - target, 1), "tol_deg": tol, "pulses": pulses,
            "uncertain": True, "blank_wall_fallback": True, "method": method, "reason": method}


def _extract_delta_current_a(info):
    """Extract numeric motor current delta ΔI (A) from pulse info dict, if reported."""
    if not isinstance(info, dict):
        return None
    for k in ("delta_current_a", "peak_delta_current_a"):
        v = info.get(k)
        if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(float(v)):
            return float(v)
    return None


def is_electrical_stall(info, cfg=None):
    """True when pulse info reports a real physical wheel jam (high motor current ΔI spike)."""
    cfg = cfg or DEFAULTS
    if not isinstance(info, dict):
        return False, None, None
    delta_i = _extract_delta_current_a(info)
    thr = float(cfg.get("stall_delta_a", 0.35))
    if info.get("stopped_by_stall") or info.get("electrical_stall"):
        why = str(info.get("reason") or (
            f"electrical stall: ΔI +{delta_i:.2f} A >= {thr:.2f} A" if delta_i is not None else "electrical stall"
        ))
        return True, delta_i, why
    if delta_i is not None and delta_i >= thr:
        return True, delta_i, f"electrical stall: ΔI +{delta_i:.2f} A >= {thr:.2f} A"
    return False, delta_i, None


def _extract_std_luma(*objs):
    """Return the lowest finite std_luma reported across frame / yaw / depth dicts, else None."""
    vals = []
    for obj in objs:
        if not isinstance(obj, dict):
            continue
        v = obj.get("std_luma")
        if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(float(v)):
            vals.append(float(v))
    return min(vals) if vals else None


def detect_blank_wall(m=None, st=None, ref=None, depth_meta=None, cfg=None):
    """Detect a blank/featureless white wall (never a real electrical jam; caller checks stall first).

    Triggers when:
      - frame luma variance is featureless (std_luma < 14.0), OR
      - depth reports a close featureless/blocked wall (view_blocked with free_ahead_m <= 0.25 or None), OR
      - vision pulse returns moved == True with |measured_deg| < lost_deg (2.0), OR
      - vision pulse returns ncc >= 0.96 AND |measured_deg| < lost_deg (2.0) (unless std_luma clearly
        proves a high-texture scene >= 22.0).
    Returns (is_blank: bool, trigger_reason: str | None)."""
    cfg = cfg or DEFAULTS
    std_thr = float(cfg.get("blank_wall_std_luma", 14.0))
    hi_tex_thr = float(cfg.get("blank_wall_high_texture_std", 22.0))
    ncc_thr = float(cfg.get("blank_wall_ncc", 0.96))
    lost_deg = float(cfg.get("lost_deg", 2.0))
    free_thr = float(cfg.get("blank_wall_free_m", 0.25))

    std_luma = _extract_std_luma(m, st, ref, depth_meta)
    low_texture = std_luma is not None and std_luma < std_thr
    high_texture = std_luma is not None and std_luma >= hi_tex_thr

    depth_blank = False
    if isinstance(depth_meta, dict) and depth_meta.get("view_blocked"):
        free = depth_meta.get("free_ahead_m")
        if free is None or (isinstance(free, (int, float)) and not isinstance(free, bool) and float(free) <= free_thr):
            depth_blank = True

    if m is None:
        if low_texture:
            return True, f"low_texture (std_luma={std_luma:.1f})"
        if depth_blank:
            return True, "depth_view_blocked"
        return False, None

    if not m.get("ok"):
        if low_texture:
            return True, f"low_texture (std_luma={std_luma:.1f})"
        if depth_blank:
            return True, "depth_view_blocked"
        return False, None

    deg_raw = m.get("deg")
    deg = float(deg_raw) if isinstance(deg_raw, (int, float)) and not isinstance(deg_raw, bool) else 0.0
    ncc_raw = m.get("ncc")
    ncc = float(ncc_raw) if isinstance(ncc_raw, (int, float)) and not isinstance(ncc_raw, bool) else None
    small_deg = abs(deg) < lost_deg
    ncc_flat = ncc is not None and ncc >= ncc_thr and small_deg
    moved_zero = isinstance(st, dict) and bool(st.get("moved")) and small_deg

    if low_texture and small_deg:
        return True, f"low_texture (std_luma={std_luma:.1f})"
    if depth_blank and small_deg:
        return True, "depth_view_blocked"
    if moved_zero and not high_texture and (low_texture or depth_blank or (ncc is not None and ncc >= ncc_thr)):
        return True, "moved_zero_deg"
    if ncc_flat and not high_texture:
        return True, f"high_ncc_zero_deg (ncc={ncc:.3f})"
    return False, None


def _bearing_after(beta, d, theta, r):
    """Point at bearing beta (rad, + = right) and range d (m) from a camera r m in front of the turning
    centre; the robot turns by theta (rad, + = right). -> the point's bearing in the new camera view."""
    px, py = d * math.sin(beta), r + d * math.cos(beta)
    c, s_ = math.cos(theta), math.sin(theta)
    vx, vy = px - r * s_, py - r * c
    return math.atan2(vx * c - vy * s_, vx * s_ + vy * c)


def _range_at(beta_deg, sectors, cfg):
    best = min(sectors, key=lambda x: abs(x[0] - beta_deg))
    m, kind = float(best[1]), (best[2] if len(best) > 2 else "obstacle")
    if kind != "obstacle":
        return cfg["range_far_m"]
    return min(cfg["range_far_m"], max(cfg["range_min_m"], m))


def apparent_yaw(theta_deg, sectors, cfg):
    """What the strip registration reads for a true turn theta_deg: mean column shift over the strip
    overlap, each column shifted by the exact 2-D geometry for its depth-sector range."""
    half, r = cfg["strip_half_deg"], cfg["cam_offset_m"]
    lo, hi = (-half + theta_deg, half) if theta_deg >= 0 else (-half, half + theta_deg)
    if hi - lo < 2.0 or not sectors:
        return theta_deg
    n, th, acc = 41, math.radians(theta_deg), 0.0
    for i in range(n):
        b = lo + (hi - lo) * i / (n - 1)
        br = math.radians(b)
        acc += b - math.degrees(_bearing_after(br, _range_at(b, sectors, cfg), th, r))
    return acc / n


def parallax_true_yaw(meas_deg, sectors, cfg):
    """Invert apparent_yaw: the true turn that reads as meas_deg (bisection; parallax only enlarges)."""
    if not cfg.get("parallax") or not sectors or abs(meas_deg) < 0.5:
        return meas_deg
    lo, hi = 0.0, meas_deg
    if (apparent_yaw(hi, sectors, cfg) - meas_deg) * (1 if meas_deg > 0 else -1) < 0:
        return meas_deg            # outside the model's range: leave it
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if (apparent_yaw(mid, sectors, cfg) - meas_deg) * (1 if meas_deg > 0 else -1) < 0:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def settle_pick(frames, now, t_start, t_end, cfg):
    """Decide whether the picture after a pulse has settled.

    frames: list of (t, changed, still) sorted by t, all with t > t_start, where `changed` = the frame
    differs from the before-frame (the robot has visibly turned) and `still` = it does not differ from
    the previous frame. Returns (state, index, info): state "ok" -> frames[index] is the after-frame;
    "wait" -> ask again later; "timeout" -> give up. info has t_change (first changed frame or None)
    and moved (bool)."""
    t_change = next((t for t, ch, _ in frames if ch), None)
    info = {"t_change": t_change, "moved": t_change is not None}
    if now < t_end + cfg["settle_min_s"]:
        return "wait", None, info
    t_from = max(t_end, t_change) if t_change is not None else t_end
    cand = [i for i, (t, _, _) in enumerate(frames) if t > t_from]
    # newest run of consecutive still frames
    run = []
    for i in reversed(cand):
        if frames[i][2]:
            run.insert(0, i)
        else:
            break
    if len(run) >= cfg["stable_n"] and frames[run[-1]][0] - frames[run[0]][0] >= cfg["stable_s"]:
        if t_change is not None:
            return "ok", run[-1], info
        if now >= t_end + cfg["no_motion_s"]:
            return "ok", run[-1], info     # nothing moved: the pulse was lost
    if now >= t_end + cfg["settle_max_s"]:
        return "timeout", None, info
    return "wait", None, info


def plausible(deg, kind, t_cand, t_end, cfg):
    """Is a settled measurement believable? A full pulse that reads < plaus_min_deg["full"] (or a blip
    < plaus_min_deg["blip"]) most likely means the motion has not reached the stream yet - keep waiting
    unless the picture has stayed like that until END + plaus_hold_s (then it really was small/lost)."""
    lim = float((cfg.get("plaus_min_deg") or {}).get(kind, 0.0))
    if abs(deg) >= lim:
        return True
    return t_cand - t_end >= float(cfg.get("plaus_hold_s", 0.0))


def distinct_frames(frames, same, gap):
    """Drop frames that are no new evidence: arriving < gap s after the previously kept one (burst after a
    stall) or `same` as it (decoder repeat). frames: [(t, payload)]; same(a, b) -> bool on payloads."""
    out = []
    for t, x in frames:
        if out and (t - out[-1][0] < gap or same(out[-1][1], x)):
            continue
        out.append((t, x))
    return out


# Stream latency seen recently (seconds from pulse END to the first visible change), kept across /turn calls:
# the no-motion and plausibility windows scale with it, so a stream that lags 1.5 s is not mistaken for a
# lost pulse whose motion then leaks into the next measurement.
RECENT_LAT = []


def note_latency(lat_end):
    if lat_end is not None and lat_end >= 0:
        RECENT_LAT.append(float(lat_end))
        del RECENT_LAT[:-10]


def latency_estimate():
    return max(RECENT_LAT[-5:]) if RECENT_LAT else 0.0


class TurnError(Exception):
    pass


def run_turn(target, tol, max_pulses, pulse, vision, cfg=None, log=print, depth=None, stopped=None, depth_meta=None):
    """pulse(rx, seconds) -> (ok, info, t_end) where t_end = time.monotonic() after the last frame.
    vision: object with still(after, max_wait) / yaw(a, b) / chain(a, b, t0, t1) returning dicts.
    stopped (optional): () -> bool; checked before/after each pulse so /stop aborts immediately.
    depth_meta (optional): () -> dict|None with view_blocked / free_ahead_m / std_luma from non-holding depth.
    Returns the /turn result dict."""
    cfg = cfg or load_config()
    nom = json.loads(json.dumps(cfg["nominal"]))
    bmin = dict(cfg["blip_min"])
    dur = json.loads(json.dumps(cfg["dur"]))
    eff_slope = max(250.0, min(900.0, float(cfg.get("pulse_slope_dps", 600.0))))
    pulses, total, uncertain = [], 0.0, False
    prev_side, flips, consec_lost = None, 0, 0
    stalled = False
    blank_wall_fallback = False
    turn_method = None

    def result(ok, reason):
        out = {"ok": bool(ok), "target_deg": target, "turned_deg": round(total, 1),
               "error_deg": round(total - target, 1), "tol_deg": tol, "pulses": pulses,
               "uncertain": uncertain, "reason": reason, "blip_dur": dict(dur["blip"])}
        if stalled:
            out["stalled"] = True
        if blank_wall_fallback:
            out["blank_wall_fallback"] = True
        if turn_method is not None:
            out["method"] = turn_method
        return out

    ref = vision.still(time.monotonic(), cfg["start_wait_s"], cfg["start_still_s"], cfg["start_still_n"])
    if not ref.get("ok"):
        log(f"[turn] no initial vision frame ({ref.get('reason')}); falling back to chunked timed turn")
        return run_timed_turn(target, tol, pulse, cfg=cfg, log=log, stopped=stopped,
                              method="camera_unavailable_timed")
    # Cold-wake guard: right after waking video from idle, the first 0.5-1.5 s can be dark/unexposed
    # (std_luma < 14). Wait briefly for auto-exposure to settle before ever declaring a blank wall!
    ref_std = _extract_std_luma(ref)
    wake_wait = float(cfg.get("wake_exposure_wait_s", 1.5))
    if ref_std is not None and ref_std < float(cfg.get("blank_wall_std_luma", 14.0)) and wake_wait > 0:
        t_exp = time.monotonic() + wake_wait
        while time.monotonic() < t_exp:
            if stopped and stopped():
                return result(False, "stopped by /stop")
            time.sleep(0.35)
            ref2 = vision.still(time.monotonic() - 0.1, 1.0, cfg["start_still_s"], cfg["start_still_n"])
            if ref2.get("ok"):
                ref = ref2
                s2 = _extract_std_luma(ref2)
                if s2 is not None and s2 >= float(cfg.get("blank_wall_std_luma", 14.0)):
                    log(f"[turn] camera exposure settled (std_luma {ref_std:.1f} -> {s2:.1f})")
                    break
    ref_id = start_id = ref["id"]

    if abs(target) <= tol:
        return result(True, "within tolerance")

    def read_depth():
        secs, meta = None, None
        if depth is not None and (cfg.get("parallax") or depth_meta is None):
            try:
                raw = depth()
            except Exception as e:      # depth is optional: no correction rather than no turn
                log(f"[turn] depth unavailable ({e}); no parallax correction")
                raw = None
            if isinstance(raw, dict):
                secs = raw.get("sectors") if cfg.get("parallax") else None
                meta = {k: v for k, v in raw.items() if k != "sectors"}
            elif isinstance(raw, list):
                if cfg.get("parallax"):
                    secs = raw
                if raw and all(len(x) > 2 and x[2] == "blocked" for x in raw):
                    meta = {"view_blocked": True, "free_ahead_m": 0.0}
        if depth_meta is not None:
            try:
                dm = depth_meta()
                if isinstance(dm, dict):
                    meta = {**(meta or {}), **dm}
            except Exception:
                pass
        return secs, meta

    def blank_wall_step(rem_deg, trigger, log_prefix="blank wall"):
        """Execute ONE clean <=0.30s on-the-spot chunk (rx=+-1.0) past a blank wall, then re-sample vision
        so closed-loop vision immediately resumes as soon as EBO turns away from the white wall.
        Returns (res_or_None, texture_recovered: bool)."""
        nonlocal total, uncertain, stalled, blank_wall_fallback, turn_method, ref, ref_id, ref_sec, ref_dmeta
        uncertain = True
        blank_wall_fallback = True
        turn_method = "blank_wall_timed"
        if abs(rem_deg) <= tol:
            log(f"[turn] {log_prefix} ({trigger}): target covered (est total {total:+.1f} deg)")
            return result(True, "blank_wall_timed_fallback"), False
        fb_sign = 1 if rem_deg > 0 else -1
        fb_rx = fb_sign * float(cfg.get("blank_wall_rx", 1.0))
        fb_dur = blank_wall_timed_duration(rem_deg, eff_slope, cfg)
        t_start2 = time.monotonic()
        ok2, info2, t_end2 = pulse(fb_rx, fb_dur)
        if stopped and stopped():
            return result(False, "stopped by /stop"), False
        elec2, di2, why2 = is_electrical_stall(info2, cfg)
        if elec2 or (not ok2 and isinstance(info2, dict) and info2.get("stopped_by_stall")):
            stalled = True
            p2 = {"kind": "blank_wall_timed", "rx": fb_rx, "dur": fb_dur, "measured_deg": 0.0,
                  "method": "electrical_stall", "stopped_by_stall": True}
            if di2 is not None:
                p2["delta_current_a"] = round(di2, 3)
            pulses.append(p2)
            log(f"[turn] blank-wall chunk aborted by electrical stall: {why2}")
            return result(False, f"stalled: {why2}"), False
        if not ok2:
            return result(False, "pulse refused: " + str(info2.get("reason") or info2)), False
        fb_deg = fb_sign * _pulse_est_deg(fb_dur, eff_slope, cfg)
        total += fb_deg
        p2 = {"kind": "blank_wall_timed", "rx": fb_rx, "dur": fb_dur,
              "measured_deg": round(fb_deg, 1), "estimated_deg": round(fb_deg, 1),
              "method": "blank_wall_timed", "blank_wall": True, "blank_wall_trigger": trigger}
        if di2 is not None:
            p2["delta_current_a"] = round(di2, 3)
        pulses.append(p2)
        log(f"[turn] {log_prefix} ({trigger}): chunk rx={fb_rx:+.2f} {fb_dur:.2f}s -> est {fb_deg:+.1f} deg (total {total:+.1f})")
        if abs(target - total) <= tol:
            return result(True, "blank_wall_timed_fallback"), False
        # Wait past FULL stream latency before capturing the post-chunk frame so leftover motion
        # from this chunk NEVER leaks into the next vision-measured pulse!
        lat_wait = max(float(cfg.get("blank_wall_settle_s", 2.0)),
                       (latency_estimate() or float(cfg.get("lat_unknown_s", 0.9))) + 0.6)
        st_after = vision.still(t_end2 + lat_wait, 2.5, cfg["start_still_s"], cfg["start_still_n"])
        if st_after.get("ok"):
            ref = st_after
            ref_id = st_after["id"]
            ref_sec, ref_dmeta = read_depth()
            still_bw, _ = detect_blank_wall(m=None, st=st_after, ref=ref, depth_meta=ref_dmeta, cfg=cfg)
            if not still_bw:
                log(f"[turn] texture recovered after blank-wall chunk (std_luma={st_after.get('std_luma')}); resuming vision closed-loop")
                return None, True
        else:
            pause_s = float(cfg.get("blank_wall_pause_s", 0.20))
            if pause_s > 0:
                time.sleep(pause_s)
        return None, False

    def finish_blank_wall(rem_deg, trigger, log_prefix="blank wall"):
        """Run <=0.30s blank-wall chunks until target covered OR vision texture returns."""
        for _ in range(max(1, max_pulses - len(pulses) + 2)):
            res_bw, recovered = blank_wall_step(target - total, trigger, log_prefix=log_prefix)
            if res_bw is not None:
                return res_bw
            if recovered:
                return None
        return result(abs(target - total) <= tol, "blank_wall_timed_fallback")

    start_sec, start_dmeta = read_depth()
    ref_sec, ref_dmeta = start_sec, start_dmeta

    # Pre-pulse blank-wall check: step off blank wall in <=0.30s chunks, re-engaging vision as soon as texture appears
    pre_bw, pre_bw_why = detect_blank_wall(m=None, st=None, ref=ref, depth_meta=start_dmeta, cfg=cfg)
    if pre_bw:
        if stopped and stopped():
            return result(False, "stopped by /stop")
        res_pre = finish_blank_wall(target - total, pre_bw_why, log_prefix="pre-pulse blank wall")
        if res_pre is not None:
            return res_pre

    for n in range(max_pulses):
        if stopped and stopped():
            return result(False, "stopped by /stop")
        rem = target - total
        if abs(rem) <= tol:
            return result(True, "within tolerance")
        side = "right" if rem > 0 else "left"
        sign = 1 if rem > 0 else -1
        if prev_side is not None and side != prev_side:
            flips += 1
        use_adaptive = (bool(cfg.get("adaptive_pulse", True)) and flips == 0
                        and abs(rem) >= float(cfg.get("adaptive_min_rem_deg", 25.0)))
        if use_adaptive:
            kind = "full"
            secs = adaptive_pulse_duration(rem, eff_slope, cfg)
            expect = _pulse_est_deg(secs, eff_slope, cfg)
        else:
            kind = "full" if abs(rem) >= cfg["full_min_frac"] * nom["full"][side] else "blip"
            expect = nom[kind][side]
            secs = dur[kind][side]
        max_flips = int(cfg.get("max_flips", 2))
        if flips > max_flips:
            return result(False, f"oscillation damped after {max_flips} reversals (rem {rem:+.1f} deg)")
        if flips >= 1 and kind == "blip" and abs(rem) < 0.45 * nom["blip"][side]:
            return result(False, f"best achievable without oscillation (rem {rem:+.1f} deg, blip ~{nom['blip'][side]:.0f} deg)")
        if kind == "blip" and abs(rem) + tol < bmin[side]:
            # even the smallest blip seen would overshoot beyond the tolerance
            return result(False, f"cannot refine further (smallest {side} pulse ~{bmin[side]:.0f} deg)")
        if flips >= 1 and kind == "blip":
            secs = max(cfg["blip_min_dur"], round(secs - cfg["blip_step"], 3))
        prev_side = side
        t_start = time.monotonic()
        ok, info, t_end = pulse(sign * cfg["rx"], secs)
        if stopped and stopped():
            return result(False, "stopped by /stop")
        # Electrical stall ALWAYS takes priority over blank-wall fallback (real physical wheel jam -> fail closed!)
        elec_stall, delta_i, stall_why = is_electrical_stall(info, cfg)
        if elec_stall:
            stalled = True
            p_st = {"kind": kind, "rx": sign * cfg["rx"], "dur": secs, "measured_deg": 0.0,
                    "method": "electrical_stall", "stopped_by_stall": True}
            if delta_i is not None:
                p_st["delta_current_a"] = round(delta_i, 3)
            pulses.append(p_st)
            log(f"[turn] pulse {n + 1}: electrical stall ({stall_why}) - aborted")
            return result(False, f"stalled: {stall_why}")
        if not ok:
            return result(False, "pulse refused: " + str(info.get("reason") or info))
        if cfg.get("settle_mode", "settle") == "settle" and hasattr(vision, "settle"):
            fresh = not RECENT_LAT
            lat = latency_estimate() if not fresh else cfg["lat_unknown_s"]
            ckind = dict(cfg, kind=kind)
            if use_adaptive:
                pmin = dict(cfg.get("plaus_min_deg") or {})
                pmin[kind] = min(float(pmin.get(kind, 30.0)), max(3.0, 0.45 * expect))
                ckind["plaus_min_deg"] = pmin
            if fresh:
                # fresh bridge start: keep settle_min bounded while no_motion_s still covers latency
                ckind["settle_min_s"] = max(cfg["settle_min_s"], min(lat, 0.55))
            nm = cfg.get("no_motion_full_s", cfg["no_motion_s"]) if kind == "full" else cfg["no_motion_s"]
            ckind["no_motion_s"] = max(nm, lat + (0.7 if kind == "full" else 0.5))
            ckind["plaus_hold_s"] = max(cfg["plaus_hold_s"], lat + 0.5)
            ckind["settle_max_s"] = max(cfg["settle_max_s"], ckind["no_motion_s"] + 1.0)
            st = vision.settle(ref_id, t_start, t_end, ckind)
            if st.get("ok") and st.get("moved"):
                note_latency(st.get("latency_end_s"))
            elif st.get("ok") and st.get("moved") is False:
                st_low_tex, _ = detect_blank_wall(m=None, st=st, ref=ref, depth_meta=ref_dmeta, cfg=cfg)
                if not st_low_tex:
                    # looks lost: confirm with a rest window (a late motion would still show up here)
                    hold = max(cfg["start_still_s"], min(lat, 1.0) + 0.3)
                    st2 = vision.still(time.monotonic(), hold + 2.5, hold, cfg["start_still_n"])
                    if st2.get("ok"):
                        m2 = vision.yaw(ref_id, st2["id"])
                        if m2.get("ok") and abs(float(m2["deg"])) >= cfg["lost_deg"]:
                            st = dict(st2, moved=True, late=True, settle_s=round(st2["t"] - t_end, 3))
                            log(f"[turn] pulse {n + 1}: motion arrived late ({float(m2['deg']):+.1f} deg)")
        else:
            st = vision.still(t_end + cfg["settle_s"], cfg["still_wait_s"])
        if not st.get("ok"):
            pulses.append({"kind": kind, "rx": sign * cfg["rx"], "dur": secs, "measured_deg": None,
                           "method": "none"})
            return result(False, "camera: " + st.get("reason", "no still frame after the pulse"))
        m = vision.yaw(ref_id, st["id"])
        m_raw = m
        method = "strip_ncc"
        if not m.get("ok"):
            # If the un-registered frame itself is featureless blank wall (and not just clipped by >73 deg turn),
            # avoid wasting chain/late retries; otherwise try chaining intermediate frames first.
            bw_fail, bw_fail_why = ((False, None) if m_raw.get("clipped")
                                    else detect_blank_wall(m=m_raw, st=st, ref=ref, depth_meta=ref_dmeta, cfg=cfg))
            if bw_fail:
                spin_ok = (bool(st.get("moved"))
                           or (delta_i is not None and delta_i >= float(cfg.get("motor_spin_min_delta_a", 0.05)))
                           or (delta_i is None and secs >= float(cfg.get("adaptive_min_dur", 0.15))))
                est_pulse = (sign * _pulse_est_deg(secs, eff_slope, cfg)) if spin_ok else 0.0
                p = {"kind": kind, "rx": sign * cfg["rx"], "dur": secs, "measured_deg": 0.0,
                     "estimated_deg": round(est_pulse, 1), "method": "blank_wall_timed",
                     "raw_method": "strip_ncc_failed", "blank_wall": True, "blank_wall_trigger": bw_fail_why}
                if m_raw.get("ncc") is not None:
                    p["ncc"] = m_raw.get("ncc")
                if delta_i is not None:
                    p["delta_current_a"] = round(delta_i, 3)
                pulses.append(p)
                total += est_pulse
                ref = st
                ref_id = st["id"]
                res_bw = finish_blank_wall(target - total, bw_fail_why)
                if res_bw is not None:
                    return res_bw
                continue
            c = vision.chain(ref_id, st["id"], t_start, st["t"])
            if c.get("ok"):
                m, method = c, "chain"
                uncertain = True       # chained frames tend to read short; corrected below if possible
            else:
                # unmeasured: wait for a rest (late motion included) and measure again
                hold = max(cfg["start_still_s"], min((latency_estimate() or cfg["lat_unknown_s"]), 1.0) + 0.3)
                st2 = vision.still(time.monotonic(), hold + 2.5, hold, cfg["start_still_n"])
                m2 = vision.yaw(ref_id, st2["id"]) if st2.get("ok") else {"ok": False}
                # Reject impossible opposite-sign late NCC matches (e.g. repeating wall texture matching
                # +72.6 deg on a left command) and fall back to timed nominal instead of aborting sideways.
                if m2.get("ok") and float(m2["deg"]) * sign >= -cfg["wrong_way_deg"]:
                    m, method, st = m2, "strip_ncc_late", st2
                else:
                    m, method = {"deg": sign * expect}, "nominal"
                    uncertain = True
        deg = float(m["deg"])
        raw = deg
        if method != "nominal":
            deg = parallax_true_yaw(raw, ref_sec, cfg)
        p = {"kind": kind, "rx": sign * cfg["rx"], "dur": secs, "measured_deg": round(deg, 1),
             "method": method}
        if use_adaptive:
            p["adaptive"] = True
        if method in ("strip_ncc", "strip_ncc_late"):
            p["ncc"] = m.get("ncc")
        if delta_i is not None:
            p["delta_current_a"] = round(delta_i, 3)
        if method != "nominal" and abs(deg - raw) >= 0.05:
            p["measured_raw_deg"] = round(raw, 1)
        for k in ("latency_s", "latency_end_s", "settle_s", "moved"):
            if st.get(k) is not None:
                p[k] = st[k]
        # Post-pulse blank-wall detection (no electrical stall, featureless wall / high-NCC zero-deg / moved-zero)
        if method != "nominal":
            is_bw, bw_why = detect_blank_wall(m=m, st=st, ref=ref, depth_meta=ref_dmeta, cfg=cfg)
            if is_bw:
                spin_ok = (bool(st.get("moved"))
                           or (delta_i is not None and delta_i >= float(cfg.get("motor_spin_min_delta_a", 0.05)))
                           or (delta_i is None and secs >= float(cfg.get("adaptive_min_dur", 0.15))))
                est_pulse = (sign * _pulse_est_deg(secs, eff_slope, cfg)) if spin_ok else 0.0
                p["raw_method"] = method
                p["method"] = "blank_wall_timed"
                p["blank_wall"] = True
                p["blank_wall_trigger"] = bw_why
                p["estimated_deg"] = round(est_pulse, 1)
                pulses.append(p)
                total += est_pulse
                ref = st
                ref_id = st["id"]
                log(f"[turn] pulse {n + 1}: blank wall detected ({bw_why}), est pulse {est_pulse:+.1f} deg")
                res_bw = finish_blank_wall(target - total, bw_why)
                if res_bw is not None:
                    return res_bw
                continue
        pulses.append(p)
        lat = (f" lat {st['latency_s']:.2f}s" if st.get("latency_s") is not None else " no motion") \
            if "moved" in st else ""
        set_s = f" settled {st['settle_s']:.2f}s after END" if st.get("settle_s") is not None else ""
        log(f"[turn] pulse {n + 1}: {kind} {side} {secs:.2f}s -> {deg:+.1f} deg ({method}){lat}{set_s}")
        if st.get("latency_end_s") is not None and st["latency_end_s"] > cfg["high_latency_s"]:
            log(f"[turn] note: high stream latency {st['latency_end_s']:.2f} s after END (continuing)")
        if deg * sign < -cfg["wrong_way_deg"]:
            # Reject impossible opposite-sign strip_ncc wall aliases (e.g. a wide right turn matching
            # -75 deg on a blank/repeating white wall): chain intermediate frames first to recover the
            # real turn angle, or fall back to calibrated nominal on large (>=35 deg) full-pulse flips.
            c_aa = (vision.chain(ref_id, st["id"], t_start, st["t"])
                    if (method == "strip_ncc" and hasattr(vision, "chain")) else {"ok": False})
            if c_aa.get("ok") and float(c_aa["deg"]) * sign > 0:
                deg = parallax_true_yaw(float(c_aa["deg"]), ref_sec, cfg)
                p["alias_raw_deg"] = p["measured_deg"]
                p["measured_deg"], p["method"] = round(deg, 1), "chain_anti_alias"
                uncertain = True
                log(f"[turn] pulse {n + 1}: rejected opposite-sign strip_ncc alias "
                    f"({p['alias_raw_deg']:+.1f} deg); chain -> {deg:+.1f} deg")
            elif (not c_aa.get("ok")) and method == "strip_ncc" and kind == "full" and abs(deg) >= 55.0:
                p["alias_raw_deg"] = p["measured_deg"]
                deg = sign * expect
                p["measured_deg"], p["method"] = round(deg, 1), "nominal_anti_alias"
                uncertain = True
                log(f"[turn] pulse {n + 1}: rejected impossible opposite-sign wall alias "
                    f"({p['alias_raw_deg']:+.1f} deg); nominal -> {deg:+.1f} deg")
            else:
                # re-measure once on a fresh still frame before believing it (a late frame can fake this)
                st2 = vision.still(time.monotonic(), cfg["start_wait_s"], cfg["start_still_s"],
                                   cfg["start_still_n"])
                m2 = vision.yaw(ref_id, st2["id"]) if st2.get("ok") else {"ok": False}
                if m2.get("ok") and float(m2["deg"]) * sign >= -cfg["wrong_way_deg"]:
                    deg = float(m2["deg"])
                    p["measured_deg"], p["remeasured"] = round(deg, 1), True
                    st = st2
                    log(f"[turn] pulse {n + 1}: re-measured {deg:+.1f} deg")
                else:
                    total += deg
                    return result(False, f"pulse turned the wrong way ({deg:+.1f} deg) - stopped")
        total += deg
        ref_id = st["id"]
        if abs(total) <= cfg["direct_max_deg"]:
            # while the start view still overlaps, measure the TOTAL directly against the first frame:
            # no accumulated error from earlier pulses (nor from a chained / nominal one)
            d = vision.yaw(start_id, st["id"])
            dd = parallax_true_yaw(float(d["deg"]), start_sec, cfg) if d.get("ok") else None
            if dd is not None and abs(dd - total) <= cfg["direct_agree_deg"]:
                total = dd
                p["total_direct_deg"] = round(total, 1)
                uncertain = False
        mag = abs(deg)
        if mag < cfg["lost_deg"] and method != "nominal":
            consec_lost += 1
            if kind == "blip":
                dur["blip"][side] = min(cfg["blip_max"], round(dur["blip"][side] + cfg["blip_step"], 3))
            stall_lim = int((cfg.get("stall_pulses") or {}).get(kind, 3 if kind == "blip" else 2))
            if stall_lim > 0 and consec_lost >= stall_lim:
                stalled = True
                return result(False, f"stalled: {consec_lost} consecutive {kind} pulses gave <{cfg['lost_deg']:.0f} deg")
        else:
            consec_lost = 0
            if kind == "blip" and method != "nominal" and \
                    mag >= 0.5 * (nom["blip"][side] + nom["full"][side]):
                # the blip came out as a full turn (coin-flip region): next blip on this side shorter
                dur["blip"][side] = max(cfg["blip_min_dur"], round(dur["blip"][side] - cfg["blip_step"], 3))
        if mag >= cfg["lost_deg"] and method != "nominal":
            # learn what this run's pulses really do (a blip that became a full turn says nothing
            # about blips: classify by size)
            k2 = "full" if mag >= 0.5 * (nom["blip"][side] + nom["full"][side]) else "blip"
            nom[k2][side] = round(0.5 * nom[k2][side] + 0.5 * mag, 1)
            if k2 == "blip":
                bmin[side] = min(bmin[side], mag)
            if secs > float(cfg.get("pulse_dead_s", 0.137)) + 0.015 and mag >= 10.0:
                obs_slope = mag / (secs - float(cfg.get("pulse_dead_s", 0.137)))
                eff_slope = max(250.0, min(900.0, 0.6 * eff_slope + 0.4 * obs_slope))
        if abs(target - total) > tol and (n + 1) < max_pulses:
            ref_sec, ref_dmeta = read_depth()
    rem = target - total
    return result(abs(rem) <= tol, "within tolerance" if abs(rem) <= tol else f"max_pulses ({max_pulses}) reached")


class VisionClient:
    """Runs tools/ebo_turn_vision.py --serve in a Python that has numpy + OpenCV; JSON lines over a pipe.
    Started on first use, stopped after `idle_s` without requests."""

    def __init__(self, python, script, url, lens, pitch_deg, idle_s=25.0):
        self.cmd = [python, script, "--serve"]
        self.url, self.lens, self.pitch = url, lens, pitch_deg
        self.idle_s = idle_s
        self.proc = None
        self.lock = threading.Lock()
        self.last = 0.0
        threading.Thread(target=self._idle_loop, daemon=True).start()

    @staticmethod
    def _reap(proc):
        if proc is None:
            return
        for pipe in (getattr(proc, "stdin", None), getattr(proc, "stdout", None)):
            if pipe is not None:
                try:
                    pipe.close()
                except Exception:
                    pass
        try:
            proc.wait(timeout=2.0)
            return
        except Exception:
            pass
        try:
            proc.kill()
        except Exception:
            pass
        try:
            proc.wait(timeout=1.0)
        except Exception:
            pass

    def _check_idle(self):
        with self.lock:
            if self.proc is None:
                return
            if self.proc.poll() is not None:
                proc, self.proc = self.proc, None
                self._reap(proc)
            elif time.monotonic() - self.last > self.idle_s:
                proc = self.proc
                try:
                    self._req({"cmd": "stop"}, 5)
                except Exception:
                    pass
                if self.proc is proc:
                    self.proc = None
                    self._reap(proc)

    def _idle_loop(self):
        while True:
            time.sleep(5)
            self._check_idle()

    def _req(self, obj, timeout):
        proc = self.proc
        try:
            proc.stdin.write((json.dumps(obj) + "\n").encode())
            proc.stdin.flush()
        except Exception:
            self.proc = None
            self._reap(proc)
            raise TurnError("vision helper exited")
        out = {}
        done = threading.Event()

        def rd():
            try:
                line = proc.stdout.readline()
                if line:
                    out.update(json.loads(line))
            except Exception:
                pass
            finally:
                done.set()
        threading.Thread(target=rd, daemon=True).start()
        if not done.wait(timeout):
            self.proc = None
            try:
                proc.kill()
            except Exception:
                pass
            self._reap(proc)
            raise TurnError(f"vision helper timed out on {obj.get('cmd')}")
        if not out:
            self.proc = None
            self._reap(proc)
            raise TurnError("vision helper exited")
        return out

    # F55 (2026-10-29): "start" goes out on EVERY call, not only when a new helper is spawned. After the
    # video idle-pause the helper process stayed alive with a dead/stalled decoder and every later /turn
    # failed "no fresh frames". The helper's start is a no-op while its decoder is alive and delivering
    # frames (returns at once); otherwise it (re)starts the decoder and waits for the first frames. If
    # that fails (e.g. the RTSP path has no publisher yet right after video re-enable) the helper is
    # killed and respawned, retrying until start_retry_s has passed.
    start_retry_s = 8.0
    start_wait_s = 3.0

    def _kill(self):
        proc, self.proc = self.proc, None
        if proc is not None:
            try:
                proc.kill()
            except Exception:
                pass
            self._reap(proc)

    def _ensure_frames(self):
        deadline = time.monotonic() + self.start_retry_s
        reason = "vision helper failed to start"
        while True:
            if self.proc is None or self.proc.poll() is not None:
                if self.proc is not None:
                    proc, self.proc = self.proc, None
                    self._reap(proc)
                self.proc = subprocess.Popen(self.cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
            try:
                r = self._req({"cmd": "start", "url": self.url, "lens": self.lens,
                               "pitch_deg": self.pitch, "wait": self.start_wait_s}, self.start_wait_s + 20)
            except TurnError as e:
                r = {"ok": False, "reason": str(e)}
            if r.get("ok"):
                return
            reason = r.get("reason") or reason
            self._kill()                  # fresh helper + fresh decoder on the next try
            if time.monotonic() >= deadline:
                raise TurnError(reason)
            time.sleep(0.5)

    def call(self, obj, timeout=15.0):
        with self.lock:
            self.last = time.monotonic()
            self._ensure_frames()
            return self._req(obj, timeout)

    def ensure_started(self):
        r = self.call({"cmd": "still", "after": time.monotonic() - 1.0, "max_wait": 0.1}, 25)
        return r

    def still(self, after, max_wait, hold_s=0.0, hold_n=2):
        return self.call({"cmd": "still", "after": after, "max_wait": max_wait, "hold_s": hold_s,
                          "hold_n": hold_n}, max_wait + 10)

    def settle(self, before_id, t_start, t_end, cfg):
        keys = ("settle_min_s", "settle_max_s", "no_motion_s", "stable_n", "stable_s", "distinct_only",
                "dup_gap_s", "plaus_min_deg", "plaus_hold_s", "kind")
        req = {"cmd": "settle", "before": before_id, "t_start": t_start, "t_end": t_end}
        req.update({k: cfg[k] for k in keys})
        return self.call(req, cfg["settle_max_s"] + 15)

    def yaw(self, a, b):
        return self.call({"cmd": "yaw", "a": a, "b": b}, 20)

    def chain(self, a, b, t0, t1):
        return self.call({"cmd": "chain", "a": a, "b": b, "t0": t0, "t1": t1}, 60)
