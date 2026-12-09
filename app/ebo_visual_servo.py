"""Closed-loop 10-15 Hz visual servoing glide & dead-center dock homing for EBO SE.

Designed to run in-process inside ebo_server.py with ZERO new pip installs:
- Pure Python stdlib RGB24 tracker (fast coarse-to-fine 3-channel opponent-color NCC +
  chroma/HSV matching + foreground centroid refinement) when numpy/cv2 are unavailable
  (as in ebo_bridge's lightweight venv), with automatic NumPy / OpenCV acceleration when
  installed.
- Scoped ffmpeg RTSP raw-RGB24 reader (160x90 @ ~15 fps, low-delay TCP) that is always
  stopped and reaped in ``finally:`` alongside the ``"servo"`` video lease.
- Reactive VFH-lite steering combining target attraction with live ``/depth/live`` sector
  obstacle & low-overhang repulsion, plus a silky distance/angle speed curve.
- Fail-closed safety: dock guard, ``DepthGuard`` + ``progressive_stop_free_m``, post-wake
  arc-weighted electrical ``ΔI`` stall guard, ``view_blocked`` check, ``target_lost``
  fail-closed stop, ``/stop`` abort, and unconditional motor zeroing in ``finally:``.
"""
from __future__ import annotations

import math
import subprocess
import threading
import time
from typing import Any, Callable, Optional

try:  # Optional acceleration; bridge venv intentionally omits numpy/cv2.
    import numpy as _np  # type: ignore
except ImportError:
    _np = None

try:
    import cv2 as _cv2  # type: ignore
except ImportError:
    _cv2 = None


DEFAULT_WIDTH = 160
DEFAULT_HEIGHT = 90
DEFAULT_HFOV_DEG = 92.0
DEFAULT_TICK_HZ = 12.0


# --------------------------------------------------------------------------- frames
class RgbFrame:
    """Lightweight RGB24 frame container usable with or without NumPy."""

    __slots__ = ("width", "height", "data", "ts", "seq", "_arr")

    def __init__(
        self,
        width: int,
        height: int,
        data: bytes | bytearray | memoryview,
        ts: float = 0.0,
        seq: int = 0,
        arr: Any = None,
    ):
        self.width = int(width)
        self.height = int(height)
        self.data = bytes(data) if not isinstance(data, (bytes, bytearray, memoryview)) else data
        if len(self.data) < self.width * self.height * 3:
            raise ValueError(f"RGB24 buffer too short ({len(self.data)} < {self.width * self.height * 3})")
        self.ts = float(ts)
        self.seq = int(seq)
        self._arr = arr

    def as_array(self):
        """Return (H, W, 3) uint8 ndarray if numpy is available, else None."""
        if _np is None:
            return None
        if self._arr is None:
            self._arr = _np.frombuffer(self.data, dtype=_np.uint8, count=self.width * self.height * 3).reshape(
                self.height, self.width, 3
            )
        return self._arr


def ensure_rgb_frame(obj: Any, ts: float = 0.0, seq: int = 0) -> Optional[RgbFrame]:
    """Normalize an RgbFrame, (w, h, bytes) tuple, or (H, W, 3) numpy ndarray into RgbFrame."""
    if obj is None:
        return None
    if isinstance(obj, RgbFrame):
        return obj
    if isinstance(obj, tuple) and len(obj) == 3 and isinstance(obj[0], int) and isinstance(obj[1], int):
        return RgbFrame(obj[0], obj[1], obj[2], ts=ts, seq=seq)
    if _np is not None and isinstance(obj, _np.ndarray):
        arr = _np.ascontiguousarray(obj, dtype=_np.uint8)
        if arr.ndim != 3 or arr.shape[2] != 3:
            raise ValueError(f"Expected (H, W, 3) RGB ndarray, got {arr.shape}")
        h, w = int(arr.shape[0]), int(arr.shape[1])
        return RgbFrame(w, h, arr.tobytes(), ts=ts, seq=seq, arr=arr)
    raise TypeError(f"Unsupported frame type: {type(obj).__name__}")


def _frame_luma_stats(frame: RgbFrame) -> tuple[float, float]:
    """Quick sampled (mean, std) luminance over the frame to reject flat pre-keyframe/blocked frames."""
    w, h, buf = frame.width, frame.height, frame.data
    step_x = max(1, w // 20)
    step_y = max(1, h // 12)
    s1 = 0.0
    s2 = 0.0
    n = 0
    for y in range(0, h, step_y):
        row = y * w * 3
        for x in range(0, w, step_x):
            i = row + x * 3
            y_val = 0.299 * buf[i] + 0.587 * buf[i + 1] + 0.114 * buf[i + 2]
            s1 += y_val
            s2 += y_val * y_val
            n += 1
    if n <= 0:
        return 0.0, 0.0
    mean = s1 / n
    var = max(0.0, s2 / n - mean * mean)
    return mean, math.sqrt(var)


class RtspFrameGrabber:
    """Scoped low-latency ffmpeg RTSP -> raw RGB24 frame reader.

    Always call ``close()`` in a ``finally:`` block so no ffmpeg child or RTSP
    consumer lingers after ``/servo_approach`` finishes.
    """

    def __init__(self, rtsp_url: str, width: int = DEFAULT_WIDTH, height: int = DEFAULT_HEIGHT):
        self.url = rtsp_url
        self.width = int(width)
        self.height = int(height)
        self._proc: Optional[subprocess.Popen] = None
        self._lock = threading.Lock()
        self._cv = threading.Condition(self._lock)
        self._frame: Optional[RgbFrame] = None
        self._seq = 0
        self._closed = False
        self._err: Optional[str] = None

    def start(self) -> None:
        cmd = ["ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error"]
        if self.url.startswith("rtsp"):
            cmd += ["-rtsp_transport", "tcp"]
        cmd += [
            "-fflags", "nobuffer", "-flags", "low_delay",
            "-an", "-i", self.url,
            "-vf", f"scale={self.width}:{self.height}",
            "-pix_fmt", "rgb24", "-f", "rawvideo", "pipe:1",
        ]
        self._proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=0)
        threading.Thread(target=self._read_loop, name="servo-rtsp", daemon=True).start()

    def _read_loop(self) -> None:
        proc = self._proc
        if proc is None or proc.stdout is None:
            return
        frame_bytes = self.width * self.height * 3
        while not self._closed:
            buf = bytearray()
            while len(buf) < frame_bytes:
                chunk = proc.stdout.read(frame_bytes - len(buf))
                if not chunk:
                    try:
                        err = (proc.stderr.read() or b"").decode(errors="replace").strip()[-160:]
                        if err:
                            self._err = err
                    except Exception:
                        pass
                    with self._cv:
                        self._cv.notify_all()
                    return
                buf += chunk
            ts = time.monotonic()
            fr = RgbFrame(self.width, self.height, bytes(buf), ts=ts)
            _, std = _frame_luma_stats(fr)
            if std < 3.0:
                continue  # skip flat grey pre-keyframe buffers
            with self._cv:
                self._seq += 1
                fr.seq = self._seq
                self._frame = fr
                self._cv.notify_all()

    def latest(self, wait_s: float = 0.0, after_seq: int = 0) -> Optional[RgbFrame]:
        deadline = time.monotonic() + max(0.0, float(wait_s))
        with self._cv:
            while not self._closed:
                fr = self._frame
                if fr is not None and fr.seq > after_seq:
                    return fr
                if self._proc is not None and self._proc.poll() is not None:
                    return self._frame if (self._frame and self._frame.seq > after_seq) else None
                rem = deadline - time.monotonic()
                if rem <= 0.0:
                    return fr if (fr is not None and fr.seq > after_seq) else None
                self._cv.wait(timeout=min(0.05, rem))
        return None

    def close(self) -> None:
        self._closed = True
        proc, self._proc = self._proc, None
        with self._cv:
            self._cv.notify_all()
        if proc is None:
            return
        try:
            proc.terminate()
        except Exception:
            pass
        try:
            proc.wait(timeout=1.0)
        except Exception:
            try:
                proc.kill()
            except Exception:
                pass
            try:
                proc.wait(timeout=1.0)
            except Exception:
                pass
        for pipe in (proc.stdout, proc.stderr):
            if pipe is not None:
                try:
                    pipe.close()
                except Exception:
                    pass


# --------------------------------------------------------------------------- color & HSV helpers
def rgb_to_hsv(r: int, g: int, b: int) -> tuple[float, float, float]:
    """Convert 0..255 RGB to (H in [0, 360), S in [0, 1], V in [0, 1])."""
    mx = max(r, g, b)
    mn = min(r, g, b)
    v = mx / 255.0
    d = mx - mn
    if mx == 0 or d == 0:
        return 0.0, 0.0, v
    s = d / float(mx)
    if mx == r:
        h = (60.0 * ((g - b) / float(d))) % 360.0
    elif mx == g:
        h = (60.0 * ((b - r) / float(d)) + 120.0) % 360.0
    else:
        h = (60.0 * ((r - g) / float(d)) + 240.0) % 360.0
    return h, s, v


def color_hint_matches(hint: str, r: int, g: int, b: int) -> bool:
    """True when an RGB pixel matches a named color hint."""
    h, s, v = rgb_to_hsv(r, g, b)
    hl = hint.strip().lower()
    if hl in ("yellow", "gold", "amber"):
        return 34.0 <= h <= 76.0 and s >= 0.28 and v >= 0.28
    if hl == "orange":
        return 12.0 <= h <= 42.0 and s >= 0.34 and v >= 0.28
    if hl in ("red", "crimson", "pink"):
        return (h <= 18.0 or h >= 335.0) and s >= 0.30 and v >= 0.20
    if hl in ("green", "lime", "emerald"):
        return 75.0 <= h <= 168.0 and s >= 0.24 and v >= 0.18
    if hl in ("cyan", "teal", "aqua"):
        return 165.0 <= h <= 205.0 and s >= 0.25 and v >= 0.20
    if hl in ("blue", "navy"):
        return 190.0 <= h <= 262.0 and s >= 0.26 and v >= 0.18
    if hl in ("purple", "violet", "magenta"):
        return 260.0 <= h <= 332.0 and s >= 0.24 and v >= 0.18
    if hl in ("white", "light", "silver", "grey", "gray"):
        return s <= 0.24 and v >= 0.56 and (b - r) < 28
    if hl in ("black", "dark"):
        return v <= 0.26
    return True


def is_dock_white(r: int, g: int, b: int, min_luma: float = 152.0) -> bool:
    """Bright achromatic white/light-grey dock pixel; explicitly rejects EBO's blue/purple LED glare."""
    mx = max(r, g, b)
    if mx < min_luma:
        return False
    mn = min(r, g, b)
    sat = (mx - mn) / float(mx) if mx > 0 else 0.0
    if sat > 0.23:
        return False
    if (b - r) >= 26 or (b - g) >= 24:
        return False  # reject cool blue/purple front-LED reflections on walls/boxes
    return True


# --------------------------------------------------------------------------- visual trackers
def _sample_patch_features(
    frame: RgbFrame, cx: int, cy: int, rel_pts: list[tuple[int, int]], color_hint: Optional[str] = None
) -> tuple[list[float], tuple[float, float, float, float], float]:
    """Sample opponent-color vector [Y, R-G, B-Y], mean chroma (rn, gn, bn, luma), and hint ratio."""
    w, h, buf = frame.width, frame.height, frame.data
    vec: list[float] = []
    sr = sg = sb = sy = 0.0
    hint_hits = 0
    n = len(rel_pts)
    for dx, dy in rel_pts:
        x = cx + dx
        y = cy + dy
        if x < 0:
            x = 0
        elif x >= w:
            x = w - 1
        if y < 0:
            y = 0
        elif y >= h:
            y = h - 1
        idx = (y * w + x) * 3
        r = buf[idx]
        g = buf[idx + 1]
        b = buf[idx + 2]
        yv = 0.299 * r + 0.587 * g + 0.114 * b
        vec.append(yv)
        vec.append(float(r - g))
        vec.append(float(b - yv))
        sr += r
        sg += g
        sb += b
        sy += yv
        if color_hint and color_hint_matches(color_hint, r, g, b):
            hint_hits += 1
    inv_n = 1.0 / max(1, n)
    mr, mg, mb, my = sr * inv_n, sg * inv_n, sb * inv_n, sy * inv_n
    tot = mr + mg + mb + 1.0
    chroma = (mr / tot, mg / tot, mb / tot, my)
    hint_ratio = (hint_hits * inv_n) if color_hint else 0.0
    return vec, chroma, hint_ratio


def _zero_mean_norm(vec: list[float]) -> tuple[list[float], float, float]:
    """Return (centered_vec, l2_norm, std)."""
    n = len(vec)
    if n == 0:
        return [], 0.0, 0.0
    mean = sum(vec) / n
    centered = [v - mean for v in vec]
    ss = sum(v * v for v in centered)
    norm = math.sqrt(ss)
    std = math.sqrt(ss / n)
    return centered, norm, std


def _chroma_similarity(c1: tuple[float, float, float, float], c2: tuple[float, float, float, float]) -> float:
    """Similarity in [0, 1] between two (rn, gn, bn, luma) signatures."""
    dc = math.sqrt((c1[0] - c2[0]) ** 2 + (c1[1] - c2[1]) ** 2 + (c1[2] - c2[2]) ** 2)
    dl = abs(c1[3] - c2[3])
    return math.exp(-dc / 0.10) * math.exp(-dl / 85.0)


class PatchTracker:
    """Fast local-window visual target tracker (pure Python stdlib, optional cv2/numpy accel).

    Tracks a target initialized at normalized ``(u, v)`` (or ``bbox``) across frames using:
    1. Opponent-color Normalized Cross-Correlation (NCC) against the frame-0 anchor template,
    2. Normalized RGB chroma + luminance signature similarity,
    3. Optional ``color_hint`` HSV pixel fraction,
    4. Foreground chroma centroid refinement so growing close-up targets stay dead-center.
    """

    def __init__(
        self,
        u: Optional[float] = None,
        v: Optional[float] = None,
        *,
        bbox: Optional[list[float]] = None,
        color_hint: Optional[str] = None,
        min_conf: float = 0.42,
        smooth_alpha: float = 0.72,
    ):
        self.init_u = None if u is None else max(0.0, min(1.0, float(u)))
        self.init_v = None if v is None else max(0.0, min(1.0, float(v)))
        self.bbox = list(bbox) if bbox and len(bbox) == 4 else None
        self.color_hint = color_hint.strip().lower() if color_hint else None
        self.min_conf = float(min_conf)
        self.smooth_alpha = float(smooth_alpha)

        self.initialized = False
        self.u = self.init_u if self.init_u is not None else 0.5
        self.v = self.init_v if self.init_v is not None else 0.5
        self.cx = 0.0
        self.cy = 0.0
        self.pw = 8
        self.ph = 8
        self._rel_pts: list[tuple[int, int]] = []
        self._anchor_z: list[float] = []
        self._anchor_norm = 0.0
        self._anchor_std = 0.0
        self._anchor_chroma: tuple[float, float, float, float] = (0.33, 0.33, 0.33, 128.0)
        self._anchor_hint_ratio = 0.0
        self._anchor_core_chroma: tuple[float, float, float, float] = (0.33, 0.33, 0.33, 128.0)
        self._cv_tpl = None

    def init_from_frame(self, frame_in: Any) -> dict[str, Any]:
        frame = ensure_rgb_frame(frame_in)
        assert frame is not None
        w, h = frame.width, frame.height
        if self.bbox is not None:
            u0, v0, u1, v1 = [max(0.0, min(1.0, float(x))) for x in self.bbox]
            if u1 < u0:
                u0, u1 = u1, u0
            if v1 < v0:
                v0, v1 = v1, v0
            u_c = 0.5 * (u0 + u1)
            v_c = 0.5 * (v0 + v1)
            pw = max(5, min(18, int(round(0.5 * (u1 - u0) * w)) + 2))
            ph = max(5, min(14, int(round(0.5 * (v1 - v0) * h)) + 2))
        else:
            u_c = 0.5 if self.init_u is None else self.init_u
            v_c = 0.5 if self.init_v is None else self.init_v
            pw = max(6, min(14, int(round(0.065 * w))))
            ph = max(6, min(12, int(round(0.11 * h))))

        self.pw, self.ph = pw, ph
        cx = max(pw, min(w - 1 - pw, int(round(u_c * (w - 1)))))
        cy = max(ph, min(h - 1 - ph, int(round(v_c * (h - 1)))))
        self.cx, self.cy = float(cx), float(cy)
        self.u = cx / float(max(1, w - 1))
        self.v = cy / float(max(1, h - 1))

        # 7x7 fine grid + 5x5 coarse grid covering [-pw, +pw] x [-ph, +ph]
        sx = max(1, (2 * pw) // 6)
        sy = max(1, (2 * ph) // 6)
        self._rel_pts = [(dx, dy) for dy in range(-ph, ph + 1, sy) for dx in range(-pw, pw + 1, sx)]
        cx_s = max(1, (2 * pw) // 4)
        cy_s = max(1, (2 * ph) // 4)
        self._coarse_pts = [(dx, dy) for dy in range(-ph, ph + 1, cy_s) for dx in range(-pw, pw + 1, cx_s)]
        vec, chroma, hint_r = _sample_patch_features(frame, cx, cy, self._rel_pts, self.color_hint)
        self._anchor_z, self._anchor_norm, self._anchor_std = _zero_mean_norm(vec)
        self._anchor_chroma = chroma
        self._anchor_hint_ratio = hint_r
        cvec, _, _ = _sample_patch_features(frame, cx, cy, self._coarse_pts, self.color_hint)
        self._coarse_z, self._coarse_norm, _ = _zero_mean_norm(cvec)

        # Tight core chroma (inner 40% of patch) for foreground centroid refinement
        core_r_x = max(2, pw // 2)
        core_r_y = max(2, ph // 2)
        core_pts = [(dx, dy) for dy in range(-core_r_y, core_r_y + 1, max(1, core_r_y // 2))
                    for dx in range(-core_r_x, core_r_x + 1, max(1, core_r_x // 2))]
        _, self._anchor_core_chroma, _ = _sample_patch_features(frame, cx, cy, core_pts, None)

        if _cv2 is not None and _np is not None:
            arr = frame.as_array()
            if arr is not None:
                self._cv_tpl = arr[cy - ph : cy + ph + 1, cx - pw : cx + pw + 1].copy()

        self.initialized = True
        return {"ok": True, "u": round(self.u, 4), "v": round(self.v, 4), "conf": 1.0,
                "tpl_std": round(self._anchor_std, 2)}

    def _score_candidate(
        self, frame: RgbFrame, cx: int, cy: int, *, coarse: bool = False
    ) -> tuple[float, float, float, float]:
        pts = self._coarse_pts if coarse else self._rel_pts
        az = self._coarse_z if coarse else self._anchor_z
        anorm = self._coarse_norm if coarse else self._anchor_norm
        vec, chroma, hint_r = _sample_patch_features(frame, cx, cy, pts, self.color_hint)
        csim = _chroma_similarity(self._anchor_chroma, chroma)

        ncc = 0.0
        if self._anchor_std >= 6.0 and anorm > 1e-6:
            cz, cnorm, _ = _zero_mean_norm(vec)
            if cnorm > 1e-6:
                dot = 0.0
                for a, b in zip(az, cz):
                    dot += a * b
                ncc = dot / (anorm * cnorm)

        if self._anchor_std >= 6.0:
            if self.color_hint:
                conf = 0.45 * max(0.0, ncc) + 0.25 * csim + 0.30 * hint_r
                if self._anchor_hint_ratio >= 0.15 and hint_r < 0.06:
                    conf *= 0.35
            else:
                conf = 0.65 * max(0.0, ncc) + 0.35 * csim
        else:
            if self.color_hint:
                conf = 0.50 * csim + 0.50 * hint_r
                if self._anchor_hint_ratio >= 0.15 and hint_r < 0.06:
                    conf *= 0.35
            else:
                conf = csim
        return conf, ncc, csim, hint_r

    def _refine_centroid(self, frame: RgbFrame, mx: int, my: int) -> tuple[float, float]:
        """Nudge matched center gently toward matching foreground chroma/hint centroid."""
        w, h, buf = frame.width, frame.height, frame.data
        rx_w = self.pw + 3
        ry_h = self.ph + 2
        x0, x1 = max(0, mx - rx_w), min(w - 1, mx + rx_w)
        y0, y1 = max(0, my - ry_h), min(h - 1, my + ry_h)
        cr, cg, cb, cl = self._anchor_core_chroma
        wx_sum = wy_sum = w_tot = 0.0
        for y in range(y0, y1 + 1, 2):
            row = y * w * 3
            for x in range(x0, x1 + 1, 2):
                i = row + x * 3
                r, g, b = buf[i], buf[i + 1], buf[i + 2]
                if self.color_hint:
                    if not color_hint_matches(self.color_hint, r, g, b):
                        continue
                    wt = 1.0
                else:
                    tot = r + g + b + 1.0
                    yv = 0.299 * r + 0.587 * g + 0.114 * b
                    sim = _chroma_similarity((cr, cg, cb, cl), (r / tot, g / tot, b / tot, yv))
                    if sim < 0.68:
                        continue
                    wt = sim
                wx_sum += wt * x
                wy_sum += wt * y
                w_tot += wt
        if w_tot >= 4.0:
            fx = wx_sum / w_tot
            fy = wy_sum / w_tot
            if abs(fx - mx) <= self.pw + 2 and abs(fy - my) <= self.ph + 2:
                return 0.55 * mx + 0.45 * fx, 0.55 * my + 0.45 * fy
        return float(mx), float(my)

    def update(self, frame_in: Any) -> dict[str, Any]:
        frame = ensure_rgb_frame(frame_in)
        assert frame is not None
        if not self.initialized:
            return self.init_from_frame(frame)

        w, h = frame.width, frame.height
        _, frame_std = _frame_luma_stats(frame)
        if frame_std < 4.0:
            return {"ok": False, "u": round(self.u, 4), "v": round(self.v, 4), "conf": 0.0, "reason": "flat_frame"}

        # Search window: +-22% width (~+-20 deg per tick), +-16% height
        sx = max(24, int(round(0.22 * w)))
        sy = max(12, int(round(0.16 * h)))
        x_min = max(self.pw, int(round(self.cx)) - sx)
        x_max = min(w - 1 - self.pw, int(round(self.cx)) + sx)
        y_min = max(self.ph, int(round(self.cy)) - sy)
        y_max = min(h - 1 - self.ph, int(round(self.cy)) + sy)
        if x_max < x_min or y_max < y_min:
            return {"ok": False, "u": round(self.u, 4), "v": round(self.v, 4), "conf": 0.0, "reason": "oob"}

        best_x, best_y = int(round(self.cx)), int(round(self.cy))
        best_conf = -1.0
        best_ncc = 0.0

        # Optional OpenCV fast path when cv2 + numpy are installed
        if _cv2 is not None and _np is not None and self._cv_tpl is not None and self._anchor_std >= 6.0:
            arr = frame.as_array()
            if arr is not None:
                rx0, rx1 = x_min - self.pw, x_max + self.pw + 1
                ry0, ry1 = y_min - self.ph, y_max + self.ph + 1
                roi = arr[ry0:ry1, rx0:rx1]
                if roi.shape[0] >= self._cv_tpl.shape[0] and roi.shape[1] >= self._cv_tpl.shape[1]:
                    res_map = _cv2.matchTemplate(roi, self._cv_tpl, _cv2.TM_CCOEFF_NORMED)
                    _, max_val, _, max_loc = _cv2.minMaxLoc(res_map)
                    cx_cv = x_min + int(max_loc[0])
                    cy_cv = y_min + int(max_loc[1])
                    conf_cv, ncc_cv, _, _ = self._score_candidate(frame, cx_cv, cy_cv)
                    # Blend cv2 full-patch NCC with chroma/hint score
                    conf_cv = max(conf_cv, 0.55 * max(0.0, float(max_val)) + 0.45 * conf_cv)
                    best_x, best_y, best_conf, best_ncc = cx_cv, cy_cv, conf_cv, float(max_val)

        if best_conf < self.min_conf:
            # Coarse search (step 4 px on 5x5 grid), keep top-2 seeds for 1-px fine refinement
            coarse_step = 4
            top_seeds: list[tuple[float, int, int]] = []
            for cy_c in range(y_min, y_max + 1, coarse_step):
                for cx_c in range(x_min, x_max + 1, coarse_step):
                    c, _, _, _ = self._score_candidate(frame, cx_c, cy_c, coarse=True)
                    if len(top_seeds) < 2:
                        top_seeds.append((c, cx_c, cy_c))
                        top_seeds.sort(reverse=True)
                    elif c > top_seeds[-1][0]:
                        top_seeds[-1] = (c, cx_c, cy_c)
                        top_seeds.sort(reverse=True)

            visited: set[tuple[int, int]] = set()
            for _, sx_c, sy_c in top_seeds:
                for cy_f in range(max(y_min, sy_c - 3), min(y_max, sy_c + 3) + 1):
                    for cx_f in range(max(x_min, sx_c - 3), min(x_max, sx_c + 3) + 1):
                        if (cx_f, cy_f) in visited:
                            continue
                        visited.add((cx_f, cy_f))
                        c, ncc_v, _, _ = self._score_candidate(frame, cx_f, cy_f, coarse=False)
                        if c > best_conf:
                            best_conf, best_x, best_y, best_ncc = c, cx_f, cy_f, ncc_v

        ok = best_conf >= self.min_conf
        if ok:
            rx_f, ry_f = self._refine_centroid(frame, best_x, best_y)
            a = self.smooth_alpha
            self.cx = a * rx_f + (1.0 - a) * self.cx
            self.cy = a * ry_f + (1.0 - a) * self.cy
            self.u = max(0.0, min(1.0, self.cx / float(max(1, w - 1))))
            self.v = max(0.0, min(1.0, self.cy / float(max(1, h - 1))))
        return {
            "ok": ok,
            "u": round(self.u, 4),
            "v": round(self.v, 4),
            "conf": round(max(0.0, min(1.0, best_conf)), 3),
            "ncc": round(best_ncc, 3),
        }


class DockDetectorTracker:
    """Visual homing tracker specialized for EBO SE's bright white/grey arched charging dock.

    Works both when initialized from a VLM-provided ``(u, v)`` AND autonomously without ``(u, v)``
    by scanning the horizon band for a compact bright-achromatic dock silhouette while rejecting
    full-width white walls and EBO's own blue/purple LED glare.
    """

    def __init__(
        self,
        u: Optional[float] = None,
        v: Optional[float] = None,
        *,
        bbox: Optional[list[float]] = None,
        min_conf: float = 0.42,
        smooth_alpha: float = 0.68,
    ):
        self.init_u = u
        self.init_v = v
        self.bbox = bbox
        self.min_conf = float(min_conf)
        self.smooth_alpha = float(smooth_alpha)
        self.u = 0.5 if u is None else max(0.0, min(1.0, float(u)))
        self.v = 0.58 if v is None else max(0.0, min(1.0, float(v)))
        self.locked = False
        self._patch: Optional[PatchTracker] = None

    def _find_dock_blob(
        self, frame: RgbFrame, prefer_u: Optional[float] = None, max_du: float = 0.35
    ) -> Optional[dict[str, float]]:
        w, h, buf = frame.width, frame.height, frame.data
        mean_y, std_y = _frame_luma_stats(frame)
        if std_y < 4.0:
            return None
        y0 = int(round(0.26 * h))
        y1 = int(round(0.84 * h))
        y_step = 2 if (y1 - y0) >= 24 else 1
        band_rows = max(1, (y1 - y0 + y_step - 1) // y_step)
        # Adaptive white threshold: must be bright in absolute terms AND noticeably above ambient
        min_luma = max(145.0, min(210.0, mean_y + 32.0))

        col_hits = [0] * w
        col_ysum = [0.0] * w
        col_luma = [0.0] * w
        for y in range(y0, y1, y_step):
            row = y * w * 3
            for x in range(w):
                i = row + x * 3
                r, g, b = buf[i], buf[i + 1], buf[i + 2]
                yv = 0.299 * r + 0.587 * g + 0.114 * b
                col_luma[x] += yv
                if is_dock_white(r, g, b, min_luma=min_luma):
                    col_hits[x] += 1
                    col_ysum[x] += y
        col_luma = [v / band_rows for v in col_luma]

        # Extract contiguous columns with meaningful dock-white vertical height (>= 12% of horizon band)
        min_col_px = max(2, int(round(0.12 * band_rows)))
        runs: list[tuple[int, int]] = []
        in_run = False
        rs = 0
        for x in range(w):
            active = col_hits[x] >= min_col_px
            if active and not in_run:
                rs = x
                in_run = True
            elif not active and in_run:
                runs.append((rs, x - 1))
                in_run = False
        if in_run:
            runs.append((rs, w - 1))

        # Merge tiny 1-2 px gaps (e.g., IR sensor window notch in the center of the dock tower!)
        merged: list[tuple[int, int]] = []
        for a, b in runs:
            if merged and (a - merged[-1][1]) <= max(2, int(round(0.03 * w))):
                merged[-1] = (merged[-1][0], b)
            else:
                merged.append((a, b))

        best: Optional[dict[str, float]] = None
        min_w = max(4, int(round(0.035 * w)))
        max_w = max(min_w + 4, int(round(0.45 * w)))
        for x_a, x_b in merged:
            rw = x_b - x_a + 1
            if rw < min_w or rw > max_w:
                continue  # reject noise specks and giant full-width white walls
            tot_hits = sum(col_hits[x] for x in range(x_a, x_b + 1))
            if tot_hits < min_w * min_col_px:
                continue
            cx = sum(x * col_hits[x] for x in range(x_a, x_b + 1)) / float(tot_hits)
            cy = sum(col_ysum[x] for x in range(x_a, x_b + 1)) / float(tot_hits)
            u_c = cx / float(max(1, w - 1))
            v_c = cy / float(max(1, h - 1))
            if prefer_u is not None and abs(u_c - prefer_u) > max_du:
                continue
            # Contrast vs immediate left/right flanking background (rejects flat bright walls)
            flank = max(4, rw // 2)
            flank_cols = list(range(max(0, x_a - flank), x_a)) + list(range(x_b + 1, min(w, x_b + 1 + flank)))
            blob_luma = sum(col_luma[x] for x in range(x_a, x_b + 1)) / float(rw)
            flank_luma = (sum(col_luma[x] for x in flank_cols) / float(len(flank_cols))) if flank_cols else mean_y
            contrast = blob_luma - flank_luma
            if contrast < 14.0:
                continue
            fill = tot_hits / float(rw * band_rows)
            # Confidence combines brightness contrast, vertical fill, and proximity to prior u
            c_contrast = min(1.0, contrast / 55.0)
            c_fill = min(1.0, fill / 0.25)
            prox = 1.0 - (abs(u_c - prefer_u) / max(0.05, max_du)) * 0.25 if prefer_u is not None else (
                1.0 - abs(u_c - 0.5) * 0.15
            )
            conf = max(0.0, min(1.0, (0.55 * c_contrast + 0.45 * c_fill) * prox))
            if best is None or conf > best["conf"]:
                best = {"u": u_c, "v": v_c, "conf": conf, "width_frac": rw / float(w), "contrast": contrast}
        return best

    def init_from_frame(self, frame_in: Any) -> dict[str, Any]:
        frame = ensure_rgb_frame(frame_in)
        assert frame is not None
        if self.init_u is not None and self.init_v is not None:
            self._patch = PatchTracker(
                self.init_u, self.init_v, bbox=self.bbox, color_hint="white",
                min_conf=self.min_conf, smooth_alpha=self.smooth_alpha,
            )
            r0 = self._patch.init_from_frame(frame)
            blob = self._find_dock_blob(frame, prefer_u=self.init_u, max_du=0.18)
            if blob is not None and blob["conf"] >= self.min_conf:
                self.u = 0.5 * self._patch.u + 0.5 * blob["u"]
                self.v = 0.5 * self._patch.v + 0.5 * blob["v"]
                self._patch.u, self._patch.v = self.u, self.v
                self._patch.cx = self.u * (frame.width - 1)
                self._patch.cy = self.v * (frame.height - 1)
            else:
                self.u, self.v = self._patch.u, self._patch.v
            self.locked = True
            return {"ok": True, "u": round(self.u, 4), "v": round(self.v, 4), "conf": r0["conf"]}

        blob = self._find_dock_blob(frame, prefer_u=None)
        if blob is None or blob["conf"] < self.min_conf:
            return {"ok": False, "u": round(self.u, 4), "v": round(self.v, 4),
                    "conf": 0.0 if blob is None else round(blob["conf"], 3), "reason": "dock_not_found"}
        self.u, self.v = blob["u"], blob["v"]
        self._patch = PatchTracker(
            self.u, self.v, color_hint="white", min_conf=self.min_conf, smooth_alpha=self.smooth_alpha
        )
        self._patch.init_from_frame(frame)
        self.locked = True
        return {"ok": True, "u": round(self.u, 4), "v": round(self.v, 4), "conf": round(blob["conf"], 3)}

    def update(self, frame_in: Any) -> dict[str, Any]:
        frame = ensure_rgb_frame(frame_in)
        assert frame is not None
        if not self.locked:
            return self.init_from_frame(frame)

        blob = self._find_dock_blob(frame, prefer_u=self.u, max_du=0.28)
        if blob is not None and blob["conf"] >= self.min_conf:
            # Verify patch confidence locally at the blob center without wasting a full grid search
            u_new, v_new, conf = blob["u"], blob["v"], blob["conf"]
            if self._patch is not None and blob["conf"] < 0.72:
                patch_res = self._patch.update(frame)
                if patch_res.get("ok") and abs(patch_res["u"] - blob["u"]) <= 0.12:
                    u_new = 0.65 * blob["u"] + 0.35 * patch_res["u"]
                    v_new = 0.65 * blob["v"] + 0.35 * patch_res["v"]
                    conf = max(blob["conf"], 0.5 * (blob["conf"] + patch_res["conf"]))
            a = self.smooth_alpha
            self.u = a * u_new + (1.0 - a) * self.u
            self.v = a * v_new + (1.0 - a) * self.v
            if self._patch is not None:
                self._patch.u, self._patch.v = self.u, self.v
                self._patch.cx = self.u * (frame.width - 1)
                self._patch.cy = self.v * (frame.height - 1)
            return {"ok": True, "u": round(self.u, 4), "v": round(self.v, 4), "conf": round(conf, 3)}

        patch_res = self._patch.update(frame) if self._patch is not None else None
        if patch_res and patch_res.get("ok"):
            self.u, self.v = patch_res["u"], patch_res["v"]
            return patch_res

        best_c = max(
            0.0 if blob is None else blob["conf"],
            0.0 if patch_res is None else float(patch_res.get("conf") or 0.0),
        )
        return {"ok": False, "u": round(self.u, 4), "v": round(self.v, 4), "conf": round(best_c, 3)}


# --------------------------------------------------------------------------- depth & VFH-lite steering
def parse_depth_live(reading: Optional[dict[str, Any]]) -> dict[str, Any]:
    """Normalize an ebo-depth ``/depth/live`` reading (or full status wrapper) into a clean dict."""
    if not isinstance(reading, dict):
        return {"ok": False, "reason": "no depth reading", "sectors": []}
    rd = reading.get("reading") if ("reading" in reading and "free_ahead_m" not in reading) else reading
    if not isinstance(rd, dict):
        return {"ok": False, "reason": "no depth reading", "sectors": []}

    frame_t = rd.get("frame_t")
    free_ahead = rd.get("free_ahead_m")
    free_ahead_f = float(free_ahead) if isinstance(free_ahead, (int, float)) and not isinstance(free_ahead, bool) else None
    view_blocked = bool(rd.get("view_blocked") or rd.get("free_ahead_kind") == "blocked")

    # Optional separate overhang map/list if present in reading
    ov_by_deg: dict[int, float] = {}
    for ov_item in (rd.get("overhang_sectors") or []):
        try:
            if isinstance(ov_item, dict):
                d = int(round(float(ov_item["deg"])))
                om = ov_item.get("overhang_m", ov_item.get("m"))
            else:
                d = int(round(float(ov_item[0])))
                om = ov_item[1]
            if isinstance(om, (int, float)) and not isinstance(om, bool) and math.isfinite(om):
                ov_by_deg[d] = float(om)
        except (KeyError, IndexError, TypeError, ValueError):
            continue

    sectors: list[tuple[float, Optional[float], str, Optional[float]]] = []
    for sec in (rd.get("sectors") or []):
        try:
            if isinstance(sec, dict):
                deg = float(sec.get("deg", 0.0))
                m_raw = sec.get("m")
                kind = str(sec.get("kind") or "obstacle")
                ov_raw = sec.get("overhang_m")
            else:
                deg = float(sec[0])
                m_raw = sec[1] if len(sec) > 1 else None
                kind = str(sec[2]) if len(sec) > 2 else "obstacle"
                ov_raw = sec[3] if len(sec) > 3 else None
        except (IndexError, TypeError, ValueError):
            continue
        m_val = float(m_raw) if isinstance(m_raw, (int, float)) and not isinstance(m_raw, bool) and math.isfinite(m_raw) else None
        ov_val = (
            float(ov_raw)
            if isinstance(ov_raw, (int, float)) and not isinstance(ov_raw, bool) and math.isfinite(ov_raw)
            else ov_by_deg.get(int(round(deg)))
        )
        sectors.append((deg, m_val, kind, ov_val))
    sectors.sort(key=lambda x: x[0])

    return {
        "ok": True,
        "frame_t": float(frame_t) if isinstance(frame_t, (int, float)) else None,
        "free_ahead_m": free_ahead_f,
        "free_ahead_kind": rd.get("free_ahead_kind"),
        "view_blocked": view_blocked,
        "sectors": sectors,
        "seq": rd.get("seq"),
    }


def sector_range_at(sectors: list[tuple[float, Optional[float], str, Optional[float]]], deg: float) -> Optional[float]:
    """Nearest valid sector range (metres) along ``deg``."""
    valid = [s for s in sectors if s[1] is not None]
    if not valid:
        return None
    best = min(valid, key=lambda s: abs(s[0] - deg))
    if abs(best[0] - deg) > 15.0:
        return None
    return best[1]


def calibrated_speed_mps(ly: float) -> float:
    """Empirical EBO SE forward speed (m/s) from Phase 4A/4B 4K overhead calibration."""
    a = abs(float(ly))
    if a < 0.20:
        return 0.0
    if a <= 0.35:
        return 0.042 * (a - 0.20) / 0.15
    if a <= 0.58:
        return 0.042 + (0.110 - 0.042) * (a - 0.35) / 0.23
    return 0.110 + (0.143 - 0.110) * min(1.5, (a - 0.58) / 0.17)


def calibrated_yaw_rate_dps(ly: float, rx: float) -> float:
    """Empirical EBO SE yaw rate (deg/s, + = right) for bearing-mode dead reckoning."""
    ar = abs(float(rx))
    if ar < 0.05:
        return 0.0
    sign = 1.0 if rx > 0 else -1.0
    if abs(float(ly)) >= 0.25:
        # Phase 4B curved arc calibration: rx=0.35 -> ~10 deg/s, rx=0.65 -> ~29 deg/s
        return sign * max(0.0, 44.0 * ar - 3.5)
    # In-place turn: stiction below ~0.55, ~125 deg/s at rx=1.0
    if ar < 0.50:
        return 0.0
    return sign * (125.0 * (ar - 0.45) / 0.55)


def compute_vfh_control(
    *,
    err_deg: float,
    free_ahead_m: Optional[float],
    target_dist_m: Optional[float],
    sectors: list[tuple[float, Optional[float], str, Optional[float]]],
    stop_m: float,
    mode: str = "patch",
    avoid_overhangs: bool = True,
    max_ly: float = 0.68,
    min_ly: float = 0.36,
    max_rx: float = 0.78,
    kp_rx: float = 0.022,
    kd_rx: float = 0.004,
    prev_err_deg: Optional[float] = None,
    dt_s: float = 0.085,
    prev_ly: float = 0.0,
    prev_rx: float = 0.0,
    repulse_dist_m: float = 0.45,
    turn_in_place_deg: float = 32.0,
    decel_dist_m: float = 0.55,
    center_tol_deg: float = 6.0,
) -> dict[str, Any]:
    """Compute silky reactive VFH-lite (ly, rx) velocity command.

    - Attracts smoothly toward ``err_deg`` (+ = right) with PD damping.
    - Repels smoothly away from obstacles and (when ``avoid_overhangs=True``) low overhangs
      within ``repulse_dist_m`` (0.45 m) in forward-left / forward-right sectors.
    - Turns in place when ``|err_deg| > turn_in_place_deg`` (32°) or when in dock-final-centering
      at ``<= stop_m``.
    - Modulates ``ly`` smoothly with ``min(eff_free_ahead_m, target_dist_m) - stop_m`` and
      ``cos(radians(err_deg))``, with slew-rate limiting for zero jerk.
    """
    eff_free = free_ahead_m
    p_left = 0.0
    p_right = 0.0
    center_ov_m: Optional[float] = None
    left_clrs: list[float] = []
    right_clrs: list[float] = []

    for deg, dist_m, kind, ov_m in sectors:
        if kind == "blocked":
            eff_d: Optional[float] = 0.0
        else:
            eff_d = dist_m
        if avoid_overhangs and ov_m is not None:
            if eff_d is None or ov_m < eff_d:
                eff_d = ov_m
            if abs(deg) <= 12.0:
                center_ov_m = ov_m if center_ov_m is None else min(center_ov_m, ov_m)

        if eff_d is None:
            continue
        if deg < -4.0:
            left_clrs.append(eff_d)
        elif deg > 4.0:
            right_clrs.append(eff_d)

        if 4.0 <= abs(deg) <= 46.0 and eff_d < repulse_dist_m:
            # Do not let the visual target itself repel us sideways when we are arriving right at it
            if (
                mode in ("patch", "dock")
                and abs(deg - err_deg) <= 10.0
                and target_dist_m is not None
                and eff_d >= target_dist_m - 0.10
            ):
                continue
            strength = ((repulse_dist_m - eff_d) / repulse_dist_m) ** 1.5 * math.cos(math.radians(deg))
            if deg < 0.0:
                p_left += strength
            else:
                p_right += strength

    if avoid_overhangs and center_ov_m is not None:
        eff_free = center_ov_m if eff_free is None else min(eff_free, center_ov_m)
        if center_ov_m < repulse_dist_m:
            # Low overhang straight ahead: bias steering toward the freer side
            mean_l = sum(left_clrs) / len(left_clrs) if left_clrs else 0.0
            mean_r = sum(right_clrs) / len(right_clrs) if right_clrs else 0.0
            bias = ((repulse_dist_m - center_ov_m) / repulse_dist_m) * 0.65
            if mean_r >= mean_l:
                p_left += bias   # push right
            else:
                p_right += bias  # push left

    # Controlling distance to stop
    dists = [d for d in (eff_free, target_dist_m) if d is not None]
    ctrl_dist = min(dists) if dists else None
    rem_m = (ctrl_dist - stop_m) if ctrl_dist is not None else 0.0

    # Target attraction (PD with tiny deadband)
    d_err = 0.0
    if prev_err_deg is not None and dt_s > 1e-3:
        d_err = max(-120.0, min(120.0, (err_deg - prev_err_deg) / dt_s))
    if abs(err_deg) <= 2.2:
        rx_goal = 0.0
    else:
        rx_goal = max(-max_rx, min(max_rx, kp_rx * err_deg + kd_rx * d_err))

    # VFH-lite lateral repulsion: obstacle on left (p_left) -> +rx (steer right); right -> -rx
    rx_repulse = max(-0.48, min(0.48, 0.55 * (p_left - p_right)))

    # Smooth speed modulation
    if rem_m <= 0.0 or abs(err_deg) > turn_in_place_deg:
        ly_cmd = 0.0
    else:
        frac = min(1.0, max(0.0, rem_m / max(0.05, decel_dist_m)))
        speed_base = min_ly + (max_ly - min_ly) * frac
        ly_cmd = speed_base * math.cos(math.radians(err_deg))
        if rem_m > 0.025:
            ly_cmd = max(min_ly * 0.90, min(max_ly, ly_cmd))
        else:
            ly_cmd = 0.0

    rx_cmd = max(-max_rx, min(max_rx, rx_goal + (rx_repulse if ly_cmd > 0.0 else 0.0)))

    # In-place turning needs enough rx to overcome EBO SE static tread friction
    if ly_cmd == 0.0 and abs(err_deg) > max(2.5, center_tol_deg * 0.6):
        min_spin = 0.68
        if abs(rx_cmd) < min_spin:
            rx_cmd = math.copysign(min(max_rx, min_spin), err_deg)

    # Slew-rate limit (smooth ramp-up and smooth decel while rolling; immediate zero at stop_m / in-place turn)
    max_up_ly = 0.16
    max_dn_ly = 0.40
    if ly_cmd <= 0.0:
        ly_out = 0.0
    elif ly_cmd > prev_ly:
        ly_out = min(ly_cmd, prev_ly + max_up_ly)
    else:
        ly_out = max(ly_cmd, prev_ly - max_dn_ly)

    max_drx = 0.32
    rx_out = max(prev_rx - max_drx, min(prev_rx + max_drx, rx_cmd))

    return {
        "ly": round(ly_out, 3),
        "rx": round(rx_out, 3),
        "rx_goal": round(rx_goal, 3),
        "rx_repulse": round(rx_repulse, 3),
        "eff_free_m": None if eff_free is None else round(eff_free, 3),
        "ctrl_dist_m": None if ctrl_dist is None else round(ctrl_dist, 3),
        "rem_m": round(rem_m, 3),
        "center_overhang_m": center_ov_m,
    }


# --------------------------------------------------------------------------- closed-loop controller
class VisualServoController:
    """10-12 Hz closed-loop visual servoing & VFH-lite glide controller.

    All I/O callbacks are injectable so the exact same control loop runs in production
    (wired into ebo_server.py) and in deterministic offline unit tests.
    """

    def __init__(
        self,
        *,
        send_motor_fn: Callable[..., None],
        depth_live_fn: Callable[[], Optional[dict[str, Any]]],
        depth_point_fn: Optional[Callable[[float, float], Optional[dict[str, Any]]]] = None,
        frame_source: Optional[Callable[[float, int], Optional[RgbFrame]]] = None,
        acquire_video_fn: Optional[Callable[[float], bool]] = None,
        release_video_fn: Optional[Callable[[], None]] = None,
        dock_refusal_fn: Optional[Callable[[float, float], Optional[dict[str, Any]]]] = None,
        wait_depth_ready_fn: Optional[Callable[[], tuple[bool, dict[str, Any]]]] = None,
        warmup_fn: Optional[Callable[[], float]] = None,
        battery_sample_fn: Optional[Callable[[], Optional[tuple[float, float, int]]]] = None,
        progressive_stop_fn: Optional[Callable[[float, Optional[float]], float]] = None,
        stall_threshold_fn: Optional[Callable[[float, float], float]] = None,
        base_stop_free_fn: Optional[Callable[[], float]] = None,
        guard_trip_fn: Optional[Callable[[], Optional[dict[str, Any]]]] = None,
        guard_arm_fn: Optional[Callable[[Optional[float], float], None]] = None,
        is_stopped_fn: Optional[Callable[[], bool]] = None,
        path_note_fn: Optional[Callable[[float, float], None]] = None,
        clock: Callable[[], float] = time.monotonic,
        wall_clock: Callable[[], float] = time.time,
        sleep_fn: Callable[[float], None] = time.sleep,
        tick_hz: float = DEFAULT_TICK_HZ,
        motor_frame_s: float = 0.02,
        stale_s: float = 0.65,
        stall_warmup_s: float = 0.75,
        stall_min_ly: float = 0.45,
        point_every_ticks: int = 3,
        point_min_interval_s: float = 0.35,
        target_lost_ticks: int = 5,
        log_fn: Optional[Callable[[str], None]] = None,
    ):
        self.send_motor = send_motor_fn
        self.depth_live = depth_live_fn
        self.depth_point = depth_point_fn
        self.frame_source = frame_source
        self.acquire_video = acquire_video_fn
        self.release_video = release_video_fn
        self.dock_refusal = dock_refusal_fn
        self.wait_depth_ready = wait_depth_ready_fn
        self.warmup = warmup_fn
        self.battery_sample = battery_sample_fn
        self.progressive_stop = progressive_stop_fn or self._default_progressive_stop
        self.stall_threshold = stall_threshold_fn or self._default_stall_threshold
        self.base_stop_free = base_stop_free_fn or (lambda: 0.25)
        self.guard_trip = guard_trip_fn
        self.guard_arm = guard_arm_fn
        self.is_stopped = is_stopped_fn or (lambda: False)
        self.path_note = path_note_fn
        self.clock = clock
        self.wall_clock = wall_clock
        self.sleep = sleep_fn
        self.tick_s = 1.0 / max(2.0, min(30.0, float(tick_hz)))
        self.motor_frame_s = max(0.005, min(0.05, float(motor_frame_s)))
        self.stale_s = float(stale_s)
        self.stall_warmup_s = float(stall_warmup_s)
        self.stall_min_ly = float(stall_min_ly)
        self.point_every_ticks = max(1, int(point_every_ticks))
        self.point_min_interval_s = float(point_min_interval_s)
        self.target_lost_ticks = max(2, int(target_lost_ticks))
        self.log = log_fn or (lambda _m: None)

    @staticmethod
    def _default_progressive_stop(base_stop_m: float, ly: Optional[float] = None) -> float:
        if ly is None or ly <= 0.0:
            return float(base_stop_m)
        prog = max(0.15, min(0.30, 0.10 + 0.20 * abs(float(ly))))
        return round(max(0.05, min(1.5, prog * (float(base_stop_m) / 0.25))), 3)

    @staticmethod
    def _default_stall_threshold(ly: float, rx: float = 0.0) -> float:
        eff = min(1.0, abs(float(ly)) + 0.5 * abs(float(rx)))
        return round(max(0.28, 0.16 + 0.24 * eff), 3)

    def _hard_stop(self) -> None:
        if self.guard_arm is not None:
            try:
                self.guard_arm(None, 0.0)
            except Exception:
                pass
        for i in range(4):
            try:
                self.send_motor(ly=0.0, rx=0.0, lx=0.0, ry=0.0)
            except Exception:
                pass
            if i < 3:
                self.sleep(min(0.015, self.motor_frame_s))

    def _sample_stall_baseline(self) -> Optional[float]:
        if self.battery_sample is None:
            return None
        bs = self.battery_sample()
        if bs is not None and bs[2] == 0 and (self.wall_clock() - bs[1]) <= 3.5:
            return abs(float(bs[0]))
        return None

    def run(
        self,
        *,
        mode: str = "patch",
        u: Optional[float] = None,
        v: Optional[float] = None,
        bbox: Optional[list[float]] = None,
        color_hint: Optional[str] = None,
        bearing_deg: Optional[float] = None,
        dist_m: Optional[float] = None,
        stop_m: Optional[float] = None,
        max_s: float = 8.0,
        max_ly: float = 0.68,
        avoid_overhangs: bool = True,
        center_tol_deg: float = 6.0,
        min_conf: float = 0.42,
        hfov_deg: float = DEFAULT_HFOV_DEG,
        frame_wait_s: float = 3.5,
    ) -> dict[str, Any]:
        mode = str(mode).strip().lower()
        if mode not in ("patch", "dock", "bearing"):
            raise ValueError(f"unsupported mode {mode!r}; expected 'patch', 'dock', or 'bearing'")
        if mode == "patch" and (u is None or v is None) and not (bbox and len(bbox) == 4):
            raise ValueError("mode='patch' requires (u, v) or 4-element bbox")
        if mode == "bearing" and (bearing_deg is None or dist_m is None):
            raise ValueError("mode='bearing' requires bearing_deg and dist_m")

        eff_stop_m = (0.45 if mode == "dock" else 0.30) if stop_m is None else float(stop_m)
        t_start = self.clock()
        ticks = 0
        start_dist_m: Optional[float] = float(dist_m) if mode == "bearing" and dist_m is not None else None
        end_dist_m: Optional[float] = start_dist_m
        final_err_deg: Optional[float] = float(bearing_deg) if mode == "bearing" and bearing_deg is not None else None
        path_est_m = 0.0
        max_stall_delta_a: Optional[float] = None
        min_free_m: Optional[float] = None
        extra_flags: dict[str, Any] = {}

        def _result(ok: bool, arrived: bool, reason: str) -> dict[str, Any]:
            el = max(0.0, self.clock() - t_start)
            hz = (ticks / el) if (ticks > 0 and el > 1e-4) else 0.0
            out: dict[str, Any] = {
                "ok": bool(ok),
                "arrived": bool(arrived),
                "reason": reason,
                "mode": mode,
                "elapsed_s": round(el, 3),
                "ticks": ticks,
                "start_dist_m": None if start_dist_m is None else round(start_dist_m, 3),
                "end_dist_m": None if end_dist_m is None else round(end_dist_m, 3),
                "final_err_deg": None if final_err_deg is None else round(final_err_deg, 2),
                "mean_hz": round(hz, 2),
                "path_est_m": round(path_est_m, 3),
                "stall_delta_a": None if max_stall_delta_a is None else round(max_stall_delta_a, 3),
                "min_free_m": None if min_free_m is None else round(min_free_m, 3),
            }
            out.update(extra_flags)
            return out

        # Pre-check dock guard before touching video or motors (turning/servo not allowed on dock)
        if self.dock_refusal is not None:
            ref = self.dock_refusal(0.5, 0.2)
            if ref is not None:
                extra_flags.update({k: v for k, v in ref.items() if k in ("refused", "refused_by", "dock_guard", "charge")})
                return _result(False, False, str(ref.get("reason") or "dock_guard refused"))

        if self.is_stopped():
            extra_flags["stopped"] = True
            return _result(False, False, "stopped by /stop")

        video_acquired = False
        pt_lock = threading.Lock()
        pt_state: dict[str, Any] = {"inflight": False, "range_m": None, "ts": 0.0, "last_launch_t": -1e9, "last_tick": -99}

        def _maybe_query_depth_point(u_cur: float, v_cur: float, tick_i: int, now_m: float) -> None:
            if self.depth_point is None:
                return
            with pt_lock:
                if pt_state["inflight"]:
                    return
                if (tick_i - pt_state["last_tick"]) < self.point_every_ticks and (
                    now_m - pt_state["last_launch_t"]
                ) < self.point_min_interval_s:
                    return
                pt_state["inflight"] = True
                pt_state["last_launch_t"] = now_m
                pt_state["last_tick"] = tick_i

            def _worker():
                try:
                    pt = self.depth_point(u_cur, v_cur)
                    if isinstance(pt, dict) and pt.get("ok") and not pt.get("view_blocked"):
                        rm = pt.get("range_m")
                        if isinstance(rm, (int, float)) and math.isfinite(rm):
                            with pt_lock:
                                pt_state["range_m"] = float(rm)
                                pt_state["ts"] = self.clock()
                except Exception:
                    pass
                finally:
                    with pt_lock:
                        pt_state["inflight"] = False

            threading.Thread(target=_worker, name="servo-dpt", daemon=True).start()

        try:
            # 1. Hold scoped "servo" video lease
            if self.acquire_video is not None:
                video_acquired = True
                if not self.acquire_video(max_s + 15.0):
                    return _result(False, False, "robot video is not running")

            # 2. Wake/wait for DepthGuard readiness BEFORE sampling stall baseline!
            if self.wait_depth_ready is not None:
                d_ok, d_info = self.wait_depth_ready()
                if self.is_stopped():
                    extra_flags["stopped"] = True
                    return _result(False, False, "stopped by /stop")
                if not d_ok:
                    extra_flags["stopped_by_guard"] = True
                    return _result(False, False, f"depth_guard: {d_info.get('reason') or 'not ready'}")

            # 3. Warm up idle motor link before sampling electrical stall baseline
            if self.warmup is not None:
                self.warmup()
                if self.is_stopped():
                    extra_flags["stopped"] = True
                    return _result(False, False, "stopped by /stop")

            # Sample electrical current baseline POST-wait_ready() + POST-warmup() (cancels IR +0.29A)
            stall_base_i = self._sample_stall_baseline()
            t_wall_move_start: Optional[float] = None
            moving_s = 0.0

            # 4. Initialize visual tracker (for patch / dock modes)
            tracker: Any = None
            last_frame_seq = 0
            if mode in ("patch", "dock"):
                if self.frame_source is None:
                    return _result(False, False, "no frame source available")
                fr0 = ensure_rgb_frame(self.frame_source(frame_wait_s, 0))
                if fr0 is None:
                    return _result(False, False, "no video frame received")
                last_frame_seq = fr0.seq
                if mode == "patch":
                    tracker = PatchTracker(u, v, bbox=bbox, color_hint=color_hint, min_conf=min_conf)
                else:
                    tracker = DockDetectorTracker(u, v, bbox=bbox, min_conf=min_conf)
                init_res = tracker.init_from_frame(fr0)
                if not init_res.get("ok"):
                    return _result(False, False, "target_lost")
                final_err_deg = (float(init_res["u"]) - 0.5) * hfov_deg
                # Kick off initial metric /depth/point lookup synchronously (fast) if available
                if self.depth_point is not None:
                    try:
                        pt0 = self.depth_point(float(init_res["u"]), float(init_res["v"]))
                        if isinstance(pt0, dict) and pt0.get("ok") and not pt0.get("view_blocked"):
                            rm0 = pt0.get("range_m")
                            if isinstance(rm0, (int, float)) and math.isfinite(rm0):
                                start_dist_m = float(rm0)
                                end_dist_m = float(rm0)
                                with pt_lock:
                                    pt_state["range_m"] = float(rm0)
                                    pt_state["ts"] = self.clock()
                                    pt_state["last_launch_t"] = self.clock()
                                    pt_state["last_tick"] = 0
                    except Exception:
                        pass

            # 5. Main 10-12 Hz closed-loop servo loop
            t_loop0 = self.clock()
            t_start = t_loop0  # measure control loop elapsed/Hz cleanly from loop start
            prev_ly = 0.0
            prev_rx = 0.0
            prev_err: Optional[float] = final_err_deg
            est_yaw_deg = 0.0
            lost_streak = 0
            aligned_streak = 0
            last_tick_t = t_loop0
            last_pt_range: Optional[float] = start_dist_m
            path_at_last_pt = 0.0
            blind_depth_streak = 0

            while True:
                now = self.clock()
                if self.is_stopped():
                    extra_flags["stopped"] = True
                    return _result(False, False, "stopped by /stop")
                if (now - t_loop0) >= max_s:
                    return _result(False, False, "timeout")

                dt_s = max(0.01, now - last_tick_t) if ticks > 0 else self.tick_s
                last_tick_t = now
                ticks += 1

                # Refresh video lease periodically on longer glides
                if self.acquire_video is not None and (ticks % 25) == 0:
                    self.acquire_video(max_s + 15.0)

                # --- A. Visual tracking update (patch / dock) ---
                track_ok = True
                if tracker is not None and self.frame_source is not None:
                    fr = ensure_rgb_frame(self.frame_source(min(0.05, self.tick_s * 0.5), last_frame_seq))
                    if fr is not None:
                        last_frame_seq = fr.seq
                        tr = tracker.update(fr)
                        if tr.get("ok"):
                            lost_streak = 0
                            err_deg = (float(tr["u"]) - 0.5) * hfov_deg
                            final_err_deg = err_deg
                            _maybe_query_depth_point(float(tr["u"]), float(tr["v"]), ticks, now)
                        else:
                            track_ok = False
                            lost_streak += 1
                    else:
                        # No new frame yet on this tick; keep last error unless stream stalls
                        err_deg = 0.0 if final_err_deg is None else final_err_deg
                    if lost_streak >= self.target_lost_ticks:
                        return _result(False, False, "target_lost")
                    if not track_ok:
                        # Hold still while confirming whether target reappears (never drive blind!)
                        prev_ly, prev_rx = 0.0, 0.0
                        self.send_motor(ly=0.0, rx=0.0, lx=0.0, ry=0.0)
                        rem_slp = (now + self.tick_s) - self.clock()
                        if rem_slp > 0.0:
                            self.sleep(rem_slp)
                        continue
                else:
                    # Bearing mode: desired bearing minus integrated yaw
                    err_deg = float(bearing_deg or 0.0) - est_yaw_deg
                    final_err_deg = err_deg

                # --- B. Live depth reading + fail-closed safety ---
                raw_dl = None
                try:
                    raw_dl = self.depth_live()
                except Exception:
                    raw_dl = None
                dl = parse_depth_live(raw_dl)

                depth_err_reason: Optional[str] = None
                if not dl["ok"]:
                    depth_err_reason = dl.get("reason") or "depth unavailable"
                elif dl["view_blocked"]:
                    depth_err_reason = "view_blocked"
                else:
                    ft = dl.get("frame_t")
                    if ft is not None and (self.wall_clock() - ft) > self.stale_s:
                        depth_err_reason = f"depth stale ({self.wall_clock() - ft:.2f}s)"
                    elif dl["free_ahead_m"] is None:
                        depth_err_reason = "distance ahead unknown (no floor scale)"

                if depth_err_reason is not None:
                    if depth_err_reason == "view_blocked":
                        # During pure in-place centering rotation toward an off-center target/dock,
                        # allow up to 3 transient view_blocked ticks while rotating AWAY with ly=0.
                        if mode in ("dock", "patch") and abs(err_deg) > 15.0 and blind_depth_streak < 3:
                            blind_depth_streak += 1
                            rx_rot = max(-0.62, min(0.62, math.copysign(0.55, err_deg)))
                            prev_ly, prev_rx = 0.0, rx_rot
                            self._stream_motor_tick(0.0, rx_rot, now)
                            continue
                        extra_flags["stopped_by_guard"] = True
                        extra_flags["view_blocked"] = True
                        return _result(False, False, "view_blocked")
                    blind_depth_streak += 1
                    # Fail-closed immediately on hard depth loss or after 2 consecutive stale ticks
                    if blind_depth_streak >= 2 or "unknown" in depth_err_reason or "unavailable" in depth_err_reason:
                        extra_flags["stopped_by_guard"] = True
                        return _result(False, False, f"depth_guard: {depth_err_reason}")
                    prev_ly, prev_rx = 0.0, 0.0
                    self.send_motor(ly=0.0, rx=0.0, lx=0.0, ry=0.0)
                    rem_slp = (now + self.tick_s) - self.clock()
                    if rem_slp > 0.0:
                        self.sleep(rem_slp)
                    continue
                blind_depth_streak = 0

                free_ahead_m = float(dl["free_ahead_m"])
                min_free_m = free_ahead_m if min_free_m is None else min(min_free_m, free_ahead_m)
                sectors = dl["sectors"]

                # --- C. Target metric distance estimation ---
                if mode == "bearing":
                    target_dist_m = max(0.0, float(dist_m or 0.0) - path_est_m)
                else:
                    with pt_lock:
                        pt_r = pt_state["range_m"]
                    if pt_r is not None and pt_r != last_pt_range:
                        last_pt_range = pt_r
                        path_at_last_pt = path_est_m
                    sec_r = sector_range_at(sectors, err_deg)
                    if last_pt_range is not None:
                        # Propagate last /depth/point range forward using smooth odometry between point updates
                        prop_r = max(0.05, last_pt_range - max(0.0, path_est_m - path_at_last_pt))
                        target_dist_m = min(prop_r, sec_r) if (sec_r is not None and abs(err_deg) <= 14.0) else prop_r
                    elif sec_r is not None:
                        target_dist_m = sec_r
                    else:
                        target_dist_m = free_ahead_m
                if start_dist_m is None and target_dist_m is not None:
                    start_dist_m = target_dist_m
                end_dist_m = target_dist_m

                # --- D. Arrival check ---
                if mode == "bearing":
                    if path_est_m >= max(0.0, float(dist_m or 0.0) - 0.03):
                        end_dist_m = max(0.0, float(dist_m or 0.0) - path_est_m)
                        return _result(True, True, "arrived")
                elif mode == "dock":
                    close_enough = (target_dist_m is not None and target_dist_m <= eff_stop_m + 0.03) or (
                        free_ahead_m <= eff_stop_m + 0.02 and abs(err_deg) <= center_tol_deg
                    )
                    if close_enough and abs(err_deg) <= center_tol_deg:
                        aligned_streak += 1
                        if aligned_streak >= 2 or ticks >= 2:
                            return _result(True, True, "arrived")
                    else:
                        aligned_streak = 0
                else:  # patch
                    close_enough = (target_dist_m is not None and target_dist_m <= eff_stop_m + 0.03) or (
                        free_ahead_m <= eff_stop_m + 0.02 and abs(err_deg) <= max(12.0, center_tol_deg * 2.0)
                    )
                    if close_enough and abs(err_deg) <= max(12.0, center_tol_deg * 2.0):
                        return _result(True, True, "arrived")

                # --- E. VFH-lite steering + smooth speed curve ---
                ctrl = compute_vfh_control(
                    err_deg=err_deg,
                    free_ahead_m=free_ahead_m,
                    target_dist_m=target_dist_m if mode != "bearing" else (target_dist_m + eff_stop_m),
                    sectors=sectors,
                    stop_m=eff_stop_m,
                    mode=mode,
                    avoid_overhangs=avoid_overhangs,
                    max_ly=max_ly,
                    prev_err_deg=prev_err,
                    dt_s=dt_s,
                    prev_ly=prev_ly,
                    prev_rx=prev_rx,
                    center_tol_deg=center_tol_deg,
                )
                prev_err = err_deg
                ly_cmd, rx_cmd = float(ctrl["ly"]), float(ctrl["rx"])

                # Progressive DepthGuard check before commanding forward motion
                base_stop = float(self.base_stop_free())
                eff_free_chk = ctrl["eff_free_m"] if ctrl["eff_free_m"] is not None else free_ahead_m
                if ly_cmd > 0.0:
                    prog_stop = float(self.progressive_stop(base_stop, ly_cmd))
                    if eff_free_chk < prog_stop:
                        # In dock/patch mode when close & centered, treat as clean arrival instead of fault
                        if mode in ("patch", "dock") and eff_free_chk <= eff_stop_m + 0.04 and abs(err_deg) <= max(10.0, center_tol_deg):
                            return _result(True, True, "arrived")
                        extra_flags["stopped_by_guard"] = True
                        extra_flags["stop_free_m"] = prog_stop
                        return _result(
                            False, False,
                            f"depth_guard: too close ({eff_free_chk:.2f}m < stop_free_m {prog_stop:.2f}m)",
                        )
                elif abs(err_deg) <= 32.0:
                    # Forward motion was zeroed because an obstacle/overhang blocked the path short of goal
                    crawl_stop = float(self.progressive_stop(base_stop, 0.36))
                    if mode == "bearing" and eff_free_chk <= max(eff_stop_m, crawl_stop):
                        extra_flags["stopped_by_guard"] = True
                        extra_flags["stop_free_m"] = crawl_stop
                        return _result(
                            False, False,
                            f"depth_guard: blocked ahead ({eff_free_chk:.2f}m <= {max(eff_stop_m, crawl_stop):.2f}m)",
                        )
                    if mode in ("patch", "dock") and eff_free_chk < crawl_stop and (
                        target_dist_m is None or target_dist_m > eff_stop_m + 0.12
                    ):
                        extra_flags["stopped_by_guard"] = True
                        extra_flags["stop_free_m"] = crawl_stop
                        return _result(
                            False, False,
                            f"depth_guard: obstacle blocking path ({eff_free_chk:.2f}m < {crawl_stop:.2f}m)",
                        )

                # Dock guard check for any commanded turn/back
                if self.dock_refusal is not None and (rx_cmd != 0.0 or ly_cmd < 0.0):
                    ref = self.dock_refusal(ly_cmd, rx_cmd)
                    if ref is not None:
                        extra_flags.update({k: v for k, v in ref.items() if k in ("refused", "refused_by", "dock_guard", "charge")})
                        return _result(False, False, str(ref.get("reason") or "dock_guard refused"))

                # Arm background DepthGuard for forward sub-frames
                if self.guard_arm is not None:
                    self.guard_arm(ly_cmd if ly_cmd > 0.0 else None, self.tick_s + 0.25 if ly_cmd > 0.0 else 0.0)

                # --- F. Stream smooth 20 ms motor sub-frames across this tick ---
                tick_end = now + self.tick_s
                sub_start = self.clock()
                while True:
                    if self.is_stopped():
                        extra_flags["stopped"] = True
                        return _result(False, False, "stopped by /stop")

                    if self.guard_trip is not None:
                        trp = self.guard_trip()
                        if trp is not None:
                            extra_flags["stopped_by_guard"] = True
                            return _result(False, False, f"depth_guard: {trp.get('reason') or 'guard trip'}")

                    # Arc-weighted electrical ΔI stall check
                    if ly_cmd != 0.0 or rx_cmd != 0.0:
                        if t_wall_move_start is None:
                            t_wall_move_start = self.wall_clock()
                    if (
                        stall_base_i is not None
                        and abs(ly_cmd) >= self.stall_min_ly
                        and moving_s >= self.stall_warmup_s
                        and self.battery_sample is not None
                    ):
                        bs = self.battery_sample()
                        if bs is not None and bs[2] == 0 and (
                            t_wall_move_start is None or bs[1] > t_wall_move_start + 0.15
                        ):
                            delta_i = abs(float(bs[0])) - stall_base_i
                            if max_stall_delta_a is None or delta_i > max_stall_delta_a:
                                max_stall_delta_a = delta_i
                            thr_a = float(self.stall_threshold(ly_cmd, rx_cmd))
                            if delta_i >= thr_a:
                                extra_flags["stopped_by_stall"] = True
                                extra_flags["stall_threshold_a"] = thr_a
                                return _result(
                                    False, False,
                                    f"electrical stall: ΔI +{delta_i:.2f} A >= {thr_a:.2f} A at ly={ly_cmd:+.2f} rx={rx_cmd:+.2f}",
                                )

                    self.send_motor(ly=ly_cmd, rx=rx_cmd, lx=0.0, ry=0.0)
                    now_sub = self.clock()
                    step_dt = max(0.0, min(self.motor_frame_s, tick_end - now_sub))
                    if step_dt <= 1e-4:
                        break
                    self.sleep(step_dt)
                    after_sub = self.clock()
                    actual_dt = max(0.0, after_sub - now_sub)
                    if ly_cmd > 0.0:
                        moving_s += actual_dt
                        path_est_m += calibrated_speed_mps(ly_cmd) * actual_dt
                        if self.path_note is not None:
                            self.path_note(ly_cmd, actual_dt)
                    if rx_cmd != 0.0:
                        est_yaw_deg += calibrated_yaw_rate_dps(ly_cmd, rx_cmd) * actual_dt
                    if after_sub >= tick_end - 1e-4:
                        break

                prev_ly, prev_rx = ly_cmd, rx_cmd
                if ticks == 1 and (self.clock() - sub_start) == 0.0:
                    # Handle instant synthetic clocks cleanly without spinning infinitely
                    if ly_cmd > 0.0:
                        moving_s += self.tick_s
                        path_est_m += calibrated_speed_mps(ly_cmd) * self.tick_s
                    if rx_cmd != 0.0:
                        est_yaw_deg += calibrated_yaw_rate_dps(ly_cmd, rx_cmd) * self.tick_s
        finally:
            self._hard_stop()
            if video_acquired and self.release_video is not None:
                try:
                    self.release_video()
                except Exception:
                    pass
