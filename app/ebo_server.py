"""
EBO-SE bridge supervisor.

IMPORTANT — PERMANENT DEPLOYMENT CONSTRAINT (DO NOT VIOLATE):
OVERHEAD CAMERA AND PIXEL 3 ARE NOT PERMANENT INFRASTRUCTURE.
THE LAB ARENA IS NOT A PERMANENT ENVIRONMENT.
IN REAL DEPLOYMENT, ROBOTS MOVE AUTONOMOUSLY ACROSS AN APARTMENT USING ONLY THEIR OWN ONBOARD SENSORS (ONBOARD CAMERA, ONBOARD DEPTH, IMU, ULTRASONIC, ODOMETRY), WITHOUT OVERHEAD CAMERA AND WITHOUT PIXEL 3.
OVERHEAD CAMERA AND PIXEL 3 ARE STRICTLY TEMPORARY CALIBRATION AND TESTING HELPERS ONLY — NEVER REQUIRED RUNTIME DEPENDENCIES AND NEVER TO BE BUILT INTO PERMANENT NAVIGATION OR WORLD-MAP FEATURES.

Spawns mediamtx (RTSP/WebRTC/HLS server), ffmpeg (H.265 passthrough, no transcode)
and the native ebo_bridge. Forwards video frames to ffmpeg, parses inbound status
(battery), exposes a small authenticated control API + web panel, and (optionally)
publishes Home Assistant entities over MQTT.

Required env:  EBO_LICENSE EBO_UID EBO_AUTHKEY EBO_IDENTITY EBO_TOKEN
Stream auth:   EBO_STREAM_USER EBO_STREAM_PASS         (mediamtx)
Web panel:     EBO_WEB_USER EBO_WEB_PASS               (HTTP basic; disabled if unset)
MQTT:          EBO_MQTT_HOST [EBO_MQTT_PORT EBO_MQTT_USER EBO_MQTT_PASS]
Other:         EBO_DIR (/opt/ebo)  EBO_PORT (8000)  EBO_BIND (127.0.0.1)
"""
import asyncio, os, json, math, time, struct, threading, subprocess, secrets, socket, base64, urllib.request, urllib.error, http.cookiejar, tempfile
from dataclasses import replace
from pathlib import Path
from fastapi import FastAPI, Body, Depends, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, HTMLResponse, JSONResponse, Response, StreamingResponse
from starlette.background import BackgroundTask
from starlette.concurrency import run_in_threadpool
from starlette.requests import HTTPConnection
from pydantic import BaseModel, Field
import uvicorn
from typing import Optional

from ebo_mavlink import (FrameBuilder, MAVLinkV1Stream, TimedTask,
                         decode_telemetry, parse_parameter_value,
                         parse_file_server_info, parse_task_ack, parse_timed_task)
from ebo_media import EboMediaClient, MediaProtocolError
import ebo_cmdlog as cmdlog

EBO_DIR = os.environ.get("EBO_DIR", "/opt/ebo")
PORT = int(os.environ.get("EBO_PORT", "8000"))
# Bind the web panel to loopback by default: it is reached through the Cloudflare
# tunnel (or a reverse proxy), not exposed directly on the LAN. Set EBO_BIND=0.0.0.0
# to expose it on the LAN instead.
BIND_HOST = os.environ.get("EBO_BIND", "127.0.0.1")
# Robot audio (listen-only). EBO_AUDIO controls whether it is also muxed into the legacy
# combined /ebo path. The independent /ebo_audio path is always published, so hearing remains
# available when video is stopped (G.711 8 kHz mono; use EBO_AUDIO_FMT=alaw if distorted).
AUDIO_ON = os.environ.get("EBO_AUDIO", "0") == "1"
AUDIO_FMT = os.environ.get("EBO_AUDIO_FMT", "mulaw")   # mulaw | alaw
AUDIO_RATE = os.environ.get("EBO_AUDIO_RATE", "8000")
# Audio processing (ffmpeg -af). Default "none" = raw G.711 passthrough (PCMU), lowest latency —
# this is the smooth, real-time path. Setting a filter chain enables denoise/volume but transcodes
# to Opus, which adds latency (the player then delays video to stay A/V-synced). Opt-in only, e.g.:
#   EBO_AUDIO_FILTER=highpass=f=200,afftdn=nr=20,dynaudnorm=g=11:m=15,alimiter=limit=0.9
AUDIO_FILTER = os.environ.get("EBO_AUDIO_FILTER", "none")
RTSP_PATH = "ebo"
RTSP_AUDIO_PATH = "ebo_audio"
VIDEO_READY_TIMEOUT = float(os.environ.get("EBO_VIDEO_READY_TIMEOUT", "12"))
VIDEO_QUALITY_IOCTL = int(os.environ.get("EBO_VIDEO_QUALITY_IOCTL", "0x990a"), 0)
if VIDEO_QUALITY_IOCTL not in (0x9906, 0x990a):
    raise ValueError("EBO_VIDEO_QUALITY_IOCTL must be 0x9906 or 0x990a")
VIDEO_QUALITY_PROFILES = {
    "auto": (0, 0, "adaptive"),
    "high": (1, 4096, "1920x1080"),
    "medium": (2, 1500, "848x480"),
    "low": (3, 768, "848x480"),
}
STREAM_USER = os.environ.get("EBO_STREAM_USER", "ebo")
STREAM_PASS = os.environ.get("EBO_STREAM_PASS", "")
WEB_USER = os.environ.get("EBO_WEB_USER")
WEB_PASS = os.environ.get("EBO_WEB_PASS")

def _has_param_set(data, codec):
    """True if an Annex-B frame carries codec parameter sets, i.e. is a clean
    point for ffmpeg to start: HEVC VPS(32)/SPS(33), H.264 SPS(7)."""
    i, n = 0, len(data)
    while i + 4 < n:
        if data[i] == 0 and data[i+1] == 0 and (data[i+2] == 1 or (data[i+2] == 0 and i+3 < n and data[i+3] == 1)):
            j = i + (3 if data[i+2] == 1 else 4)
            if j < n:
                if codec == 80:                       # HEVC
                    t = (data[j] >> 1) & 0x3F
                    if t == 32 or t == 33:
                        return True
                else:                                 # H.264
                    if (data[j] & 0x1F) == 7:
                        return True
            i = j
        else:
            i += 1
    return False

# ---------------- MAVLink builders (control over RDT) ----------------
def mavlink_crc(data, crc_extra):
    crc = 0xFFFF
    for b in data:
        t = b ^ (crc & 0xFF); t = (t ^ (t << 4)) & 0xFF
        crc = ((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    t = crc_extra ^ (crc & 0xFF); t = (t ^ (t << 4)) & 0xFF
    crc = ((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return crc

def _frame(msgid, payload, crc_extra):
    hdr = bytes([len(payload), 0, 0, 0, msgid])
    return bytes([0xfe]) + hdr + payload + struct.pack('<H', mavlink_crc(hdr + payload, crc_extra))

def motor_frame(ly=0.0, rx=0.0, lx=0.0, ry=0.0, buttons=0):
    # Public bridge convention: positive ly is forward. ROLA's native vertical
    # joystick coordinate has the opposite sign, so msg 202 carries -ly.
    return _frame(202, struct.pack('<ffff', lx, -ly, rx, ry) + bytes([buttons & 0xFF]), 211)

# ---- motor frame timing + warm-up (turn calibration 2026-10-03, porch repo tools/turncal) ----
# ROLA streams msg 202 every ~50 ms; the bridge now uses EBO_MOTOR_FRAME_S (default 20 ms) so a
# move lasts the requested duration rounded to the nearest frame instead of floored to 50 ms steps
# (run6: 0.08 s -> 0.058 s, 0.14 s -> 0.109 s). Measured (run5): from an idle link the robot starts a
# move 0-0.25 s late (onset sd 85 ms, some pulses lost); after 0.6 s of zero-motion frames the onset
# sd is ~25 ms. So every move from idle (no motor frame for > EBO_WARMUP_IDLE_S) is preceded by
# EBO_WARMUP_S of zero-motion frames. EBO_WARMUP_S=0 turns the warm-up off.
MOTOR_FRAME_S = min(0.1, max(0.01, float(os.environ.get("EBO_MOTOR_FRAME_S", "0.02"))))
WARMUP_S = max(0.0, float(os.environ.get("EBO_WARMUP_S", "0.6")))
WARMUP_IDLE_S = max(0.0, float(os.environ.get("EBO_WARMUP_IDLE_S", "1.0")))
_motor_last_t = 0.0                 # monotonic time of the last motor frame sent
_warm_lock = threading.Lock()       # /drive: only one call performs a warm-up


def send_motor(ly=0.0, rx=0.0, lx=0.0, ry=0.0, buttons=0):
    """Send one msg-202 motor frame and remember when (for the idle warm-up)."""
    global _motor_last_t
    bridge.send_rdt(motor_frame(ly=ly, rx=rx, lx=lx, ry=ry, buttons=buttons))
    _motor_last_t = time.monotonic()


def _sleep_until(t):
    d = t - time.monotonic()
    if d > 0:
        time.sleep(d)


def motor_frame_count(duration):
    """Frames for a move of `duration` s: rounded to the nearest frame, at least one."""
    return max(1, int(round(duration / MOTOR_FRAME_S)))


def link_idle():
    return WARMUP_S > 0 and (time.monotonic() - _motor_last_t) > WARMUP_IDLE_S


def warmup_if_idle():
    """Zero-motion frames for WARMUP_S when the motor link has been idle; returns seconds spent."""
    if not link_idle():
        return 0.0
    t0 = time.monotonic()
    n = max(1, int(round(WARMUP_S / MOTOR_FRAME_S)))
    with cmdlog.origin("warmup"):
        for i in range(n):
            send_motor()
            _sleep_until(t0 + (i + 1) * MOTOR_FRAME_S)
    return round(time.monotonic() - t0, 2)


def param_set_frame(group, key, value, ptype=11):
    pid = f"{group}-{key}".encode()[:32].ljust(32, b'\x00')
    return _frame(229, struct.pack('<f', value) + bytes([255, 3]) + pid + bytes([ptype]), 208)

def command_frame(command):
    return _frame(200, struct.pack('<H', command) + bytes([255, 1]), 196)

CMD_DOCK = 40154
# ROLA: direct live controls plus SEDeviceInfoFragment -> AirAutoFragment ->
# LiveViewModel.r(). These are firmware-owned, self-terminating motions. Keep
# the public names explicit: accepting arbitrary command IDs here would bypass
# the API's movement safety boundary. "rocket" is the familiar name for
# ROLA's "Rush Forward" control; both names map to the same command.
SPECIAL_MOTION_COMMANDS = {
    "big_circle": 40115, "rotate": 40115, "donut": 40115,
    "straight_line": 40116, "rush_forward": 40116, "rocket": 40116,
    "swing": 40129, "shake": 40129,
    "spin": 40164, "race": 40165, "excited": 40166,
    "relaxed": 40167, "little_monster": 40168,
}
MAVLINK = FrameBuilder()

# Device info (captured; for a community release these would be queried at runtime via MAVLink)
DEVICE_INFO = {
    "name": os.environ.get("EBO_NAME", "EBO-SE"),
    "model": "EBO SE",
    "sn": os.environ.get("EBO_SN", ""),
    "fsn": os.environ.get("EBO_FSN", ""),
    "mcu_version": os.environ.get("EBO_MCU", ""),
    "camera_version": os.environ.get("EBO_CAMFW", ""),
    "uid": os.environ.get("EBO_UID", ""),
    "wifi_ssid": os.environ.get("EBO_SSID", ""),
    "ip": os.environ.get("EBO_ROBOT_IP", ""),
    "mac": os.environ.get("EBO_MAC", ""),
}

PARAM_TOGGLES = {
    "eyes_on": ("display", "enable", 1.0), "eyes_off": ("display", "enable", 0.0),
    "night_auto": ("video", "night_vision", 0.0),
    "day": ("video", "night_vision", 1.0), "night_off": ("video", "night_vision", 1.0),
    "night_on": ("video", "night_vision", 2.0),
    "avoid_on": ("control", "auto_avoidance", 1.0), "avoid_off": ("control", "auto_avoidance", 0.0),
    "fall_on": ("control", "fallarrest", 1.0), "fall_off": ("control", "fallarrest", 0.0),
    "patrol_on": ("security_patrol", "enable", 1.0), "patrol_off": ("security_patrol", "enable", 0.0),
    "sleep": ("power", "sleep", 1.0), "wake": ("power", "sleep", 0.0),
}

# Parameters verified in the ROLA APK for EBO SE.  The type is MAVLink's
# parameter type value; min/max are UI/API safeguards, not protocol limits.
PARAMETERS = {
    "display-enable": {"type": 11, "min": 0, "max": 1},
    "video-night_vision": {"type": 6, "min": 0, "max": 2},
    "control-auto_avoidance": {"type": 11, "min": 0, "max": 1},
    "control-fallarrest": {"type": 11, "min": 0, "max": 1},
    "control-speed": {"type": 6, "min": 0, "max": 100},
    "audio-volume": {"type": 6, "min": 0, "max": 100},
    "audio-call_volume": {"type": 6, "min": 0, "max": 100},
    "security_patrol-enable": {"type": 11, "min": 0, "max": 1},
    "security_fixed-enable": {"type": 11, "min": 0, "max": 1},
    "security_fixed-notification": {"type": 11, "min": 0, "max": 1},
    "security_fixed-notify": {"type": 11, "min": 0, "max": 1},
    "security_fixed-notify_interval": {"type": 6, "min": -1, "max": 3600},
    "security_fixed-range_point1_x": {"type": 6, "min": 0, "max": 100},
    "security_fixed-range_point1_y": {"type": 6, "min": 0, "max": 100},
    "security_fixed-range_point2_x": {"type": 6, "min": 0, "max": 100},
    "security_fixed-range_point2_y": {"type": 6, "min": 0, "max": 100},
    "security_fixed-sensitivity": {"type": 6, "min": 0, "max": 4},
    "power-sleep": {"type": 11, "min": 0, "max": 1},
}

def lan_ip():
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]; s.close(); return ip
    except Exception:
        return "127.0.0.1"


class Bridge:
    def __init__(self):
        self.frame_count = 0
        self.last_frame = 0.0   # time.time() of the last video frame (for awake/sleep detection)
        self.audio_codec = None # codec_id of inbound audio frames (discovered at runtime)
        self.audio_flags = None # TUTK audio flags (sample rate / bits / channel)
        self.audio_count = 0
        self.last_audio = 0.0
        self.connected = False
        self.codec_name = None
        self.battery = -1
        self.charge = -1   # 0 = unplugged, 1 = charging/docked
        self.on_status = None   # callback(battery, charge) for MQTT
        self.on_state = None    # callback(kind, name, value) for MQTT/other integrations
        self.parameters = {}
        self.parameter_meta = {}
        self.telemetry = {}
        self.telemetry_updated = {}   # name -> unix time of the last frame that carried it
        self.raw_ids = {}             # MAVLink id -> {"count", "last", "len"} (diagnostics)
        self.timed_tasks = {1: {}, 2: {}, 3: {}}
        self._task_list_counts = {1: None, 2: None, 3: None}
        self.last_task_ack = None
        self.file_server_info = None
        self.video_enabled = True
        self.audio_enabled = True
        self.video_quality = None
        self.video_quality_updated = 0.0
        self._video_last_use = time.monotonic()
        self._video_leases = {}             # holder -> monotonic expiry
        self._video_lease_lock = threading.Lock()
        self._idle_power_save = False       # True when Tier-1 idle turned IR LEDs + eyes off
        self._saved_night_vision = None
        self._saved_eyes = None
        self._saved_audio_enabled = None
        self._published_frame_count = 0
        self._last_published_frame = 0.0
        self._video_start_publish_count = -1
        self._media_lock = threading.Lock()
        self._autoreturn_saved_task = None
        self._mav_stream = MAVLinkV1Stream()
        self._state_condition = threading.Condition()
        self._ctrl_r, self._ctrl_w = os.pipe()
        self._a_r, self._a_w = os.pipe()    # robot audio -> ffmpeg second input
        os.set_inheritable(self._a_r, True)
        os.set_blocking(self._a_w, False)   # never block: drop audio if ffmpeg lags
        self._ao_r, self._ao_w = os.pipe()  # robot audio -> independent audio-only ffmpeg
        os.set_inheritable(self._ao_r, True)
        os.set_blocking(self._ao_w, False)
        self._a_buf = bytearray()           # jitter buffer for robot audio
        self._a_lock = threading.Lock()
        self._ctrl_lock = threading.Lock()  # keep fd3 frames atomic across HTTP/WebSocket threads
        self._speaker_ready = threading.Event()
        # set when the native side reports "speaker stopped" (robot session lost, e.g. a mobile-data
        # gap): the /ws/talk handler then closes so ebo-eye reopens a fresh speaker session
        self._speaker_lost = threading.Event()
        self._speaker_error = None
        self._speaker_state_lock = threading.Lock()
        self._initial_refresh_started = False
        self._running = True
        self._ff_primed = False   # becomes True once ffmpeg has been fed an HEVC keyframe
        self.paused = False       # when True the native bridge is stopped, freeing the robot for the app
        self._start_mediamtx()
        time.sleep(0.6)
        self._start_ffmpeg()
        self._start_audio_ffmpeg()
        self._start_bridge()
        threading.Thread(target=self._read_frames, daemon=True).start()
        threading.Thread(target=self._log_stderr, args=(self.proc,), daemon=True).start()
        threading.Thread(target=self._audio_feeder, daemon=True).start()
        threading.Thread(target=self._video_idle_watchdog, daemon=True).start()

    def is_docked(self) -> bool:
        """True when EBO SE telemetry reports charging or docked on pad."""
        tel = getattr(self, "telemetry", None) or {}
        bat = tel.get("battery") or {}
        hb = tel.get("heartbeat") or {}
        return bat.get("charge_status") == 1 or bool(hb.get("docked_bit"))

    def _video_idle_watchdog(self):
        idle_s = float(os.environ.get("EBO_VIDEO_IDLE_S", "30"))
        while self._running:
            time.sleep(5.0)
            if not self.connected or self.paused:
                continue
            # Keep EBO's green/orange responder heartbeat LED visible while docked on charger.
            eyes_off_docked = os.environ.get("EBO_IDLE_EYES_OFF_DOCKED", "0").strip().lower() in (
                "1", "true", "yes", "on",
            )
            if getattr(self, "_idle_power_save", False) and not eyes_off_docked and self.is_docked():
                cur_eyes = self.parameters.get("display-enable") if hasattr(self, "parameters") else None
                if cur_eyes is not None and abs(float(cur_eyes) - 1.0) > 0.01:
                    try:
                        self.send_rdt(MAVLINK.param_set("display", "enable", 1.0,
                                                        PARAMETERS["display-enable"]["type"]))
                        self._saved_eyes = None
                        print("[power] docked -> restored display/enable=1.0 (responder heartbeat LED on)", flush=True)
                    except Exception:
                        pass
            if idle_s <= 0 or not self.video_enabled:
                continue
            now = time.monotonic()
            with self._video_lease_lock:
                self._video_leases = {k: v for k, v in self._video_leases.items() if v > now}
                active_leases = bool(self._video_leases)
                last_use = self._video_last_use
            if active_leases or (now - last_use) < idle_s:
                continue
            if dockwatch is not None and dockwatch.status().get("active"):
                continue
            if guard is not None and time.monotonic() < guard.poll_until:
                continue
            if _turn_lock.locked() or _servo_lock.locked():
                continue
            try:
                self.set_video(False)
                print(f"[power] video idle {idle_s:.0f}s -> stopped + Tier-1 power save (IR/eyes off)", flush=True)
            except Exception as e:
                print(f"[power] idle video stop failed: {e}", flush=True)

    def touch_video(self, holder: str = None, ttl_s: float = 0.0):
        lock = getattr(self, "_video_lease_lock", None)
        if lock is None:
            return
        now = time.monotonic()
        with lock:
            self._video_last_use = now
            if holder and ttl_s > 0:
                self._video_leases[holder] = now + min(300.0, float(ttl_s))

    def release_video_lease(self, holder: str):
        lock = getattr(self, "_video_lease_lock", None)
        if lock is None:
            return
        with lock:
            self._video_leases.pop(holder, None)

    def _ps_state_path(self):
        return os.path.join(EBO_DIR, "power_save_saved.json")

    def _enter_video_power_save(self, force: bool = False):
        if getattr(self, "_idle_power_save", False) or not getattr(self, "connected", False) or getattr(self, "paused", False):
            return
        if not hasattr(self, "parameters"):
            return
        ir_off = os.environ.get("EBO_IDLE_IR_OFF", "1") != "0"
        eyes_off_docked = os.environ.get("EBO_IDLE_EYES_OFF_DOCKED", "0").strip().lower() in (
            "1", "true", "yes", "on",
        )
        docked_now = self.is_docked()
        eyes_off = (os.environ.get("EBO_IDLE_EYES_OFF", "1") != "0") and (eyes_off_docked or not docked_now)
        audio_off = os.environ.get("EBO_IDLE_AUDIO_OFF", "0").strip().lower() in ("1", "true", "yes", "on")
        saved = {}
        if ir_off:
            cur_nv = self.parameters.get("video-night_vision", 0.0)
            if getattr(self, "_saved_night_vision", None) is None:
                self._saved_night_vision = float(cur_nv)
            saved["video-night_vision"] = self._saved_night_vision
            if force or abs(float(cur_nv) - 1.0) > 0.01:
                try:
                    self.send_rdt(MAVLINK.param_set("video", "night_vision", 1.0,
                                                    PARAMETERS["video-night_vision"]["type"]))
                except Exception:
                    pass
        if eyes_off:
            cur_eyes = self.parameters.get("display-enable", 1.0)
            if getattr(self, "_saved_eyes", None) is None:
                self._saved_eyes = float(cur_eyes)
            saved["display-enable"] = self._saved_eyes
            if force or abs(float(cur_eyes) - 0.0) > 0.01:
                try:
                    self.send_rdt(MAVLINK.param_set("display", "enable", 0.0,
                                                    PARAMETERS["display-enable"]["type"]))
                except Exception:
                    pass
        elif docked_now and not eyes_off_docked:
            # Docked on charger: keep display/enable=1.0 so green/orange responder heartbeat LED stays visible.
            cur_eyes = self.parameters.get("display-enable")
            if cur_eyes is not None and abs(float(cur_eyes) - 1.0) > 0.01:
                try:
                    self.send_rdt(MAVLINK.param_set("display", "enable", 1.0,
                                                    PARAMETERS["display-enable"]["type"]))
                except Exception:
                    pass
            self._saved_eyes = None
        if audio_off:
            cur_audio = bool(getattr(self, "audio_enabled", True))
            if getattr(self, "_saved_audio_enabled", None) is None:
                self._saved_audio_enabled = cur_audio
            if force or cur_audio:
                try:
                    self.set_audio(False)
                except Exception:
                    pass
        if saved:
            try:
                with open(self._ps_state_path(), "w") as f:
                    json.dump(saved, f)
            except OSError:
                pass
        self._idle_power_save = True

    def _restore_leftover_power_save(self):
        path = self._ps_state_path()
        if not os.path.exists(path):
            return
        try:
            with open(path) as f:
                saved = json.load(f)
            if "video-night_vision" in saved:
                self.send_rdt(MAVLINK.param_set("video", "night_vision", float(saved["video-night_vision"]),
                                                PARAMETERS["video-night_vision"]["type"]))
            if "display-enable" in saved:
                self.send_rdt(MAVLINK.param_set("display", "enable", float(saved["display-enable"]),
                                                PARAMETERS["display-enable"]["type"]))
            os.unlink(path)
            print(f"[power] restored leftover power-save params on connect: {saved}", flush=True)
        except Exception as e:
            print(f"[power] leftover power-save restore failed: {e}", flush=True)

    def _exit_video_power_save(self):
        if not getattr(self, "_idle_power_save", False):
            return
        self._idle_power_save = False
        proc = getattr(self, "proc", None)
        if not getattr(self, "connected", False) or getattr(self, "paused", False) or not proc or proc.poll() is not None:
            self._saved_night_vision = None
            self._saved_eyes = None
            self._saved_audio_enabled = None
            return
        if getattr(self, "_saved_night_vision", None) is not None:
            try:
                self.send_rdt(MAVLINK.param_set("video", "night_vision", self._saved_night_vision,
                                                PARAMETERS["video-night_vision"]["type"]))
            except Exception:
                pass
            self._saved_night_vision = None
        if getattr(self, "_saved_eyes", None) is not None:
            try:
                self.send_rdt(MAVLINK.param_set("display", "enable", self._saved_eyes,
                                                PARAMETERS["display-enable"]["type"]))
            except Exception:
                pass
            self._saved_eyes = None
        if getattr(self, "_saved_audio_enabled", None) is not None:
            if self._saved_audio_enabled:
                try:
                    self.set_audio(True)
                except Exception:
                    pass
            self._saved_audio_enabled = None
        try:
            if os.path.exists(self._ps_state_path()):
                os.unlink(self._ps_state_path())
        except OSError:
            pass

    def _audio_feeder(self):
        # Emit smooth real-time G.711 to the independent audio publisher and, when enabled, the
        # legacy combined publisher. Silence keeps each RTSP path continuously readable.
        # Silence byte: 0xFF µ-law / 0xD5 A-law.
        rate = int(AUDIO_RATE); chunk = max(80, rate // 50); interval = chunk / rate   # ~20 ms
        silence = (b"\xff" if AUDIO_FMT == "mulaw" else b"\xd5") * chunk
        next_t = time.monotonic()
        last_audio_restart = 0.0
        while self._running:
            next_t += interval
            with self._a_lock:
                if len(self._a_buf) >= chunk:
                    out = bytes(self._a_buf[:chunk]); del self._a_buf[:chunk]
                elif self._a_buf:
                    out = bytes(self._a_buf) + silence[len(self._a_buf):]; self._a_buf.clear()
                else:
                    out = silence
            if self.audio_ff.poll() is not None and time.monotonic() - last_audio_restart >= 2.0:
                last_audio_restart = time.monotonic()
                self._restart_audio_ffmpeg()
            targets = (self._ao_w, self._a_w) if (AUDIO_ON and self.video_enabled) else (self._ao_w,)
            for target in targets:
                try: os.write(target, out)
                except (BlockingIOError, BrokenPipeError, OSError): pass
            d = next_t - time.monotonic()
            if d > 0: time.sleep(d)
            else: next_t = time.monotonic()

    def is_awake(self):
        # The camera only streams when the robot is awake; treat "a video frame within
        # the last few seconds" as awake, otherwise the robot is sleeping / camera off.
        return (time.time() - self.last_frame) < 6.0

    def _start_mediamtx(self):
        self.mtx = subprocess.Popen([os.path.join(EBO_DIR, "mediamtx"), os.path.join(EBO_DIR, "mediamtx.yml")],
                                    cwd=EBO_DIR, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        print("[supervisor] mediamtx pid", self.mtx.pid, flush=True)

    def _start_ffmpeg(self):
        # MediaMTX permits anonymous publishing only from loopback. Keep reader
        # credentials out of ffmpeg's process arguments and /proc command line.
        url = f"rtsp://127.0.0.1:8554/{RTSP_PATH}"
        cmd = ["ffmpeg", "-hide_banner", "-loglevel", "warning",
               "-fflags", "nobuffer", "-flags", "low_delay",
               "-analyzeduration", "500000", "-probesize", "1000000",
               "-thread_queue_size", "256", "-f", "hevc", "-i", "pipe:0"]
        pass_fds = ()
        if AUDIO_ON:
            # second input: raw G.711 from the robot, passed through as PCMU/PCMA (no transcode).
            # -max_interleave_delta 0 = emit packets immediately, never hold video to wait for
            # audio interleaving (that buffering was adding seconds of latency to both).
            if AUDIO_FILTER and AUDIO_FILTER.lower() != "none":
                aout = ["-af", AUDIO_FILTER, "-c:a", "libopus", "-application", "voip",
                        "-b:a", "24k", "-ar", "48000", "-ac", "1"]
            else:
                aout = ["-c:a", "copy"]   # raw G.711 passthrough (PCMU/PCMA), no processing
            cmd += ["-use_wallclock_as_timestamps", "1", "-thread_queue_size", "256",
                    "-f", AUDIO_FMT, "-ar", AUDIO_RATE, "-ac", "1", "-i", f"pipe:{self._a_r}",
                    "-map", "0:v", "-map", "1:a", "-c:v", "copy"] + aout + \
                   ["-max_interleave_delta", "0"]
            pass_fds = (self._a_r,)
        else:
            cmd += ["-c:v", "copy", "-an"]
        cmd += ["-f", "rtsp", "-rtsp_transport", "tcp", url]
        self.ff = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                                   stderr=subprocess.DEVNULL, pass_fds=pass_fds)
        print("[supervisor] ffmpeg pid", self.ff.pid, flush=True)

    def _start_audio_ffmpeg(self):
        """Publish robot microphone audio independently of the video muxer."""
        url = f"rtsp://127.0.0.1:8554/{RTSP_AUDIO_PATH}"
        cmd = ["ffmpeg", "-hide_banner", "-loglevel", "warning",
               "-fflags", "nobuffer", "-flags", "low_delay",
               "-use_wallclock_as_timestamps", "1", "-thread_queue_size", "256",
               "-f", AUDIO_FMT, "-ar", AUDIO_RATE, "-ac", "1", "-i", f"pipe:{self._ao_r}",
               "-map", "0:a", "-c:a", "copy", "-vn",
               "-f", "rtsp", "-rtsp_transport", "tcp", url]
        self.audio_ff = subprocess.Popen(cmd, stdin=subprocess.DEVNULL,
                                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                         pass_fds=(self._ao_r,))
        print("[supervisor] audio ffmpeg pid", self.audio_ff.pid, flush=True)

    def _restart_audio_ffmpeg(self):
        try: self.audio_ff.kill()
        except Exception: pass
        self._start_audio_ffmpeg()
        print("[supervisor] audio ffmpeg restarted", flush=True)

    def _restart_ffmpeg(self):
        # ffmpeg died (e.g. broken pipe). Restart it and re-sync at the next keyframe.
        try: self.ff.stdin.close()
        except Exception: pass
        try: self.ff.kill()
        except Exception: pass
        self._ff_primed = False
        self._start_ffmpeg()
        print("[supervisor] ffmpeg restarted", flush=True)

    def _start_bridge(self):
        linker = os.path.join(EBO_DIR, "bionic", "linker")
        bridge_name = os.environ.get("EBO_BRIDGE_BIN", "ebo_bridge")
        if os.path.basename(bridge_name) != bridge_name:
            raise ValueError("EBO_BRIDGE_BIN must be a filename")
        bridge = os.path.abspath(os.path.join(EBO_DIR, bridge_name))
        qemu = os.environ.get("EBO_QEMU")
        command = [qemu, linker, bridge] if qemu else [linker, bridge]
        env = dict(os.environ)
        env["EBO_LIB_DIR"] = os.path.join(EBO_DIR, "lib")
        env["EBO_IOCTL9930"] = os.path.join(EBO_DIR, "ioctl9930.bin")
        env["LD_LIBRARY_PATH"] = os.path.join(EBO_DIR, "bionic") + ":" + os.path.join(EBO_DIR, "lib")
        self.proc = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                    env=env, pass_fds=(self._ctrl_r,),
                                    preexec_fn=lambda: os.dup2(self._ctrl_r, 3))
        with self._speaker_state_lock:
            self._speaker_error = None
            self._speaker_ready.clear()
        print("[supervisor] bridge pid", self.proc.pid, flush=True)

    def pause_bridge(self):
        # Stop the native bridge -> releases the robot's single P2P session so the Enabot app
        # can connect. ffmpeg/mediamtx keep running; video just stops until resumed.
        if self.paused:
            return
        try: self._exit_video_power_save()
        except Exception: pass
        self.paused = True
        self.connected = False
        try: self.speaker_stop()
        except Exception: pass
        print("[supervisor] pausing bridge (releasing robot for the app)", flush=True)
        try: self.proc.terminate()
        except Exception: pass
        try: self.proc.wait(timeout=3)
        except Exception:
            try: self.proc.kill()
            except Exception: pass

    def resume_bridge(self):
        # Reconnect to the robot (will fail/retry while the native app still holds the session).
        if not self.paused:
            return
        self.paused = False
        self._ff_primed = False
        self._initial_refresh_started = False
        print("[supervisor] resuming bridge", flush=True)
        self._start_bridge()
        threading.Thread(target=self._read_frames, daemon=True).start()
        threading.Thread(target=self._log_stderr, args=(self.proc,), daemon=True).start()

    def _log_stderr(self, proc):
        for line in iter(proc.stderr.readline, b""):
            s = line.decode(errors="replace").rstrip()
            print("[bridge]", s, flush=True)
            if "session lost" in s or "IOTC connect" in s:
                self.connected = False
            if "connected" in s and "disconnected" not in s:
                self.connected = True
                if self.video_enabled:
                    self._restore_leftover_power_save()
                    if not getattr(self, "audio_enabled", True):
                        try: self.send_ioctl(0x0301, bytes(8))
                        except Exception: pass
                else:
                    try: self.send_ioctl(0x02ff, bytes(8))
                    except Exception: pass
                    self._idle_power_save = False
                    self._enter_video_power_save(force=True)
                    if not getattr(self, "audio_enabled", True) and os.environ.get("EBO_IDLE_AUDIO_OFF", "0").strip().lower() not in ("1", "true", "yes", "on"):
                        try: self.send_ioctl(0x0301, bytes(8))
                        except Exception: pass
                if not self._initial_refresh_started:
                    self._initial_refresh_started = True
                    threading.Thread(target=self.refresh_parameters, daemon=True).start()
            if "speaker stopped" in s:
                self._speaker_lost.set()
            if "speaker ready " in s:
                with self._speaker_state_lock:
                    self._speaker_error = None
                    self._speaker_ready.set()
            elif "avServStartEx speaker err=" in s:
                with self._speaker_state_lock:
                    self._speaker_error = s.rsplit("=", 1)[-1]
                    self._speaker_ready.set()
        if proc is self.proc:
            self.connected = False
            with self._speaker_state_lock:
                if not self._speaker_ready.is_set():
                    self._speaker_error = "bridge disconnected"
                    self._speaker_ready.set()

    def _read_frames(self):
        f = self.proc.stdout
        while self._running:
            hdr = f.read(5)
            if len(hdr) < 5:
                break
            n = struct.unpack("<I", hdr[:4])[0]; codec = hdr[4]
            data = f.read(n)
            if len(data) < n:
                break
            if codec == 0xFF:
                self._parse_status(data)   # inbound MAVLink (battery/status)
                continue
            if codec == 0xA0:              # audio frame: [codec_id:1][flags:1][data]
                if len(data) >= 2:
                    self.audio_codec, self.audio_flags = data[0], data[1]
                    self.audio_count += 1
                    self.last_audio = time.time()
                    if len(data) > 2:
                        with self._a_lock:
                            self._a_buf += data[2:]
                            if len(self._a_buf) > 1600:      # cap latency (~200ms): drop oldest
                                del self._a_buf[:len(self._a_buf) - 1600]
                continue
            with self._state_condition:
                self.frame_count += 1
                self.last_frame = time.time()
            self.codec_name = "hevc" if codec == 80 else ("h264" if codec == 78 else f"codec{codec}")
            # ffmpeg must start at a keyframe: skip frames until one carries the
            # parameter sets (HEVC VPS/SPS, H.264 SPS), otherwise it can't determine
            # the stream dimensions and exits ("dimensions not set").
            if not self._ff_primed:
                if not _has_param_set(data, codec):
                    continue
                self._ff_primed = True
            try:
                self.ff.stdin.write(data); self.ff.stdin.flush()
                with self._state_condition:
                    self._published_frame_count += 1
                    self._last_published_frame = time.time()
                    self._state_condition.notify_all()
            except Exception:
                self._restart_ffmpeg()

    def _parse_status(self, u):
        for frame in self._mav_stream.feed(u):
            changed = []
            raw = getattr(self, "raw_ids", None)
            if raw is None: raw = self.raw_ids = {}
            rec = raw.setdefault(frame.message_id, {"count": 0, "last": 0.0, "len": 0})
            rec["count"] += 1; rec["last"] = time.time(); rec["len"] = len(frame.payload)
            cmdlog.log_rx(frame.message_id, frame.payload)
            try:
                if frame.message_id == 228:
                    value = parse_parameter_value(frame.payload)
                    with self._state_condition:
                        self.parameters[value.name] = value.value
                        self.parameter_meta[value.name] = {
                            "type": value.parameter_type, "count": value.count,
                            "index": value.index, "updated": time.time()}
                        self._state_condition.notify_all()
                    changed.append(("parameter", value.name, value.value))
                elif frame.message_id == 154:
                    task = parse_timed_task(frame.payload)
                    with self._state_condition:
                        self._task_list_counts[task.task_type] = task.count
                        # Firmware represents an empty list with one zeroed ITEM
                        # whose count is 0.  It is a sentinel, not task id 0.
                        if task.count:
                            self.timed_tasks[task.task_type][task.task_id] = task.as_dict()
                        self._state_condition.notify_all()
                    if task.count:
                        changed.append(("task", str(task.task_id), task.as_dict()))
                elif frame.message_id == 157:
                    ack = parse_task_ack(frame.payload)
                    with self._state_condition:
                        self.last_task_ack = {**ack, "updated": time.time()}
                        self._state_condition.notify_all()
                    changed.append(("task_ack", str(ack["task_id"]), ack))
                elif frame.message_id == 42:
                    info = parse_file_server_info(frame.payload)
                    with self._state_condition:
                        self.file_server_info = {**info, "updated": time.time()}
                        self._state_condition.notify_all()
                telemetry = decode_telemetry(frame)
                if telemetry:
                    with self._state_condition:
                        self.telemetry.update(telemetry)
                        now = time.time()
                        upd = getattr(self, "telemetry_updated", None)
                        if upd is None: upd = self.telemetry_updated = {}
                        for name in telemetry: upd[name] = now
                        self._state_condition.notify_all()
                    for name, value in telemetry.items():
                        changed.append(("telemetry", name, value))
                    battery = telemetry.get("battery")
                    if battery:
                        bp, cs = battery["percent"], battery["charge_status"]
                        if bp != self.battery or cs != self.charge:
                            self.battery, self.charge = bp, cs
                            if self.on_status:
                                try: self.on_status(bp, cs)
                                except Exception: pass
            except (ValueError, struct.error) as exc:
                print(f"[supervisor] ignored malformed MAVLink {frame.message_id}: {exc}", flush=True)
            if self.on_state:
                for kind, name, value in changed:
                    try: self.on_state(kind, name, value)
                    except Exception: pass

    def read_parameter(self, group: str, key: str, timeout: float = 1.5):
        name = f"{group}-{key}"
        before = self.parameter_meta.get(name, {}).get("updated", 0)
        self.send_rdt(MAVLINK.param_request(group, key))
        end = time.monotonic() + timeout
        with self._state_condition:
            while self.parameter_meta.get(name, {}).get("updated", 0) <= before:
                remaining = end - time.monotonic()
                if remaining <= 0:
                    break
                self._state_condition.wait(remaining)
        return self.parameters.get(name)

    def set_parameter(self, group: str, key: str, value: float, timeout: float = 1.5):
        name = f"{group}-{key}"
        spec = PARAMETERS.get(name)
        if spec is None:
            raise ValueError("parameter is not in the EBO SE allowlist")
        value = float(value)
        if not spec["min"] <= value <= spec["max"]:
            raise ValueError(f"value must be {spec['min']}..{spec['max']}")
        if name == "security_fixed-sensitivity" and value not in (0, 2, 4):
            raise ValueError("security sensitivity must be 0, 2, or 4")
        if name == "security_fixed-notify_interval" and not (
                value in (-1, 0) or (60 <= value <= 3600 and value % 60 == 0)):
            raise ValueError("notification interval must be -1, 0, or whole minutes up to 3600 seconds")
        before = self.parameter_meta.get(name, {}).get("updated", 0)
        if getattr(self, "_idle_power_save", False):
            if name == "video-night_vision":
                self._saved_night_vision = value
            elif name == "display-enable":
                self._saved_eyes = value
        self.send_rdt(MAVLINK.param_set(group, key, value, spec["type"]))
        end = time.monotonic() + timeout
        with self._state_condition:
            while self.parameter_meta.get(name, {}).get("updated", 0) <= before:
                remaining = end - time.monotonic()
                if remaining <= 0:
                    break
                self._state_condition.wait(remaining)
        echoed = self.parameters.get(name)
        return {"requested": value, "value": echoed, "acknowledged": echoed is not None and abs(echoed - value) < 0.001}

    def request_timed_tasks(self, task_type: int, timeout: float = 1.5):
        if task_type not in (1, 2, 3):
            raise ValueError("task type must be 1 (fixed point), 2 (cruise), or 3 (do not disturb)")
        with self._state_condition:
            self.timed_tasks[task_type] = {}
            self._task_list_counts[task_type] = None
        self.send_rdt(MAVLINK.timed_task_list(task_type))
        end = time.monotonic() + timeout
        with self._state_condition:
            while time.monotonic() < end:
                tasks = self.timed_tasks[task_type]
                expected = self._task_list_counts[task_type]
                if expected is not None and len(tasks) >= expected:
                    break
                self._state_condition.wait(max(0, end - time.monotonic()))
            return list(self.timed_tasks[task_type].values())

    def set_timed_task(self, task: TimedTask, timeout: float = 1.5):
        task.validate()
        before = self.last_task_ack.get("updated", 0) if self.last_task_ack else 0
        self.send_rdt(MAVLINK.timed_task_set(task))
        end = time.monotonic() + timeout
        with self._state_condition:
            while time.monotonic() < end:
                ack = self.last_task_ack
                if (ack and ack.get("updated", 0) > before and
                        ack.get("task_id") == task.task_id and ack.get("task_type") == task.task_type):
                    return ack
                self._state_condition.wait(max(0, end - time.monotonic()))
        return None

    def set_auto_return(self, enabled: bool):
        tasks = self.request_timed_tasks(3)
        current = TimedTask(**tasks[0]) if tasks else TimedTask(task_type=3, weekdays=0x7f)
        if not enabled:
            self._autoreturn_saved_task = current
            requested = replace(current, enabled=True, weekdays=0x7f,
                                start_hour=0, start_minute=0, end_hour=23, end_minute=59)
        else:
            saved = self._autoreturn_saved_task
            requested = replace(saved if saved else current, enabled=False)
            self._autoreturn_saved_task = None
        ack = self.set_timed_task(requested)
        if not ack or ack.get("result") != 0:
            raise TimeoutError("robot did not acknowledge do-not-disturb task")
        return {"auto_return": enabled, "do_not_disturb": requested.as_dict(), "ack": ack}

    def discover_parameters(self, timeout: float = 0.35):
        """Read-only MAVLink PARAM_REQUEST_READ (226) probe over the known ROLA APK parameter dictionary."""
        if not self.connected or self.paused:
            raise RuntimeError("bridge is not connected")
        candidates = list(PARAMETERS.keys()) + [
            "camera-sleep", "recharge-mode", "drive-mode", "time-timezone",
            "security_fixed-notify", "system-language", "system-region_codes",
            "wifi_roam-enable", "video_encryption-enable", "movement_record-switch",
            "bullet_screen-enable", "pet_button_notify-mode",
            "pet_button_notify-period_start", "pet_button_notify-period_end",
            "pet_button_notify-interval",
        ]
        found, missing = {}, []
        for name in dict.fromkeys(candidates):
            group, key = name.split("-", 1)
            val = self.read_parameter(group, key, timeout=timeout)
            meta = self.parameter_meta.get(name) or {}
            if val is not None:
                found[name] = {"value": val, "type": meta.get("type"), "in_allowlist": name in PARAMETERS}
            else:
                missing.append(name)
        return {"count_found": len(found), "found": found, "no_response": missing}

    def refresh_parameters(self, names=None, timeout: float = 0.5):
        """Read supported settings without changing robot state."""
        selected = names or PARAMETERS.keys()
        values = {}
        for name in selected:
            if name not in PARAMETERS or "-" not in name:
                continue
            group, key = name.split("-", 1)
            value = self.read_parameter(group, key, timeout)
            if value is not None:
                values[name] = value
        return values

    def _send_command(self, kind: int, data: bytes = b""):
        if not 0 <= kind <= 255:
            raise ValueError("invalid command kind")
        payload = bytes((kind,)) + data
        framed = struct.pack("<I", len(payload)) + payload
        with self._ctrl_lock:
            view = memoryview(framed)
            while view:
                written = os.write(self._ctrl_w, view)
                if written <= 0:
                    raise BrokenPipeError("bridge control pipe closed")
                view = view[written:]

    def send_rdt(self, mavlink: bytes):
        cmdlog.log_tx_mavlink(mavlink)   # always-on TX log (non-blocking queue)
        self._send_command(0, mavlink)

    def send_ioctl(self, io_type: int, data: bytes = b""):
        cmdlog.log_tx_ioctl(io_type, data)
        self._send_command(1, struct.pack("<H", io_type) + data)

    def video_ready(self):
        with self._state_condition:
            return (self.video_enabled and
                    self._published_frame_count > self._video_start_publish_count and
                    time.time() - self._last_published_frame < 2.0)

    def set_video(self, enabled: bool, timeout: float = VIDEO_READY_TIMEOUT):
        if enabled:
            self.touch_video()
            self._exit_video_power_save()
        with self._state_condition:
            before = self._published_frame_count
            previous = (self.video_enabled, self._video_start_publish_count, self._ff_primed)
            self.video_enabled = enabled
            self._video_start_publish_count = before
            if enabled:
                self._ff_primed = False
        try:
            self.send_ioctl(0x01ff if enabled else 0x02ff, bytes(8))
        except Exception:
            with self._state_condition:
                self.video_enabled, self._video_start_publish_count, self._ff_primed = previous
            raise
        if not enabled:
            self._enter_video_power_save()
            return False
        with self._state_condition:
            deadline = time.monotonic() + timeout
            while not self.video_ready():
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return False
                self._state_condition.wait(remaining)
            return True

    def set_audio(self, enabled: bool):
        self.send_ioctl(0x0300 if enabled else 0x0301, bytes(8))
        self.audio_enabled = bool(enabled)
        return self.audio_enabled

    def set_video_quality(self, level: str):
        level = str(level).strip().lower()
        try:
            wire_level, bitrate_kbps, resolution = VIDEO_QUALITY_PROFILES[level]
        except KeyError as exc:
            raise ValueError("level must be auto, high, medium, or low") from exc
        # ROLA uses three little-endian uint32 values: level, bitrate target,
        # and an enable/apply flag. The robot persists the selected profile.
        self.send_ioctl(VIDEO_QUALITY_IOCTL, struct.pack("<III", wire_level, bitrate_kbps, 1))
        self.video_quality = level
        self.video_quality_updated = time.time()
        return {
            "accepted": True,
            "level": level,
            "target_resolution": resolution,
            "target_bitrate_kbps": bitrate_kbps or None,
            "ioctrl": hex(VIDEO_QUALITY_IOCTL),
        }

    def open_media_client(self):
        with self._state_condition:
            before = (self.file_server_info or {}).get("updated", 0)
        info = None
        for _ in range(3):
            self.send_rdt(MAVLINK.file_server_open())
            end = time.monotonic() + 3.5
            with self._state_condition:
                while time.monotonic() < end:
                    candidate = self.file_server_info
                    if candidate and candidate.get("updated", 0) > before:
                        before = candidate["updated"]
                        if candidate["status"] == 0:
                            info = candidate
                            break
                    self._state_condition.wait(max(0, end - time.monotonic()))
            if info:
                break
        if not info:
            raise TimeoutError("robot did not open its media file server")
        return EboMediaClient(info["host"], info["port"], info["password"])

    def speaker_start(self, timeout: float = 12.0):
        if self.paused or not self.proc or self.proc.poll() is not None:
            raise RuntimeError("bridge is not running")
        with self._speaker_state_lock:
            self._speaker_error = None
            self._speaker_ready.clear()
        self._speaker_lost.clear()
        self._send_command(2)
        if not self._speaker_ready.wait(timeout):
            try: self._send_command(4)
            except Exception: pass
            raise TimeoutError("speaker start timed out")
        with self._speaker_state_lock:
            error = self._speaker_error
        if error:
            try: self._send_command(4)
            except Exception: pass
            raise RuntimeError(f"speaker start failed ({error})")

    def speaker_send_pcm(self, pcm16le: bytes):
        if not pcm16le or len(pcm16le) > 1280 or len(pcm16le) % 2:
            raise ValueError("PCM must be even-length, nonempty, and at most 1280 bytes")
        self._send_command(3, pcm16le)

    def speaker_stop(self):
        try:
            self._send_command(4)
        finally:
            with self._speaker_state_lock:
                self._speaker_error = None
                self._speaker_ready.clear()


# ---------------- actions (shared by REST + MQTT) ----------------
# Dock pre-wake: the firmware dock routine can finish in a few seconds, while a paused stream needs
# ~5-7 s until the first depth reading - the dock watch was blind for nearly the whole routine
# (2026-10-02: 3 readings, 63 blind polls in 6.8 s). So before CMD_DOCK the guard wakes the stream and
# waits up to EBO_DOCK_PREWAKE_S for a fresh, floor-scaled reading; it never refuses to dock.
# 0 = off. The result is in the /action/dock response ("prewake") and in the dock watch state.
DOCK_PREWAKE_S = float(os.environ.get("EBO_DOCK_PREWAKE_S", "8"))
# Final approach (2026-10-04): the dock stands right next to the 3D printer's stand, so from close by the
# dock watch sees that KNOWN static stand at ~0.11-0.23 m and the pre-check / STOP blocked every dock.
# Within the final approach the pre-dock check is skipped and the watch only stops for a near collision
# (EBO_DOCKWATCH_FINAL_STOP_M, closing). Final approach = explicit (POST /action/dock?final_approach=1 or
# JSON {"final_approach": true}, e.g. body-qwen explore near the dock by its map pose) or automatic: the
# robot has driven at most EBO_DOCK_NEAR_PATH_M (forward + back, estimated from the bridge's own moves)
# since it last stood on the dock. final_approach=0 forces the normal watch.
DOCK_NEAR_PATH_M = float(os.environ.get("EBO_DOCK_NEAR_PATH_M", "0.8"))
# Calibrated 2026-12-08 live: EBO's firmware dock weave approaches nose-first to ~0.03-0.05 m of the
# white dock IR tower before spinning 180° onto the pins; 0.06 m false-tripped right at the tower.
DOCKWATCH_FINAL_STOP_M = float(os.environ.get("EBO_DOCKWATCH_FINAL_STOP_M", "0.02"))
_path_since_dock = {"m": None, "lock": threading.Lock()}   # None = unknown (no dock seen since start)


def path_since_dock_note(ly: float, moved_s) -> None:
    """Called after every bridge move: estimated straight-line driving (fwd + back) since the last dock."""
    with _path_since_dock["lock"]:
        if bridge.charge == 1:
            _path_since_dock["m"] = 0.0
        if ly and isinstance(moved_s, (int, float)) and _path_since_dock["m"] is not None:
            speed = DOCKWATCH_SPEED_MPS * min(1.0, abs(ly) / 0.6)
            _path_since_dock["m"] += speed * float(moved_s)


def dock_final_approach(explicit=None):
    """-> (final: bool, reason: str)."""
    if explicit is not None:
        return bool(explicit), "requested" if explicit else "normal (requested)"
    with _path_since_dock["lock"]:
        if bridge.charge == 1:
            _path_since_dock["m"] = 0.0
        m = _path_since_dock["m"]
    if m is not None and m <= DOCK_NEAR_PATH_M:
        return True, f"near the dock: driven ~{m:.2f} m since it left the dock (<= {DOCK_NEAR_PATH_M:.2f})"
    return False, ("normal: driven ~%.2f m since the dock" % m) if m is not None else "normal: dock distance unknown"
_last_dock_prewake = None


_last_dock_final = None
_last_dock_refused = None


def _dock_final_prewake_blocked(prewake) -> bool:
    """True if prewake returned a fresh reading showing view blocked or <= 0.01 m ahead."""
    if not isinstance(prewake, dict):
        return False
    if prewake.get("reading") is False:
        return False
    if prewake.get("view_blocked") or prewake.get("free_ahead_kind") == "blocked":
        return True
    free = prewake.get("free_ahead_m")
    return isinstance(free, (int, float)) and not isinstance(free, bool) and float(free) <= 0.01


def do_action(name: str, final_approach=None) -> bool:
    global _last_dock_prewake, _last_dock_final, _last_dock_refused
    if name == "dock":
        _last_dock_prewake = None
        _last_dock_refused = None
        final, final_why = dock_final_approach(final_approach)
        _last_dock_final = {"final_approach": final, "why": final_why}
        if guard is not None and DOCK_PREWAKE_S > 0:
            try:
                _last_dock_prewake = guard.wait_reading(DOCK_PREWAKE_S)
            except Exception as e:   # never block docking on the pre-wake
                _last_dock_prewake = {"error": type(e).__name__}
        # Bug #2: final_approach skips pre_check(); refuse immediately if prewake saw a fresh
        # blocked / <=0.01 m reading instead of launching an unguarded firmware dock weave.
        if final and _dock_final_prewake_blocked(_last_dock_prewake):
            reason = "final_approach refused: view blocked / 0.0m ahead"
            _last_dock_refused = {"reason": reason, "prewake": _last_dock_prewake}
            print(f"[dock] REFUSED {json.dumps(_last_dock_refused)}", flush=True)
            return False
        # pre-dock check: already blocked before the routine starts (wide free < stop distance)?
        # Then sidestep first (same recovery as after a STOP, counts as an attempt) instead of
        # letting the firmware drive straight into it.
        if dockwatch is not None and DOCKWATCH_RECOVER and bridge.charge != 1 and not final:
            pre = dockwatch.pre_check()
            if pre is not None:
                dockwatch.start_blocked(prewake=_last_dock_prewake, pre=pre)
                return True
        if dockwatch is not None:
            dockwatch.start(prewake=_last_dock_prewake, stop_m=DOCKWATCH_FINAL_STOP_M if final else None,
                            final_approach=final)
        for _ in range(5): bridge.send_rdt(command_frame(CMD_DOCK)); time.sleep(0.15)
    elif name in SPECIAL_MOTION_COMMANDS:
        # ROLA sends exactly one COMMAND_MINI frame for a selected motion.
        bridge.send_rdt(command_frame(SPECIAL_MOTION_COMMANDS[name]))
    elif name == "undock":
        do_undock()
    elif name == "autoreturn_off":
        bridge.set_auto_return(False)
    elif name == "autoreturn_on":
        bridge.set_auto_return(True)
    elif name in PARAM_TOGGLES:
        g, k, v = PARAM_TOGGLES[name]
        bridge.set_parameter(g, k, v)
    else:
        return False
    return True

# ---------------- forward-move depth guard (opt-in) ----------------
# EBO_DEPTH_GUARD_URL = a depth service's live endpoint (ebo-depth GET /depth/live: JSON
# {"reading": {"free_ahead_m", "free_ahead_kind", "frame_t", ...} | null, "running"}; each
# poll also keeps its stream decoder running). While a FORWARD move runs (ly > 0, /move or
# /drive) a thread polls it every GUARD_POLL_S and stops the robot at once when:
#   free_ahead_m < stop_free_m, free_ahead_m is null (no metric scale / unknown), the view is
#   blocked (free 0), or the depth is down / has no reading / is older than GUARD_STALE_S.
# A forward /move first waits (<= EBO_GUARD_START_WAIT_S) for one fresh good reading and does
# not move without it. Turning (ly == 0) and backing (ly < 0) are never blocked.
# stop_free_m: key of the JSON file EBO_GUARD_CONFIG (ebo-eye's body_config.json, which
# validates it 0.05..1.5), re-read when the file changes; missing/invalid -> 0.25.
# No fresh reading (depth decoder idle/not running, no reading yet, stale - typically because
# ebo-eye paused the video while idle): a forward move first wakes the stream (DepthGuard.wake:
# ebo-eye POST EBO_GUARD_VIDEO_KEEP_URL, then the bridge's own video start if still not ready;
# the guard's /depth/live polls keep the depth decoder running), then waits until the stream is
# up (video publishing + depth decoder running) and EBO_GUARD_WAKE_WAIT_S more for a fresh
# reading (at most EBO_GUARD_WAKE_MAX_S after the wake). After a wake the guard decides only on a
# fresh reading WITH a floor scale (free_ahead_m not null): the first readings after a wake often
# have none yet (camera settling, no floor fit), so once fresh readings flow it waits up to
# EBO_GUARD_SCALE_WAIT_S after the wake (same cap) for a scaled one. Still none -> refused. [guard].
GUARD_URL = os.environ.get("EBO_DEPTH_GUARD_URL", "").strip()
GUARD_CONFIG = os.environ.get("EBO_GUARD_CONFIG", "").strip()
GUARD_START_WAIT_S = float(os.environ.get("EBO_GUARD_START_WAIT_S", "5"))
GUARD_WAKE_WAIT_S = float(os.environ.get("EBO_GUARD_WAKE_WAIT_S", "3"))
GUARD_WAKE_MAX_S = float(os.environ.get("EBO_GUARD_WAKE_MAX_S", "10"))
GUARD_SCALE_WAIT_S = float(os.environ.get("EBO_GUARD_SCALE_WAIT_S", "8"))
GUARD_VIDEO_KEEP_URL = os.environ.get("EBO_GUARD_VIDEO_KEEP_URL", "").strip()
GUARD_DRIVE_WAIT_S = 0.3   # /drive: how long one call waits for a verdict before deciding to wake
GUARD_STALE_S = 0.5
GUARD_POLL_S = 0.03
STOP_FREE_DEFAULT, STOP_FREE_MIN, STOP_FREE_MAX = 0.25, 0.05, 1.5
GUARD_PROGRESSIVE = os.environ.get("EBO_GUARD_PROGRESSIVE", "1") != "0"
STALL_GUARD_ENABLED = os.environ.get("EBO_STALL_GUARD", "1") != "0"
STALL_MIN_LY = 0.45
STALL_WARMUP_S = 0.75
STALL_MIN_RX = 0.50
STALL_TURN_DELTA_A = float(os.environ.get("EBO_STALL_TURN_DELTA_A", "0.35"))
STALL_TURN_WARMUP_S = float(os.environ.get("EBO_STALL_TURN_WARMUP_S", "0.25"))


def progressive_stop_free_m(base_stop_m: float, ly: float | None = None) -> float:
    """Speed-proportional stopping distance:
      crawl (ly<=0.35) -> ~0.15-0.17 m, cruise (ly=0.60) -> 0.22 m, full (ly=1.0) -> 0.30 m,
    scaled cleanly by base_stop_m / 0.25 so explicit config overrides are respected."""
    if not GUARD_PROGRESSIVE or ly is None or ly <= 0:
        return base_stop_m
    prog = max(0.15, min(0.30, 0.10 + 0.20 * abs(float(ly))))
    scaled = prog * (float(base_stop_m) / STOP_FREE_DEFAULT)
    return round(max(STOP_FREE_MIN, min(STOP_FREE_MAX, scaled)), 3)


def stall_delta_threshold_a(ly: float, rx: float = 0.0) -> float:
    """Empirical Phase 2/4A motor stall current delta above pre-move idle baseline (cancels IR +290 mA).
    Uses effective outer-tread effort eff = min(1.0, |ly| + 0.5*|rx|) so curved arcs don't false-trip.
    Free rolling stays <= +0.224 A straight; stalls hit +0.33 A (0.55) to +0.52 A (1.00)."""
    eff = min(1.0, abs(float(ly)) + 0.5 * abs(float(rx)))
    return round(max(0.28, 0.16 + 0.24 * eff), 3)


def _live_battery_sample():
    """Return (current_a, updated_ts, charge_status) if fresh numeric battery telemetry exists, else None."""
    if not bridge:
        return None
    tel = getattr(bridge, "telemetry", None)
    upd = getattr(bridge, "telemetry_updated", None)
    if not isinstance(tel, dict) or not isinstance(upd, dict):
        return None
    bat = tel.get("battery")
    bat_t = upd.get("battery")
    if not isinstance(bat, dict) or not isinstance(bat_t, (int, float)):
        return None
    cur = bat.get("current")
    chg = bat.get("charge_status")
    if not isinstance(cur, (int, float)) or not isinstance(chg, int):
        return None
    return float(cur), float(bat_t), int(chg)


class DepthGuard:
    def __init__(self, url, cfg_path, user, password):
        self.url, self.cfg_path = url, cfg_path
        self.hdr = ({"Authorization": "Basic " + base64.b64encode(f"{user}:{password}".encode()).decode()}
                    if user else {})
        self.op = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        self.lock = threading.Lock()   # motor frames of guarded moves and guard stops go through it
        self.poll_until = 0.0          # monotonic: poll the depth until then
        self.forward_until = 0.0       # monotonic: forward motion commanded until then
        self.active_ly = None          # active forward throttle for progressive stop_free_m
        self.move_id = 0
        self.trip = None               # {"move_id", "reason", reading...} of the last guard stop
        self.verdict = (False, {"reason": "no depth reading yet"}, 0.0)   # (ok, info, monotonic t)
        self._cfg = (None, STOP_FREE_DEFAULT)
        self._wake_lock = threading.Lock()
        self._waking = False
        self.drive_wait = threading.Lock()   # /drive: only one call at a time waits for a wake
        threading.Thread(target=self._loop, name="depth-guard", daemon=True).start()

    def stop_free_m(self, ly: float | None = None):
        try:
            mt = os.stat(self.cfg_path).st_mtime if self.cfg_path else None
        except OSError:
            mt = None
        if mt is None:
            base = STOP_FREE_DEFAULT
        else:
            if mt != self._cfg[0]:
                v = STOP_FREE_DEFAULT
                try:
                    with open(self.cfg_path) as f:
                        x = json.load(f).get("stop_free_m")
                    if isinstance(x, (int, float)) and not isinstance(x, bool) and STOP_FREE_MIN <= x <= STOP_FREE_MAX:
                        v = float(x)
                except (OSError, ValueError, AttributeError):
                    pass
                self._cfg = (mt, v)
            base = self._cfg[1]
        eff_ly = self.active_ly if ly is None else ly
        return progressive_stop_free_m(base, eff_ly)

    def check(self):
        """Poll the depth once -> (ok, info). Anything but a fresh reading with enough room is not ok."""
        stop = self.stop_free_m()
        info = {"stop_free_m": stop}
        try:
            with self.op.open(urllib.request.Request(self.url, headers=self.hdr), timeout=0.3) as r:
                st = json.loads(r.read())
        except Exception as e:
            info["reason"] = f"depth down ({type(e).__name__})"
            return False, info
        info["depth_running"] = bool(st.get("running"))
        rd = st.get("reading")
        if not rd:
            info["reason"] = "no depth reading yet" if st.get("running") else "depth not running"
            info["no_fresh_reading"] = True
            return False, info
        free = rd.get("free_ahead_m")
        age = time.time() - float(rd.get("frame_t") or 0)
        info.update(free_ahead_m=free, free_ahead_kind=rd.get("free_ahead_kind"), depth_age_s=round(age, 2),
                    floor=rd.get("floor_source"))
        if rd.get("view_blocked"):
            info["view_blocked"] = True
        if age > GUARD_STALE_S:
            info["reason"] = f"depth stale ({age:.2f} s old)"
            info["no_fresh_reading"] = True
        elif free is None:
            info["reason"] = "distance ahead unknown (no floor scale)"
            info["no_scale"] = True
        elif rd.get("view_blocked"):
            info["reason"] = "view blocked"
        elif free < stop:
            info["reason"] = f"too close: {free:.2f} m free ahead < stop_free_m {stop:.2f}"
        else:
            return True, info
        return False, info

    def _loop(self):
        while True:
            now = time.monotonic()
            if now >= self.poll_until and now >= self.forward_until:
                time.sleep(0.01)
                continue
            ok, info = self.check()
            self.verdict = (ok, info, time.monotonic())
            if not ok:
                with self.lock:
                    if time.monotonic() < self.forward_until:
                        self.forward_until = 0.0
                        self.trip = {"move_id": self.move_id, **info}
                        for _ in range(3):
                            send_motor()
                if self.trip and self.trip.get("move_id") == self.move_id and "logged" not in self.trip:
                    self.trip["logged"] = True
                    print(f"[guard] STOP: {json.dumps(info)}", flush=True)
            time.sleep(GUARD_POLL_S)

    def want(self, s=1.0):
        self.poll_until = max(self.poll_until, time.monotonic() + s)

    def fresh_verdict(self, since, max_age=0.15):
        ok, info, t = self.verdict
        return (ok, info) if t >= since and time.monotonic() - t <= max_age else None

    def _video_keep(self):
        req = urllib.request.Request(GUARD_VIDEO_KEEP_URL, data=b"{}", method="POST",
                                     headers={**self.hdr, "Content-Type": "application/json"})
        with self.op.open(req, timeout=15) as r:
            r.read()

    def wake(self):
        """No fresh depth reading: make sure the video stream runs (the depth decoder is kept running
        by the guard's /depth/live polls). Like ebo-eye: its POST /video_keep (also resets its idle
        pause timer), then - if video is still not publishing - the bridge's own video start.
        Runs in the background; returns at once (False = a wake is already in progress)."""
        with self._wake_lock:
            if self._waking:
                return False
            self._waking = True

        def run():
            how, t0 = [], time.monotonic()
            try:
                if GUARD_VIDEO_KEEP_URL:
                    try:
                        self._video_keep()
                        how.append("eye video_keep")
                    except Exception as e:
                        how.append(f"eye video_keep failed ({type(e).__name__})")
                if bridge.paused:
                    how.append("bridge paused (connection released), video not started")
                elif not bridge.video_ready():
                    how.append("bridge video start " + ("ok" if bridge.set_video(True) else "timed out"))
                else:
                    how.append("video publishing")
            except Exception as e:
                how.append(f"failed ({type(e).__name__})")
            finally:
                with self._wake_lock:
                    self._waking = False
            print(f"[guard] wake: {'; '.join(how)} ({time.monotonic() - t0:.2f} s)", flush=True)

        threading.Thread(target=run, name="guard-wake", daemon=True).start()
        return True

    def stream_up(self, info):
        """Video publishing and the depth decoder running (a fresh reading should follow)."""
        return bool(info.get("depth_running")) and bridge.video_ready()

    def wait_ready(self, timeout, wake_wait=None, scale_wait=None):
        """Before a forward move: one fresh verdict taken after this call; wait for a good one.
        If the verdict says there is no fresh reading, wake the stream (see wake) and wait until
        it is up plus wake_wait (GUARD_WAKE_WAIT_S) for a fresh reading, at most GUARD_WAKE_MAX_S
        after the wake; never shorter than timeout. After a wake only a fresh reading with a floor
        scale (free_ahead_m not null) decides (ok or refused at once); fresh unscaled readings extend
        the wait to scale_wait (GUARD_SCALE_WAIT_S) after the wake, same cap. The result's info
        carries "woke" then."""
        wake_wait = GUARD_WAKE_WAIT_S if wake_wait is None else wake_wait
        scale_wait = GUARD_SCALE_WAIT_S if scale_wait is None else scale_wait
        t0 = time.monotonic()
        deadline = t0 + timeout
        woke = up_since = None
        fresh_seen = False   # after the wake: a fresh reading arrived (maybe without a floor scale)
        last = (False, {"reason": "no depth reading yet", "stop_free_m": self.stop_free_m()})
        while True:
            now = time.monotonic()
            self.want()
            v = self.fresh_verdict(t0)
            if v:
                last = v
                if v[0]:
                    break
                if woke is None and v[1].get("no_fresh_reading"):
                    woke = now
                    print(f"[guard] no fresh depth reading ({v[1].get('reason')}): waking the stream, "
                          f"waiting up to {wake_wait:.1f} s once it is up", flush=True)
                    self.wake()
                if woke is not None:
                    if v[1].get("no_scale"):
                        if not fresh_seen:
                            fresh_seen = True
                            print(f"[guard] fresh reading without a floor scale after the wake: waiting "
                                  f"up to {scale_wait:.1f} s after the wake for a scaled one", flush=True)
                    elif not v[1].get("no_fresh_reading") and v[1].get("free_ahead_m") is not None:
                        break   # fresh and scaled but not ok (too close / blocked): decide now - refused
                    if self.stream_up(v[1]):
                        up_since = up_since or now
                    else:
                        up_since = None
                    end = (up_since + wake_wait) if up_since else woke + GUARD_WAKE_MAX_S
                    if fresh_seen:
                        end = max(end, woke + scale_wait)
                    end = min(woke + GUARD_WAKE_MAX_S, end)
                    deadline = max(t0 + timeout, end)
            if now >= deadline:
                break
            time.sleep(0.02)
        if woke is not None:
            ok, info = last
            info = {**info, "woke": True, "waited_s": round(time.monotonic() - t0, 2)}
            print(f"[guard] after wake: {'fresh reading' if ok else 'still refused'} "
                  f"{json.dumps(info)}", flush=True)
            last = (ok, info)
        return last

    def wait_reading(self, max_s):
        """Before the firmware dock routine (CMD_DOCK, not a bridge move): make sure depth readings
        flow - wake the stream if there is no fresh reading (the polls also hold the depth decoder) -
        and wait up to max_s for a fresh reading WITH a floor scale (free_ahead_m not null). Never
        refuses (the robot must still be able to dock): returns what it got."""
        t0 = time.monotonic()
        woke, got = False, None
        while True:
            now = time.monotonic()
            self.want()
            v = self.fresh_verdict(t0)
            if v:
                info = v[1]
                if info.get("no_fresh_reading"):
                    if not woke:
                        woke = True
                        print(f"[dock] no fresh depth reading ({info.get('reason')}): waking the stream, "
                              f"waiting up to {max_s:.1f} s before the dock routine", flush=True)
                        self.wake()
                else:
                    got = info
                    if (info.get("free_ahead_m") is not None or info.get("view_blocked")
                            or info.get("free_ahead_kind") == "blocked"):
                        break
            if now - t0 >= max_s:
                break
            time.sleep(0.02)
        out = {"waited_s": round(time.monotonic() - t0, 2), "woke": woke, "reading": got is not None,
               "scaled": bool(got and got.get("free_ahead_m") is not None),
               "free_ahead_m": got.get("free_ahead_m") if got else None,
               "free_ahead_kind": got.get("free_ahead_kind") if got else None,
               "view_blocked": bool(got and (got.get("view_blocked") or got.get("free_ahead_kind") == "blocked"))}
        print(f"[dock] prewake {json.dumps(out)}", flush=True)
        return out


guard = None


# ---- dock guard rail: while on the charging dock only a straight forward move (drives it off) ----
DOCK_REASON = "on the dock: only straight forward allowed — drive off first"
_dock_log_last = {}


CHARGE_STALE_S = float(os.environ.get("EBO_CHARGE_STALE_S", "10.0"))


def dock_refusal(ly: float, rx: float, client: str = "-", via: str = "move"):
    """None = allowed. While the robot is charging/docked (charge == 1) or its charge state is
    unknown/odd/stale (F54 #27: anything but fresh 0 = unplugged), only a straight FORWARD move
    (ly > 0 and rx == 0) is allowed; any turn or backwards move is refused. A pure stop is fine.
    Undock/dock actions are not moves and are unaffected. No motor frame is sent on refusal."""
    charge = bridge.charge if bridge else -1
    bat_t = getattr(bridge, "telemetry_updated", {}).get("battery", 0.0) if bridge else 0.0
    if charge == 0 and (bat_t <= 0.0 or (time.time() - bat_t) > CHARGE_STALE_S):
        charge = -1   # F54 #27: stale battery telemetry -> fail-safe to assuming docked
    if charge == 0 or (ly == 0 and rx == 0) or (ly > 0 and rx == 0):
        return None
    why = DOCK_REASON if charge == 1 else DOCK_REASON.replace("on the dock", "charge state unknown/stale, assuming on the dock")
    info = {"ok": False, "refused": True, "refused_by": "dock", "dock_guard": True,
            "reason": why, "charge": charge, "ly": ly, "rx": rx}
    key = (via, charge, ly > 0, ly < 0, rx != 0)
    now = time.monotonic()
    if now - _dock_log_last.get(key, -1e9) >= 1.0:   # /drive posts at ~15 Hz: log once a second per kind
        _dock_log_last[key] = now
        print(f"[dock] REFUSED {via} {json.dumps({**info, 'client': client})}", flush=True)
    return info


def _guard_result(info, phase, moved_s=0.0):
    out = {"ok": False, "stopped_by_guard": True, "phase": phase, "moved_s": round(moved_s, 2)}
    out.update({k: v for k, v in info.items() if k not in ("move_id", "logged")})
    return out


def do_move(ly: float, rx: float, duration: float = 0.4):
    """Every bridge move goes through here (adds the driven distance to the path-since-dock estimate)."""
    # F54 #23: enforce dock guard inside do_move so MQTT/internal callers cannot turn/back on the dock
    refusal = dock_refusal(ly, rx, via="do_move")
    if refusal is not None:
        return refusal
    with _path_since_dock["lock"]:
        if bridge.charge == 1:
            _path_since_dock["m"] = 0.0
    res = _do_move_core(ly, rx, duration)
    try:
        path_since_dock_note(ly, res.get("moved_s"))
    except Exception:
        pass
    return res


def _do_move_core(ly: float, rx: float, duration: float = 0.4):
    """Returns {"ok": True, ...} or, when the depth/stall guard stopped/refused a move,
    {"ok": False, "stopped_by_guard"|"stopped_by_stall": True, "phase": "start"|"moving", "reason", ...}."""
    stop0 = _stop_count   # F54 #10: global /stop aborts any active move on the next 20 ms frame
    n = motor_frame_count(duration)

    # ΔI(ly, rx) electrical stall guard: threshold accounts for curved-arc outer tread effort
    # and pure in-place turns (rx >= STALL_MIN_RX), and baseline is sampled right before sending
    # motor commands (AFTER guard.wait_ready() so waking IR LEDs +0.29 A never corrupt stall_base_i).
    if STALL_GUARD_ENABLED and abs(ly) >= STALL_MIN_LY:
        stall_thr_a = stall_delta_threshold_a(ly, rx)
        stall_warmup_s = STALL_WARMUP_S
    elif STALL_GUARD_ENABLED and abs(rx) >= STALL_MIN_RX:
        stall_thr_a = STALL_TURN_DELTA_A
        stall_warmup_s = STALL_TURN_WARMUP_S
    else:
        stall_thr_a = None
        stall_warmup_s = STALL_WARMUP_S

    def _sample_stall_baseline():
        if stall_thr_a is None:
            return None
        bs0 = _live_battery_sample()
        if bs0 is not None and bs0[2] == 0 and (time.time() - bs0[1]) <= 3.5:
            return abs(bs0[0])
        return None

    def _check_electrical_stall(stall_base_i, t_wall_start: float, elapsed_s: float, peak_state: dict):
        if stall_base_i is None or stall_thr_a is None:
            return None
        bs = _live_battery_sample()
        if bs is None or bs[2] != 0 or bs[1] <= t_wall_start + 0.10:
            return None
        delta_i = abs(bs[0]) - stall_base_i
        if peak_state["delta"] is None or delta_i > peak_state["delta"]:
            peak_state["delta"] = delta_i
        if elapsed_s < stall_warmup_s or bs[1] <= t_wall_start + 0.15:
            return None
        if delta_i >= stall_thr_a:
            return {
                "ok": False, "stopped_by_stall": True, "phase": "moving",
                "moved_s": round(elapsed_s, 2),
                "current_a": round(bs[0], 3), "baseline_current_a": round(-stall_base_i, 3),
                "delta_current_a": round(delta_i, 3), "stall_threshold_a": stall_thr_a,
                "reason": f"electrical stall: ΔI +{delta_i:.2f} A >= {stall_thr_a:.2f} A at ly={ly:+.2f} rx={rx:+.2f}",
            }
        return None

    if guard is None or ly <= 0:
        w = warmup_if_idle()
        stall_base_i = _sample_stall_baseline()
        peak_state = {"delta": None}
        t0 = time.monotonic()
        t0_wall = time.time()
        aborted = False
        stalled = None
        for i in range(n):
            if _stop_count != stop0:
                aborted = True
                break
            stalled = _check_electrical_stall(stall_base_i, t0_wall, time.monotonic() - t0, peak_state)
            if stalled is not None:
                break
            send_motor(ly=ly, rx=rx)
            _sleep_until(t0 + (i + 1) * MOTOR_FRAME_S)
        send_motor()
        if not aborted and stalled is None:
            stalled = _check_electrical_stall(stall_base_i, t0_wall, time.monotonic() - t0, peak_state)
        if stalled is not None:
            stalled["warmup_s"] = w
            print(f"[stall] STOP: {json.dumps(stalled)}", flush=True)
            return stalled
        out = {"ok": not aborted, "warmup_s": w, "moved_s": round(time.monotonic() - t0, 3)}
        if peak_state["delta"] is not None and stall_base_i is not None:
            out["delta_current_a"] = round(peak_state["delta"], 3)
            out["baseline_current_a"] = round(-stall_base_i, 3)
        if aborted:
            out["stopped"] = True
            out["reason"] = "stopped by /stop"
        if guard is None and ly > 0:
            out["guard"] = "off"
        return out
    guard.active_ly = ly
    try:
        ok, info = guard.wait_ready(GUARD_START_WAIT_S)
        if _stop_count != stop0:
            send_motor()
            return {"ok": False, "stopped": True, "moved_s": 0.0, "reason": "stopped by /stop"}
        if not ok:
            send_motor()
            print(f"[guard] refused forward move: {json.dumps(info)}", flush=True)
            return _guard_result(info, "start")
        w = warmup_if_idle()
        if _stop_count != stop0:
            send_motor()
            return {"ok": False, "stopped": True, "moved_s": 0.0, "warmup_s": w, "reason": "stopped by /stop"}
        if w:
            ok2, last2, _ = guard.verdict
            if not ok2:   # the view changed during the warm-up: re-decide, never move on a bad verdict
                send_motor()
                print(f"[guard] refused forward move after warm-up: {json.dumps(last2)}", flush=True)
                r = _guard_result(last2, "start"); r["warmup_s"] = w
                return r
        with guard.lock:
            guard.move_id += 1
            mid = guard.move_id
            guard.trip = None
            guard.forward_until = time.monotonic() + duration + 0.3
        start_info = info
        stall_base_i = _sample_stall_baseline()
        peak_state = {"delta": None}
        t0 = time.monotonic()
        t0_wall = time.time()
        tripped = None
        aborted = False
        stalled = None
        for i in range(n):
            if _stop_count != stop0:
                aborted = True
                break
            stalled = _check_electrical_stall(stall_base_i, t0_wall, time.monotonic() - t0, peak_state)
            if stalled is not None:
                break
            with guard.lock:
                tr = guard.trip
                if tr is not None and tr.get("move_id") == mid:
                    tripped = tr
                    break
                send_motor(ly=ly, rx=rx)
            _sleep_until(t0 + (i + 1) * MOTOR_FRAME_S)
        with guard.lock:
            if guard.move_id == mid:
                guard.forward_until = 0.0
            send_motor()
        if not aborted and stalled is None and tripped is None:
            stalled = _check_electrical_stall(stall_base_i, t0_wall, time.monotonic() - t0, peak_state)
    finally:
        guard.active_ly = None
    moved = time.monotonic() - t0
    if aborted:
        return {"ok": False, "stopped": True, "moved_s": round(moved, 2), "warmup_s": w,
                "reason": "stopped by /stop"}
    if stalled is not None:
        stalled["warmup_s"] = w
        print(f"[stall] STOP: {json.dumps(stalled)}", flush=True)
        return stalled
    if tripped is not None:
        r = _guard_result(tripped, "moving", moved); r["warmup_s"] = w
        return r
    ok, last, _ = guard.verdict
    g = {"free_ahead_m_start": start_info.get("free_ahead_m"),
         "free_ahead_m_end": last.get("free_ahead_m"), "stop_free_m": last.get("stop_free_m")}
    if start_info.get("woke"):
        g.update(woke=True, waited_s=start_info.get("waited_s"))
    out_ok = {"ok": True, "moved_s": round(moved, 2), "warmup_s": w, "guard": g}
    if peak_state["delta"] is not None and stall_base_i is not None:
        out_ok["delta_current_a"] = round(peak_state["delta"], 3)
        out_ok["baseline_current_a"] = round(-stall_base_i, 3)
    return out_ok


# ---- undock: a real straight-forward move off the charging dock ----
# ROLA's dead zone swallows short/low pulses (the old 6 frames of ly 0.5 over 0.3 s barely moved
# it), so undock drives straight forward at EBO_UNDOCK_LY for EBO_UNDOCK_S (0.6 x 2.0 s ~ 0.28 m)
# through the same forward depth guard as /move (refused / stopped when free ahead < stop_free_m),
# then stops and polls the charge state up to EBO_UNDOCK_CHARGE_POLL_S for 1 -> 0.
UNDOCK_LY = float(os.environ.get("EBO_UNDOCK_LY", "0.6"))
UNDOCK_S = float(os.environ.get("EBO_UNDOCK_S", "2.0"))
UNDOCK_CHARGE_POLL_S = float(os.environ.get("EBO_UNDOCK_CHARGE_POLL_S", "2.0"))


def do_undock(client: str = "-"):
    charge_before = bridge.charge
    res = do_move(UNDOCK_LY, 0.0, UNDOCK_S)
    moved = res.get("phase") != "start"   # refused at the start = not moved at all
    t0 = time.monotonic()
    while moved and bridge.charge != 0 and time.monotonic() - t0 < UNDOCK_CHARGE_POLL_S:
        time.sleep(0.1)
    charge_after = bridge.charge
    out = {**res, "action": "undock", "ly": UNDOCK_LY, "duration_s": UNDOCK_S,
           "charge_before": charge_before, "charge_after": charge_after,
           "left_dock": charge_before == 1 and charge_after == 0}
    if moved:
        out["charge_polled_s"] = round(time.monotonic() - t0, 2)
    print(f"[undock] {json.dumps({**out, 'client': client})}", flush=True)
    return out


# ---- dock watch: the firmware dock routine (CMD_DOCK) is not a bridge move, so the forward guard
# never sees it. The routine searches (turns), approaches the dock's axis FORWARD camera-first while
# weaving left-right, turns 180 deg and reverses in. After a dock action a DockWatch thread polls the
# depth (EBO_DOCKWATCH_URL, default the guard's /depth/live; each poll also holds its decoder) every
# EBO_DOCKWATCH_POLL_S until charge == 1 or EBO_DOCKWATCH_TIMEOUT_S, and STOPS the robot (motor-zero
# frames - whether they interrupt the firmware routine is untested) when the free distance in the
# WIDE corridor (depth reading free_ahead_wide_m: robot half width + depth config
# wide_corridor_margin_m per side; falls back to free_ahead_m) is < EBO_DOCKWATCH_STOP_M AND it has
# been shrinking over the last EBO_DOCKWATCH_SHRINK_N fresh readings (each step not growing, each
# step at most EBO_DOCKWATCH_MAX_STEP_M - bigger jumps are the view sweeping in a turn - and at least
# EBO_DOCKWATCH_MIN_SHRINK_M in total) = driving toward it. Reversing into the dock (distance grows)
# and turning in place (distance jumps or holds) do not trigger. After a STOP it watches
# EBO_DOCKWATCH_CONFIRM_S more and re-sends the stop if the distance keeps closing
# (still_closing_after_stop). No reading / stale: it never stops (fail-open, "blind" counted) and
# wakes the stream. Logged [dockwatch]; GET /dockwatch, /info "dockwatch"; a STOP notice is attached
# once to the next /action or /move result ("dockwatch_notice"). EBO_DOCKWATCH=0 disables it.
DOCKWATCH_ON = os.environ.get("EBO_DOCKWATCH", "1").strip().lower() not in ("0", "false", "off", "no")
DOCKWATCH_URL = os.environ.get("EBO_DOCKWATCH_URL", "").strip()
DOCKWATCH_TIMEOUT_S = float(os.environ.get("EBO_DOCKWATCH_TIMEOUT_S", "120"))
DOCKWATCH_FINAL_TIMEOUT_S = float(os.environ.get("EBO_DOCKWATCH_FINAL_TIMEOUT_S", "45"))
# Calibrated 2026-12-09 live: EBO SE's charging dock is an IR lighthouse and firmware CMD_DOCK MUST
# approach nose-first to ~0.03-0.05 m of the IR tower before spinning 180° onto the pins — even when
# docking from >0.8 m across an apartment room. Stopping at 0.25 m aborted real docking at 0.09 m!
# Default 0.02 m lets IR auto-docking finish while still stopping true nose-wedged/view-blocked stalls.
DOCKWATCH_STOP_M = float(os.environ.get("EBO_DOCKWATCH_STOP_M", "0.02"))
DOCKWATCH_POLL_S = float(os.environ.get("EBO_DOCKWATCH_POLL_S", "0.1"))
DOCKWATCH_SHRINK_N = max(2, int(os.environ.get("EBO_DOCKWATCH_SHRINK_N", "3")))
DOCKWATCH_STUCK_N = max(1, int(os.environ.get("EBO_DOCKWATCH_STUCK_N", "15")))
DOCKWATCH_MIN_SHRINK_M = float(os.environ.get("EBO_DOCKWATCH_MIN_SHRINK_M", "0.02"))
DOCKWATCH_MAX_STEP_M = float(os.environ.get("EBO_DOCKWATCH_MAX_STEP_M", "0.15"))
DOCKWATCH_STALE_S = float(os.environ.get("EBO_DOCKWATCH_STALE_S", "1.0"))
DOCKWATCH_MAX_BLIND_S = float(os.environ.get("EBO_DOCKWATCH_MAX_BLIND_S", "2.5"))
DOCKWATCH_CONFIRM_S = float(os.environ.get("EBO_DOCKWATCH_CONFIRM_S", "3.0"))
DOCKWATCH_WAKE_EVERY_S = 5.0
# Recovery (Juraj 2026-10-02): after a STOP the obstacle is usually clearly on one side (the routine
# already half-sees the dock). From the depth sectors (/depth/live "sectors" [deg (neg = left), m,
# kind] + free_ahead_wide_lateral_m) pick the side AWAY from the nearest obstacle (see dock_free_side);
# still unclear -> don't move, report. Then turn 90 deg toward it (rx EBO_DOCKWATCH_TURN_RX for
# EBO_DOCKWATCH_TURN_S), drive EBO_DOCKWATCH_SIDESTEP_M forward through the normal forward depth guard
# (refused -> turn 180 deg and try the other side once; refused again ->
# abort), turn 90 deg back and relaunch the dock (pre-wake + a new watch). At most
# EBO_DOCKWATCH_RECOVER_MAX retries, then "docking failed". EBO_DOCKWATCH_RECOVER=0 = stop only.
# Default off (2026-12-09): chaotic +-90 deg sidesteps pushed EBO away from its IR lighthouse dock.
# Set EBO_DOCKWATCH_RECOVER=1 to opt back into legacy sidestep recovery.
DOCKWATCH_RECOVER = os.environ.get("EBO_DOCKWATCH_RECOVER", "0").strip().lower() not in ("0", "false", "off", "no")
DOCKWATCH_RECOVER_MAX = max(0, int(os.environ.get("EBO_DOCKWATCH_RECOVER_MAX", "2")))
DOCKWATCH_TURN_RX = float(os.environ.get("EBO_DOCKWATCH_TURN_RX", "0.6"))
DOCKWATCH_TURN_S = float(os.environ.get("EBO_DOCKWATCH_TURN_S", "1.0"))
DOCKWATCH_SIDESTEP_M = float(os.environ.get("EBO_DOCKWATCH_SIDESTEP_M", "0.20"))
DOCKWATCH_SIDESTEP_LY = float(os.environ.get("EBO_DOCKWATCH_SIDESTEP_LY", "0.6"))
DOCKWATCH_SPEED_MPS = float(os.environ.get("EBO_DOCKWATCH_SPEED_MPS", "0.14"))
DOCKWATCH_SIDE_MIN_DIFF_M = float(os.environ.get("EBO_DOCKWATCH_SIDE_MIN_DIFF_M", "0.15"))
# side = AWAY from where the nearest obstacle is: the lateral offset of the closest wide-corridor point
# (depth free_ahead_wide_lateral_m, + = right) when |offset| >= this; else the nearest sector per side
# over the full visible range (+/-42 deg), else the mean per side (2026-10-02: the old +/-25 deg window
# missed a box at L42 and turned into it).
DOCKWATCH_SIDE_LAT_MIN_M = float(os.environ.get("EBO_DOCKWATCH_SIDE_LAT_MIN_M", "0.03"))


def dockwatch_config():
    return {"timeout_s": DOCKWATCH_TIMEOUT_S, "final_timeout_s": DOCKWATCH_FINAL_TIMEOUT_S,
            "stop_m": DOCKWATCH_STOP_M, "poll_s": DOCKWATCH_POLL_S,
            "shrink_n": DOCKWATCH_SHRINK_N, "stuck_n": DOCKWATCH_STUCK_N,
            "min_shrink_m": DOCKWATCH_MIN_SHRINK_M,
            "max_step_m": DOCKWATCH_MAX_STEP_M, "stale_s": DOCKWATCH_STALE_S,
            "confirm_s": DOCKWATCH_CONFIRM_S,
            "recover": {"enabled": DOCKWATCH_RECOVER, "max": DOCKWATCH_RECOVER_MAX, "turn_rx": DOCKWATCH_TURN_RX,
                        "turn_s": DOCKWATCH_TURN_S, "sidestep_m": DOCKWATCH_SIDESTEP_M,
                        "sidestep_ly": DOCKWATCH_SIDESTEP_LY, "speed_mps": DOCKWATCH_SPEED_MPS,
                        "side_min_diff_m": DOCKWATCH_SIDE_MIN_DIFF_M, "side_lat_min_m": DOCKWATCH_SIDE_LAT_MIN_M}}


def dock_approaching(values):
    """values: the last free distances (oldest first). True = shrinking steadily (driving toward it)."""
    if len(values) < DOCKWATCH_SHRINK_N:
        return False
    v = values[-DOCKWATCH_SHRINK_N:]
    steps = [a - b for a, b in zip(v, v[1:])]   # positive = closer
    return (all(0 <= s <= DOCKWATCH_MAX_STEP_M for s in steps)
            and v[0] - v[-1] >= DOCKWATCH_MIN_SHRINK_M)


def dock_free_side(sectors, wide_lateral=None):
    """Pick the side to sidestep to: AWAY from where the nearest obstacle actually is.
    sectors [[deg, m, kind], ...] (deg < 0 = left), wide_lateral = lateral offset (m, + = right) of the
    closest wide-corridor obstacle point (depth free_ahead_wide_lateral_m) or None.
    Returns (side "left"|"right"|None, info incl. "obstacle_side")."""
    def side_vals(sign):
        out = []
        for sec in sectors or []:
            try:
                deg, m = float(sec[0]), sec[1]
            except (TypeError, ValueError, IndexError):
                continue
            if m is None or deg == 0 or (deg < 0) != (sign < 0):
                continue
            out.append(float(m))
        return out

    def away(obstacle, basis, extra):
        return ("left" if obstacle == "right" else "right"), {**extra, "obstacle_side": obstacle, "basis": basis}

    info = {}
    if wide_lateral is not None:
        try:
            lat = float(wide_lateral)
        except (TypeError, ValueError):
            lat = None
        if lat is not None:
            info["obstacle_lateral_m"] = round(lat, 3)
            if abs(lat) >= DOCKWATCH_SIDE_LAT_MIN_M:
                return away("right" if lat > 0 else "left", "wide_min", info)
    ls, rs = side_vals(-1), side_vals(1)
    info.update(nearest_left_m=min(ls) if ls else None, nearest_right_m=min(rs) if rs else None)
    if ls and rs and abs(min(ls) - min(rs)) >= DOCKWATCH_SIDE_MIN_DIFF_M:
        return away("left" if min(ls) < min(rs) else "right", "nearest", info)
    info.update(far_left_m=round(sum(ls) / len(ls), 2) if ls else None,
                far_right_m=round(sum(rs) / len(rs), 2) if rs else None)
    if ls and rs and abs(info["far_left_m"] - info["far_right_m"]) >= DOCKWATCH_SIDE_MIN_DIFF_M:
        return away("left" if info["far_left_m"] < info["far_right_m"] else "right", "far", info)
    return None, {**info, "basis": "ambiguous"}


class DockWatch:
    def __init__(self, url, user, password):
        self.url = url
        self.hdr = ({"Authorization": "Basic " + base64.b64encode(f"{user}:{password}".encode()).decode()}
                    if user else {})
        self.op = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        self.lock = threading.Lock()
        self.watch_id = 0
        self.current = None      # state of the running watch (None = idle)
        self.last_event = None   # last watch end / STOP event
        self.notice = None       # STOP message for the next /action or /move result
        self.last_event_stop = None
        self.next_attempt = 0    # recovery attempt number for the next start() (0 = user dock)

    def fetch(self, hold: bool = True):
        """One /depth/live poll -> its reading dict (or None). hold=False avoids waking/holding live depth."""
        url = self.url
        if not hold:
            url = f"{url}{'&' if '?' in url else '?'}hold=0"
        with self.op.open(urllib.request.Request(url, headers=self.hdr), timeout=0.5) as r:
            return json.loads(r.read()).get("reading")

    def start(self, client="-", prewake=None, stop_m=None, final_approach=False):
        stop_m = DOCKWATCH_STOP_M if stop_m is None else float(stop_m)
        final = bool(final_approach)
        timeout_s = min(DOCKWATCH_TIMEOUT_S, DOCKWATCH_FINAL_TIMEOUT_S) if final else DOCKWATCH_TIMEOUT_S
        with self.lock:
            self.watch_id += 1
            wid = self.watch_id
            attempt, self.next_attempt = self.next_attempt, 0
            self.current = {"watch_id": wid, "started": time.time(), "client": client, "readings": 0,
                            "blind": 0, "unscaled": 0, "last_free_m": None, "corridor": None, "history": [],
                            "stopped": False, "prewake": prewake, "attempt": attempt, "stop_m": stop_m,
                            "timeout_s": timeout_s, "final_approach": final}
        print(f"[dockwatch] watching dock routine #{wid} final_approach={final} stop_m={stop_m} "
              f"timeout_s={timeout_s} {json.dumps(dockwatch_config())}", flush=True)
        threading.Thread(target=self._run, args=(wid,), name="dockwatch", daemon=True).start()
        return {"watching": True, "watch_id": wid, "stop_m": stop_m, "timeout_s": timeout_s,
                "final_approach": final}

    def cancel(self):
        """F54 #10: cancel any active dockwatch / recovery when POST /stop is called."""
        with self.lock:
            if self.current is not None:
                self.watch_id += 1
                self.current = None
                self.last_event = {"kind": "cancelled", "message": "dockwatch cancelled by /stop", "t": time.time()}

    def pre_check(self):
        """Before CMD_DOCK: a fresh reading whose WIDE free distance is already < DOCKWATCH_STOP_M
        -> {"free_m", "corridor", "sectors", "kind"}; otherwise None (dock normally)."""
        try:
            rd = self.fetch()
        except Exception:
            return None
        if not rd or time.time() - float(rd.get("frame_t") or 0) > DOCKWATCH_STALE_S:
            return None
        if "free_ahead_wide_m" in rd:
            free, kind, corridor = rd.get("free_ahead_wide_m"), rd.get("free_ahead_wide_kind"), "wide"
            if rd.get("wide_half_width_m") is not None:
                corridor = f"wide +/-{rd['wide_half_width_m']:.2f} m"
        else:
            free, kind, corridor = rd.get("free_ahead_m"), rd.get("free_ahead_kind"), "narrow (no wide corridor)"
        if free is None or float(free) >= DOCKWATCH_STOP_M:
            return None
        return {"free_m": float(free), "kind": kind, "corridor": corridor, "sectors": rd.get("sectors"),
                "wide_lateral_m": rd.get("free_ahead_wide_lateral_m")}

    def start_blocked(self, prewake=None, pre=None, client="-"):
        """Blocked before docking: open a watch entry and run the sidestep recovery in the background
        (it relaunches the dock itself); counts as a recovery attempt."""
        with self.lock:
            self.watch_id += 1
            wid = self.watch_id
            attempt, self.next_attempt = self.next_attempt, 0
            self.current = {"watch_id": wid, "started": time.time(), "client": client, "readings": 1,
                            "blind": 0, "unscaled": 0, "last_free_m": pre["free_m"], "corridor": pre["corridor"],
                            "history": [pre["free_m"]], "stopped": True, "prewake": prewake,
                            "attempt": attempt, "pre_dock_blocked": True}
        ev = {"kind": "stopped", "pre_dock": True, "free_m": pre["free_m"], "corridor": pre["corridor"],
              "sectors": pre.get("sectors"), "wide_lateral_m": pre.get("wide_lateral_m"),
              "stop_m": DOCKWATCH_STOP_M,
              "message": f"blocked before docking: obstacle {pre['free_m']:.2f} m ahead"}
        print(f"[dockwatch] blocked before docking #{wid} (attempt {attempt}): {json.dumps(ev)}", flush=True)

        def run():
            if attempt >= DOCKWATCH_RECOVER_MAX:
                msg = (f"docking failed after {DOCKWATCH_RECOVER_MAX} attempts: blocked before docking, "
                       f"obstacle {pre['free_m']:.2f} m ahead")
                self._add_notice(msg)
                return self._end(wid, {**ev, "kind": "failed", "message": msg, "attempt": attempt})
            self._recover(wid, ev, attempt)
        threading.Thread(target=run, name="dockwatch-pre", daemon=True).start()
        return {"watching": True, "watch_id": wid, "pre_dock_blocked": True}

    def take_notice(self):
        with self.lock:
            n, self.notice = self.notice, None
        return n

    def _add_notice(self, msg):
        with self.lock:
            self.notice = msg if not self.notice else f"{self.notice} ; {msg}"

    def _attempt(self, wid):
        with self.lock:
            return (self.current or {}).get("attempt", 0) if self.watch_id == wid else 0

    def _recover(self, wid, stop_ev, attempt):
        """After a confirmed STOP (or blocked before docking): sidestep AWAY from the obstacle and relaunch
        the dock; if the sidestep forward is refused, turn 180 deg and try the other side once."""
        free = stop_ev.get("free_m")
        sectors, lateral = stop_ev.get("sectors"), stop_ev.get("wide_lateral_m")
        try:   # prefer a fresh reading (the robot has stopped)
            rd = self.fetch()
            if rd and rd.get("sectors") and time.time() - float(rd.get("frame_t") or 0) <= DOCKWATCH_STALE_S:
                sectors, lateral = rd["sectors"], rd.get("free_ahead_wide_lateral_m")
        except Exception:
            pass
        side, sinfo = dock_free_side(sectors, lateral)
        base = {**stop_ev, "side": side, "side_info": sinfo, "attempt": attempt + 1}
        pre_dock = bool(stop_ev.get("pre_dock"))
        what = "blocked before docking" if pre_dock else "docking blocked"
        if side is None:
            if pre_dock:
                msg = f"blocked before docking, side unclear: obstacle {free:.2f} m ahead - not moving"
            else:
                msg = f"docking blocked: obstacle {free:.2f} m ahead, no clearly freer side - not moving"
            self._add_notice(msg)
            return self._end(wid, {**base, "kind": "stopped", "recovery": "ambiguous", "message": msg})
        obstacle_side = sinfo.get("obstacle_side") or ("right" if side == "left" else "left")
        other = "right" if side == "left" else "left"
        rx = DOCKWATCH_TURN_RX if side == "right" else -DOCKWATCH_TURN_RX
        steps = []
        fwd_s = DOCKWATCH_SIDESTEP_M / max(DOCKWATCH_SPEED_MPS, 0.01)

        def gone():
            return self.watch_id != wid

        def docked():
            return bridge.charge == 1

        def recovery_turn(deg, fallback_rx, fallback_s):
            """F54 #20: closed-loop camera turn for DockWatch recovery (falls back to timed move if video unavailable)."""
            stop0 = _stop_count
            if not bridge.paused and _turn_lock.acquire(blocking=False):
                try:
                    if _turn_video_on():
                        r_t = ebo_turn.run_turn(
                            float(deg), 12.0, 12, _turn_pulse, turn_vision(),
                            _turn_config(), log=lambda m: print(m, flush=True),
                            depth=_turn_depth, depth_meta=_turn_depth_last_meta,
                            stopped=lambda: gone() or _stop_count != stop0)
                        return {"ok": bool(r_t.get("ok")), "turned_deg": r_t.get("turned_deg"),
                                "method": r_t.get("method") or "closed_loop",
                                "blank_wall_fallback": bool(r_t.get("blank_wall_fallback")),
                                "reason": r_t.get("reason")}
                except Exception as e:
                    print(f"[dockwatch] closed-loop turn fallback ({e})", flush=True)
                finally:
                    _turn_depth_tls.last_rd = None
                    if bridge is not None and hasattr(bridge, "release_video_lease"):
                        bridge.release_video_lease("turn")
                    _turn_lock.release()
            r_m = do_move(0.0, fallback_rx, fallback_s)
            return {**r_m, "method": "timed_fallback"}

        turn_deg = 90.0 if side == "right" else -90.0
        print(f"[dockwatch] recover {attempt + 1}/{DOCKWATCH_RECOVER_MAX}: obstacle {free:.2f} m on the "
              f"{obstacle_side}, sidestep {side} {json.dumps(sinfo)}", flush=True)
        r = recovery_turn(turn_deg, rx, DOCKWATCH_TURN_S)
        steps.append({"turn": side, "deg": turn_deg, "turned_deg": r.get("turned_deg"),
                      "method": r.get("method"), "ok": r.get("ok")})
        if gone():
            return
        if docked():
            return self._end(wid, {**base, "kind": "docked", "message": "docked (charging)", "steps": steps})
        r = do_move(DOCKWATCH_SIDESTEP_LY, 0.0, fwd_s)
        steps.append({"forward_m": DOCKWATCH_SIDESTEP_M, "side": side, "ok": r.get("ok"), "reason": r.get("reason")})
        went, back_rx, back_deg = side, -rx, -turn_deg
        if not r.get("ok"):
            first_reason = r.get("reason") or "guard"
            if gone():
                return
            # the chosen side is blocked too: turn 180 deg and try the other side once
            print(f"[dockwatch] sidestep {side} refused ({first_reason}) - turning 180 to try {other}", flush=True)
            r = recovery_turn(-2.0 * turn_deg, -rx, 2 * DOCKWATCH_TURN_S)
            steps.append({"turn": other, "deg": 180, "turned_deg": r.get("turned_deg"),
                          "method": r.get("method"), "ok": r.get("ok")})
            if gone():
                return
            if docked():
                return self._end(wid, {**base, "kind": "docked", "message": "docked (charging)", "steps": steps})
            r = do_move(DOCKWATCH_SIDESTEP_LY, 0.0, fwd_s)
            steps.append({"forward_m": DOCKWATCH_SIDESTEP_M, "side": other, "ok": r.get("ok"),
                          "reason": r.get("reason")})
            if not r.get("ok"):
                msg = (f"{what}: obstacle {free:.2f} m on the {obstacle_side} - sidestep {side} refused "
                       f"({first_reason}), sidestep {other} refused too ({r.get('reason') or 'guard'}); stopped")
                self._add_notice(msg)
                print(f"[dockwatch] recover aborted (both sides) {json.dumps(steps)}", flush=True)
                return self._end(wid, {**base, "kind": "recovery_aborted", "message": msg, "steps": steps})
            went, back_rx, back_deg = other, rx, turn_deg
        if gone():
            return
        r = recovery_turn(back_deg, back_rx, DOCKWATCH_TURN_S)
        steps.append({"turn_back": "right" if back_rx > 0 else "left", "deg": back_deg,
                      "turned_deg": r.get("turned_deg"), "method": r.get("method"), "ok": r.get("ok")})
        if gone():
            return
        msg = (f"{what}: obstacle {free:.2f} m on the {obstacle_side} - sidestepped {went}"
               f"{'' if went == side else f' ({side} was blocked)'}, "
               f"{'docking' if pre_dock else 'retrying'} ({attempt + 1}/{DOCKWATCH_RECOVER_MAX})")
        self._add_notice(msg)
        self._end(wid, {**base, "kind": "recovering", "message": msg, "steps": steps})
        with self.lock:
            self.next_attempt = attempt + 1
        print(f"[dockwatch] relaunching dock (attempt {attempt + 1}/{DOCKWATCH_RECOVER_MAX})", flush=True)
        do_action("dock")

    def status(self):
        with self.lock:
            cur = dict(self.current) if self.current else None
            ev = dict(self.last_event) if self.last_event else None
        if cur:
            cur["elapsed_s"] = round(time.time() - cur["started"], 1)
        return {"enabled": True, "active": cur is not None, "watch": cur, "last_event": ev,
                "config": dockwatch_config()}

    def _stop_robot(self):
        lk = guard.lock if guard is not None else threading.Lock()
        with lk:
            for _ in range(5):
                send_motor()
                time.sleep(0.02)

    def _end(self, wid, event):
        with self.lock:
            if self.watch_id != wid:
                return
            cur = self.current or {}
            event = {"watch_id": wid, "t": time.time(),
                     "elapsed_s": round(time.time() - cur.get("started", time.time()), 1),
                     "readings": cur.get("readings", 0), "blind": cur.get("blind", 0),
                     "unscaled": cur.get("unscaled", 0), "prewake": cur.get("prewake"), **event}
            self.last_event = event
            self.current = None
        print(f"[dockwatch] end {json.dumps(event)}", flush=True)

    def _run(self, wid):
        with self.lock:
            cur0 = self.current if self.watch_id == wid else None
            stop_m = float(cur0["stop_m"]) if (cur0 and cur0.get("stop_m") is not None) else DOCKWATCH_STOP_M
            timeout_s = float(cur0["timeout_s"]) if (cur0 and cur0.get("timeout_s") is not None) else DOCKWATCH_TIMEOUT_S
        t0 = time.monotonic()
        values, last_seq, last_wake = [], None, -1e9
        stop_at = stop_free = None   # monotonic time / distance of the STOP
        blind_since = None           # F54 #2: fail-closed if depth stays blind >= DOCKWATCH_MAX_BLIND_S
        stuck_n = 0                  # Bug #2: consecutive stuck-close / blocked polls while not docked
        while True:
            if self.watch_id != wid:
                return   # superseded by a newer dock action or /stop
            now = time.monotonic()
            if bridge.charge == 1:
                stuck_n = 0
                ev = {"kind": "docked", "message": "docked (charging)"}
                if stop_at is not None:
                    ev = {**self.last_event_stop, "kind": "stopped", "charging_after_stop": True}
                return self._end(wid, ev)
            if stop_at is not None and now - stop_at >= DOCKWATCH_CONFIRM_S:
                ev = {**self.last_event_stop, "final_free_m": values[-1] if values else None}
                if not DOCKWATCH_RECOVER:
                    return self._end(wid, ev)
                attempt = self._attempt(wid)
                if attempt >= DOCKWATCH_RECOVER_MAX:
                    msg = (f"docking failed after {DOCKWATCH_RECOVER_MAX} attempts: obstacle "
                           f"{ev.get('free_m', 0):.2f} m ahead")
                    self._add_notice(msg)
                    return self._end(wid, {**ev, "kind": "failed", "message": msg, "attempt": attempt})
                return self._recover(wid, ev, attempt)
            if now - t0 >= timeout_s:
                return self._end(wid, {"kind": "timeout",
                                       "message": f"dock watch ended after {timeout_s:.0f} s without charging"})
            try:
                rd = self.fetch()
            except Exception:
                rd = None
            fresh = (rd is not None and rd.get("seq") != last_seq
                     and time.time() - float(rd.get("frame_t") or 0) <= DOCKWATCH_STALE_S)
            if not fresh:
                if rd is None or time.time() - float(rd.get("frame_t") or 0) > DOCKWATCH_STALE_S:
                    with self.lock:
                        if self.current:
                            self.current["blind"] += 1
                    values = []
                    stuck_n = 0
                    if guard is not None and now - last_wake >= DOCKWATCH_WAKE_EVERY_S:
                        last_wake = now
                        guard.wake()
                    if stop_at is None and now - t0 >= 2.0:
                        if blind_since is None:
                            blind_since = now
                        elif now - blind_since >= DOCKWATCH_MAX_BLIND_S:
                            self._stop_robot()
                            msg = f"docking stopped: depth blind for {now - blind_since:.1f} s (fail-closed)"
                            self._add_notice(msg)
                            ev = {"kind": "stopped_blind", "message": msg, "elapsed_s": round(now - t0, 1)}
                            print(f"[dockwatch] STOP_BLIND {json.dumps(ev)}", flush=True)
                            return self._end(wid, ev)
                time.sleep(DOCKWATCH_POLL_S)
                continue
            blind_since = None
            last_seq = rd.get("seq")
            if "free_ahead_wide_m" in rd:
                free, kind, corridor = rd.get("free_ahead_wide_m"), rd.get("free_ahead_wide_kind"), "wide"
                if rd.get("wide_half_width_m") is not None:
                    corridor = f"wide +/-{rd['wide_half_width_m']:.2f} m"
            else:
                free, kind, corridor = rd.get("free_ahead_m"), rd.get("free_ahead_kind"), "narrow (no wide corridor)"
            blocked = (kind == "blocked" or rd.get("free_ahead_kind") == "blocked"
                       or bool(rd.get("view_blocked")))
            if free is None or blocked:
                values = []   # unknown or blocked view: no trend
            else:
                values = (values + [float(free)])[-max(DOCKWATCH_SHRINK_N, 2):]
            if bridge.charge == 1:
                stuck_n = 0
            elif blocked or (free is not None and float(free) <= stop_m):
                stuck_n += 1
            else:
                stuck_n = 0
            with self.lock:
                if self.current and self.watch_id == wid:
                    self.current.update(readings=self.current["readings"] + 1, last_free_m=free,
                                        last_kind=kind, corridor=corridor, history=list(values),
                                        stuck_polls=stuck_n,
                                        unscaled=self.current.get("unscaled", 0) + (free is None))
            if free is None and not blocked:
                time.sleep(DOCKWATCH_POLL_S)
                continue
            if stop_at is None:
                approaching_stop = (not blocked and free is not None
                                    and float(free) < stop_m and dock_approaching(values))
                stuck_stop = (bridge.charge != 1 and stuck_n >= DOCKWATCH_STUCK_N)
                if approaching_stop or stuck_stop:
                    self._stop_robot()
                    eff_free = 0.0 if free is None else float(free)
                    stop_at, stop_free = time.monotonic(), eff_free
                    if approaching_stop:
                        msg = f"docking stopped: obstacle {eff_free:.2f} m ahead"
                    elif blocked:
                        msg = f"docking stopped: view blocked ({stuck_n} polls)"
                    else:
                        msg = f"docking stopped: stuck at obstacle {eff_free:.2f} m ahead ({stuck_n} polls)"
                    ev = {"kind": "stopped", "message": msg, "free_m": eff_free, "corridor": corridor,
                          "history": list(values), "stop_m": stop_m,
                          "elapsed_s": round(now - t0, 1), "resends": 0, "sectors": rd.get("sectors"),
                          "wide_lateral_m": rd.get("free_ahead_wide_lateral_m")}
                    if stuck_stop and not approaching_stop:
                        ev["stuck_polls"] = stuck_n
                        if blocked:
                            ev["view_blocked"] = True
                    self.last_event_stop = ev
                    with self.lock:
                        if self.watch_id == wid:
                            if not DOCKWATCH_RECOVER:
                                self.notice = msg
                            self.last_event = {**ev, "watch_id": wid, "t": time.time(), "confirming": True}
                            if self.current:
                                self.current["stopped"] = True
                    print(f"[dockwatch] STOP {json.dumps(ev)}", flush=True)
            elif (not blocked and free is not None and stop_free is not None
                  and float(free) <= stop_free - DOCKWATCH_MIN_SHRINK_M and dock_approaching(values)):
                # still closing after the STOP: the firmware routine may ignore motor-zero frames
                self._stop_robot()
                stop_free = float(free)
                self.last_event_stop = {**self.last_event_stop, "still_closing_after_stop": True,
                                        "resends": self.last_event_stop["resends"] + 1, "min_free_m": float(free)}
                print(f"[dockwatch] still closing after STOP, stop re-sent {json.dumps(self.last_event_stop)}",
                      flush=True)
            time.sleep(DOCKWATCH_POLL_S)


dockwatch = None


# ---------------- HTTP API + web panel (optional basic auth) ----------------
bridge = None
_talk_owner = threading.Lock()

def _valid_basic_auth(header: str | None) -> bool:
    if not WEB_USER:
        return True
    try:
        scheme, encoded = (header or "").split(" ", 1)
        if scheme.lower() != "basic":
            return False
        decoded = base64.b64decode(encoded, validate=True).decode("utf-8")
        username, password = decoded.split(":", 1)
    except (ValueError, UnicodeError):
        return False
    return (secrets.compare_digest(username, WEB_USER) and
            secrets.compare_digest(password, WEB_PASS or ""))

def require_auth(connection: HTTPConnection):
    if connection.scope["type"] == "websocket":
        return  # WebSockets are checked explicitly before accept().
    if connection.url.path == "/sleep.svg":   # public: harmless fallback graphic, usable as a card image
        return
    if not _valid_basic_auth(connection.headers.get("authorization")):
        raise HTTPException(status_code=401, detail="Unauthorized", headers={"WWW-Authenticate": "Basic"})

app = FastAPI(dependencies=[Depends(require_auth)])
app.add_middleware(cmdlog.CommandLogMiddleware)   # always-on HTTP log + request id as TX origin

@app.get("/", response_class=HTMLResponse)
def index():
    p = Path(__file__).parent / "ebo.html"
    return p.read_text(encoding="utf-8") if p.exists() else "<h1>EBO-SE</h1>"

@app.get("/sleep.svg")
def sleep_image():
    p = Path(__file__).parent / "sleep.svg"
    if not p.exists():
        raise HTTPException(status_code=404)
    return Response(content=p.read_text(encoding="utf-8"), media_type="image/svg+xml")

# WHEP (WebRTC) signaling proxy: the panel (already behind web auth) posts its SDP offer
# here same-origin, and we forward it to mediamtx with the stream credentials in the
# Authorization header — so no credentials ever appear in a browser URL (Chrome blocks
# subresource URLs with embedded credentials). Media still flows peer-to-peer.
_WHEP_UP = f"http://127.0.0.1:8889/{RTSP_PATH}/whep"

def _whep_proxy(offer: bytes) -> Response:
    headers = {"Content-Type": "application/sdp"}
    if STREAM_PASS:
        tok = base64.b64encode(f"{STREAM_USER}:{STREAM_PASS}".encode()).decode()
        headers["Authorization"] = "Basic " + tok
    req = urllib.request.Request(_WHEP_UP, data=offer, headers=headers, method="POST")
    try:
        with urllib.request.urlopen(req, timeout=10) as r:
            return Response(content=r.read(), media_type=r.headers.get("Content-Type", "application/sdp"))
    except urllib.error.HTTPError as e:
        return Response(content=e.read(), status_code=e.code, media_type="application/sdp")

@app.post("/whep")
async def whep(request: Request):
    offer = await request.body()
    return await run_in_threadpool(_whep_proxy, offer)

# HLS (LL-HLS) reverse proxy. WebRTC media is peer-to-peer and can't cross the Cloudflare tunnel,
# so when the panel is opened remotely it falls back to HLS, which is plain HTTP and proxied here
# (same-origin, already behind web auth; mediamtx's stream credentials are injected server-side).
def _hls_open(path: str, query: str):
    url = f"http://127.0.0.1:8888/{path}" + (("?" + query) if query else "")
    opener = urllib.request.build_opener(urllib.request.HTTPCookieProcessor(http.cookiejar.CookieJar()))
    req = urllib.request.Request(url)
    if STREAM_PASS:
        req.add_header("Authorization", "Basic " + base64.b64encode(f"{STREAM_USER}:{STREAM_PASS}".encode()).decode())
    return opener.open(req, timeout=20)   # response object (raises HTTPError on 4xx/5xx)

@app.get("/hls/{path:path}")
async def hls(path: str, request: Request):
    try:
        r = await run_in_threadpool(_hls_open, path, request.url.query)
    except urllib.error.HTTPError as e:
        return Response(content=e.read(), status_code=e.code,
                        media_type=e.headers.get("Content-Type", "application/json"))
    except Exception:
        return Response(content=b"", status_code=502)
    # Stream the bytes through (chunked) instead of buffering the whole response: lets LL-HLS
    # parts/segments flow promptly and avoids adding a full-response delay through the tunnel.
    def gen():
        try:
            while True:
                chunk = r.read(65536)
                if not chunk: break
                yield chunk
        finally:
            r.close()
    return StreamingResponse(gen(), media_type=r.headers.get("Content-Type", "application/octet-stream"))

# ---- Standalone local persisted calibration + optional lab-only arena-tracker hook ----
# Production default: ARENA_TRACKER_URL_DEFAULT = "" (OFF -> ZERO network calls to arena-tracker).
# Developers may explicitly set EBO_ARENA_TRACKER_URL=http://127.0.0.1:8042 during temporary lab calibration.
ARENA_TRACKER_URL_DEFAULT = ""
ARENA_TRACKER_TIMEOUT_S = float(os.environ.get("EBO_ARENA_TRACKER_TIMEOUT_S", "0.20"))
ARENA_CALIB_CACHE_S = float(os.environ.get("EBO_ARENA_CALIB_CACHE_S", "60.0"))
ARENA_CALIB_SCALE_MIN = 0.75
ARENA_CALIB_SCALE_MAX = 1.35
ARENA_CALIB_MIN_SAMPLES = 3
ARENA_CALIB_RECORD = os.environ.get("EBO_ARENA_CALIB_RECORD", "1").strip().lower() not in (
    "0", "false", "off", "no",
)
EBO_CALIB_FILE_DEFAULT = os.path.join(EBO_DIR, "ebo_local_calib.json")


def _normalize_tracker_url(raw: str | None) -> str:
    val = ("" if raw is None else str(raw)).strip().rstrip("/")
    if val.lower() in ("", "0", "off", "false", "no", "none"):
        return ""
    return val


def _parse_clamped_scale(
    val,
    scale_min: float = ARENA_CALIB_SCALE_MIN,
    scale_max: float = ARENA_CALIB_SCALE_MAX,
) -> float | None:
    if isinstance(val, bool) or val is None:
        return None
    try:
        f = float(val)
    except (TypeError, ValueError):
        return None
    if not (math.isfinite(f) and f > 0.0):
        return None
    return round(max(float(scale_min), min(float(scale_max), f)), 4)


def _default_calib_file() -> str:
    raw = os.environ.get("EBO_CALIB_FILE")
    if raw is not None:
        return str(raw).strip()
    return os.path.join(EBO_DIR, "ebo_local_calib.json")


def parse_arena_calib_summary(
    summary,
    min_samples: int = ARENA_CALIB_MIN_SAMPLES,
    scale_min: float = ARENA_CALIB_SCALE_MIN,
    scale_max: float = ARENA_CALIB_SCALE_MAX,
) -> dict:
    """Extract clamped turn_scale and dist_scale for robots.ebo from arena-tracker /calib/summary.
    Requires >= min_samples valid samples and finite positive scale; clamps strictly to [0.75, 1.35]."""
    out = {
        "turn_scale": 1.0, "turn_samples": 0, "turn_calibrated": False,
        "dist_scale": 1.0, "dist_samples": 0, "dist_calibrated": False,
    }
    if not isinstance(summary, dict):
        return out
    robots = summary.get("robots")
    if not isinstance(robots, dict):
        return out
    ebo = robots.get("ebo")
    if not isinstance(ebo, dict):
        return out

    def _valid_scale(val):
        if isinstance(val, (int, float)) and not isinstance(val, bool):
            f = float(val)
            if math.isfinite(f) and f > 0.0:
                return max(scale_min, min(scale_max, f))
        return None

    by_action = ebo.get("by_action")
    if isinstance(by_action, dict):
        turn_entry = by_action.get("turn") if isinstance(by_action.get("turn"), dict) else {}
        turn_n = int(turn_entry.get("count") or 0)
        raw_ts = turn_entry.get("turn_scale")
        if raw_ts is None and turn_n >= min_samples:
            raw_ts = ebo.get("turn_scale")

        fwd_entry = by_action.get("forward") if isinstance(by_action.get("forward"), dict) else {}
        dist_n = int(fwd_entry.get("count") or 0)
        raw_ds = fwd_entry.get("dist_scale")
        if raw_ds is None and dist_n >= min_samples:
            raw_ds = ebo.get("dist_scale")
    else:
        turn_n = int(ebo.get("turn_count") if ebo.get("turn_count") is not None else (ebo.get("sample_count") or 0))
        raw_ts = ebo.get("turn_scale")
        dist_n = int(ebo.get("dist_count") if ebo.get("dist_count") is not None else (ebo.get("sample_count") or 0))
        raw_ds = ebo.get("dist_scale")

    out["turn_samples"] = max(0, turn_n)
    out["dist_samples"] = max(0, dist_n)
    ts = _valid_scale(raw_ts)
    if ts is not None and out["turn_samples"] >= min_samples:
        out["turn_scale"] = round(ts, 4)
        out["turn_calibrated"] = True
    ds = _valid_scale(raw_ds)
    if ds is not None and out["dist_samples"] >= min_samples:
        out["dist_scale"] = round(ds, 4)
        out["dist_calibrated"] = True
    return out


class ArenaCalibClient:
    """Standalone local persisted calibration (`ebo_local_calib.json` + `EBO_TURN_SCALE`/`EBO_DIST_SCALE`)
    with an opt-in temporary lab-only `arena-tracker` client (OFF by default -> zero network calls)."""

    def __init__(
        self,
        url: str | None = None,
        timeout_s: float = ARENA_TRACKER_TIMEOUT_S,
        cache_s: float = ARENA_CALIB_CACHE_S,
        min_samples: int = ARENA_CALIB_MIN_SAMPLES,
        scale_min: float = ARENA_CALIB_SCALE_MIN,
        scale_max: float = ARENA_CALIB_SCALE_MAX,
        record_enabled: bool = ARENA_CALIB_RECORD,
        local_calib_file: str | None = None,
        clock=time.monotonic,
        opener=None,
    ):
        raw_url = os.environ.get("EBO_ARENA_TRACKER_URL", ARENA_TRACKER_URL_DEFAULT) if url is None else url
        self.url = _normalize_tracker_url(raw_url)
        self.timeout_s = max(0.05, float(timeout_s))
        self.cache_s = max(1.0, float(cache_s))
        self.min_samples = int(min_samples)
        self.scale_min = float(scale_min)
        self.scale_max = float(scale_max)
        self.record_enabled = bool(record_enabled)
        self.local_calib_file = _default_calib_file() if local_calib_file is None else str(local_calib_file).strip()
        self._clock = clock
        self._op = opener or urllib.request.build_opener(urllib.request.ProxyHandler({}))
        self._lock = threading.Lock()
        self._fetched_once = False
        self._last_fetch_mono = 0.0
        self._offline_until = 0.0
        self._online = False
        self._cached_summary = None
        self._parsed = parse_arena_calib_summary(None, self.min_samples, self.scale_min, self.scale_max)
        self._local_turn_scale: float | None = None
        self._local_dist_scale: float | None = None
        self._local_updated_ts: float | None = None
        self._load_local_calib()

    def _load_local_calib(self) -> None:
        path = self.local_calib_file
        if not path or not os.path.isfile(path):
            return
        try:
            with open(path, "r", encoding="utf-8") as fh:
                data = json.load(fh)
        except Exception:
            return
        if not isinstance(data, dict):
            return
        ts = _parse_clamped_scale(data.get("turn_scale"), self.scale_min, self.scale_max)
        ds = _parse_clamped_scale(data.get("dist_scale"), self.scale_min, self.scale_max)
        upd = data.get("updated_ts")
        with self._lock:
            self._local_turn_scale = ts
            self._local_dist_scale = ds
            self._local_updated_ts = float(upd) if isinstance(upd, (int, float)) and not isinstance(upd, bool) else None

    def set_local_calib(
        self,
        *,
        turn_scale=None,
        dist_scale=None,
        persist: bool = True,
    ) -> dict:
        """Set and atomically persist standalone local calibration scales (clamped to [scale_min, scale_max])."""
        new_ts = None
        if turn_scale is not None:
            new_ts = _parse_clamped_scale(turn_scale, self.scale_min, self.scale_max)
            if new_ts is None:
                raise ValueError("turn_scale must be a finite positive number")
        new_ds = None
        if dist_scale is not None:
            new_ds = _parse_clamped_scale(dist_scale, self.scale_min, self.scale_max)
            if new_ds is None:
                raise ValueError("dist_scale must be a finite positive number")
        now_ts = round(time.time(), 3)
        with self._lock:
            if new_ts is not None:
                self._local_turn_scale = new_ts
            if new_ds is not None:
                self._local_dist_scale = new_ds
            self._local_updated_ts = now_ts
            payload = {
                "turn_scale": self._local_turn_scale,
                "dist_scale": self._local_dist_scale,
                "updated_ts": self._local_updated_ts,
                "scale_bounds": [self.scale_min, self.scale_max],
            }
            path = self.local_calib_file
        if persist and path:
            parent = os.path.dirname(os.path.abspath(path))
            if parent:
                os.makedirs(parent, exist_ok=True)
            fd, tmp_path = tempfile.mkstemp(prefix=".ebo_local_calib.", suffix=".tmp", dir=parent or ".")
            try:
                with os.fdopen(fd, "w", encoding="utf-8") as fh:
                    json.dump(payload, fh, indent=2, sort_keys=True)
                    fh.write("\n")
                    fh.flush()
                    os.fsync(fh.fileno())
                os.replace(tmp_path, path)
            except Exception:
                if os.path.exists(tmp_path):
                    try:
                        os.unlink(tmp_path)
                    except OSError:
                        pass
                raise
        return self.info()

    def _resolved_scales_locked(self) -> dict:
        p = dict(self._parsed)
        env_ts = _parse_clamped_scale(os.environ.get("EBO_TURN_SCALE"), self.scale_min, self.scale_max)
        env_ds = _parse_clamped_scale(os.environ.get("EBO_DIST_SCALE"), self.scale_min, self.scale_max)

        if self.url and p["turn_calibrated"]:
            turn_scale = p["turn_scale"]
            turn_samples = p["turn_samples"]
            turn_cal = True
            turn_src = "arena_tracker"
        elif env_ts is not None:
            turn_scale = env_ts
            turn_samples = 0
            turn_cal = True
            turn_src = "env"
        elif self._local_turn_scale is not None:
            turn_scale = self._local_turn_scale
            turn_samples = 0
            turn_cal = True
            turn_src = "local_file"
        else:
            turn_scale = 1.0
            turn_samples = p["turn_samples"]
            turn_cal = False
            turn_src = "default"

        if self.url and p["dist_calibrated"]:
            dist_scale = p["dist_scale"]
            dist_samples = p["dist_samples"]
            dist_cal = True
            dist_src = "arena_tracker"
        elif env_ds is not None:
            dist_scale = env_ds
            dist_samples = 0
            dist_cal = True
            dist_src = "env"
        elif self._local_dist_scale is not None:
            dist_scale = self._local_dist_scale
            dist_samples = 0
            dist_cal = True
            dist_src = "local_file"
        else:
            dist_scale = 1.0
            dist_samples = p["dist_samples"]
            dist_cal = False
            dist_src = "default"

        return {
            "turn_scale": turn_scale,
            "turn_samples": turn_samples,
            "turn_calibrated": turn_cal,
            "turn_source": turn_src,
            "dist_scale": dist_scale,
            "dist_samples": dist_samples,
            "dist_calibrated": dist_cal,
            "dist_source": dist_src,
        }

    def reset_cache(self):
        with self._lock:
            self._fetched_once = False
            self._last_fetch_mono = 0.0
            self._offline_until = 0.0
            self._online = False
            self._cached_summary = None
            self._parsed = parse_arena_calib_summary(None, self.min_samples, self.scale_min, self.scale_max)

    def get_summary(self, force: bool = False):
        if not self.url:
            return None
        now = self._clock()
        with self._lock:
            if not force and self._fetched_once and (now - self._last_fetch_mono) < self.cache_s:
                return self._cached_summary
        try:
            req = urllib.request.Request(f"{self.url}/calib/summary", method="GET")
            with self._op.open(req, timeout=self.timeout_s) as r:
                data = json.loads(r.read())
            parsed = parse_arena_calib_summary(data, self.min_samples, self.scale_min, self.scale_max)
            t_done = self._clock()
            with self._lock:
                self._cached_summary = data
                self._parsed = parsed
                self._last_fetch_mono = t_done
                self._fetched_once = True
                self._online = True
                self._offline_until = 0.0
            return data
        except Exception:
            t_done = self._clock()
            with self._lock:
                self._last_fetch_mono = t_done
                self._fetched_once = True
                self._online = False
                self._offline_until = t_done + self.cache_s
            return self._cached_summary

    def effective_deg_per_s(self, base_deg_per_s: float | None = None):
        base = float(base_deg_per_s if base_deg_per_s is not None else ebo_turn.load_config()["deg_per_s"])
        self.get_summary()
        with self._lock:
            r = self._resolved_scales_locked()
            online = self._online
        eff = round(base * r["turn_scale"], 2)
        meta = {**r, "enabled": bool(self.url), "tracker_enabled": bool(self.url), "online": online,
                "base_deg_per_s": round(base, 2), "eff_deg_per_s": eff}
        return eff, meta

    def info(self) -> dict:
        base = float(ebo_turn.load_config()["deg_per_s"])
        self.get_summary()
        with self._lock:
            r = self._resolved_scales_locked()
            online = self._online
            age_s = round(max(0.0, self._clock() - self._last_fetch_mono), 1) if self._fetched_once else None
            local_snap = {
                "file": self.local_calib_file or None,
                "turn_scale": self._local_turn_scale,
                "dist_scale": self._local_dist_scale,
                "updated_ts": self._local_updated_ts,
            }
        return {
            "enabled": bool(self.url),
            "tracker_enabled": bool(self.url),
            "online": online,
            "base_deg_per_s": round(base, 2),
            "eff_deg_per_s": round(base * r["turn_scale"], 2),
            "turn_scale": r["turn_scale"],
            "turn_samples": r["turn_samples"],
            "turn_calibrated": r["turn_calibrated"],
            "turn_source": r["turn_source"],
            "dist_scale": r["dist_scale"],
            "dist_samples": r["dist_samples"],
            "dist_calibrated": r["dist_calibrated"],
            "dist_source": r["dist_source"],
            "local_calib": local_snap,
            "scale_bounds": [self.scale_min, self.scale_max],
            "cache_s": self.cache_s,
            "age_s": age_s,
        }

    def start_calib(self, action: str, cmd_dist_m: float = 0.0, cmd_deg: float = 0.0, meta: dict | None = None):
        if not self.url or not self.record_enabled:
            return None
        now = self._clock()
        with self._lock:
            if self._offline_until > now:
                return None
        payload = json.dumps({
            "robot": "ebo",
            "action": str(action),
            "cmd_dist_m": round(float(cmd_dist_m), 4),
            "cmd_deg": round(float(cmd_deg), 2),
            "meta": dict(meta or {}),
        }).encode("utf-8")
        try:
            req = urllib.request.Request(
                f"{self.url}/calib/start",
                data=payload,
                method="POST",
                headers={"Content-Type": "application/json"},
            )
            with self._op.open(req, timeout=self.timeout_s) as r:
                resp = json.loads(r.read())
            with self._lock:
                self._online = True
                self._offline_until = 0.0
            tok = resp.get("token") if isinstance(resp, dict) and resp.get("ok") else None
            return str(tok) if tok else None
        except Exception:
            t_done = self._clock()
            with self._lock:
                self._online = False
                self._offline_until = t_done + self.cache_s
            return None

    def finish_calib(self, token: str | None, async_send: bool = True) -> bool:
        if not token or not self.url or not self.record_enabled:
            return False
        now = self._clock()
        with self._lock:
            if self._offline_until > now:
                return False

        def _send() -> bool:
            payload = json.dumps({"token": str(token), "robot": "ebo"}).encode("utf-8")
            try:
                req = urllib.request.Request(
                    f"{self.url}/calib/finish",
                    data=payload,
                    method="POST",
                    headers={"Content-Type": "application/json"},
                )
                with self._op.open(req, timeout=self.timeout_s) as r:
                    r.read()
                with self._lock:
                    self._online = True
                    self._offline_until = 0.0
                return True
            except Exception:
                t_done = self._clock()
                with self._lock:
                    self._online = False
                    self._offline_until = t_done + self.cache_s
                return False

        if async_send:
            threading.Thread(target=_send, name="arena-calib-finish", daemon=True).start()
            return True
        return _send()


arena_calib = ArenaCalibClient()


class LocalCalib(BaseModel):
    turn_scale: Optional[float] = None
    dist_scale: Optional[float] = None


@app.get("/calib/local")
def get_local_calib():
    return JSONResponse({"ok": True, "calib": arena_calib.info()})


@app.post("/calib/local")
def set_local_calib(body: LocalCalib):
    if body.turn_scale is None and body.dist_scale is None:
        raise HTTPException(400, "provide turn_scale and/or dist_scale")
    try:
        info_d = arena_calib.set_local_calib(
            turn_scale=body.turn_scale,
            dist_scale=body.dist_scale,
            persist=True,
        )
    except ValueError as exc:
        raise HTTPException(400, str(exc))
    except OSError as exc:
        raise HTTPException(500, f"failed to persist local calibration: {exc}")
    return JSONResponse({"ok": True, "calib": info_d})


@app.get("/info")
def info():
    ip = lan_ip()
    now = time.time()
    return JSONResponse({
        "connected": bridge.connected if bridge else False,
        "paused": bridge.paused if bridge else False,
        "awake": bridge.is_awake() if bridge else False,
        "sleeping": bool(bridge and bridge.parameters.get("power-sleep") == 1.0),
        "video_power_save": bool(bridge and getattr(bridge, "_idle_power_save", False)),
        "video_idle_s": float(os.environ.get("EBO_VIDEO_IDLE_S", "30")),
        "codec": bridge.codec_name if bridge else None,
        "frames_received": bridge.frame_count if bridge else 0,
        "video_enabled": bridge.video_enabled if bridge else False,
        "video_ready": bridge.video_ready() if bridge else False,
        "video_quality": bridge.video_quality if bridge else None,
        "audio_enabled": getattr(bridge, "audio_enabled", True) if bridge else False,
        "audio": ({"codec": f"0x{bridge.audio_codec:02x}", "flags": f"0x{bridge.audio_flags:02x}",
                   "count": bridge.audio_count, "active": now - bridge.last_audio < 2.0,
                   "last_received": bridge.last_audio}
                  if bridge and bridge.audio_codec is not None else None),
        "battery": bridge.battery if bridge else -1,
        "charge": bridge.charge if bridge else -1,
        "parameters": bridge.parameters if bridge else {},
        "telemetry": bridge.telemetry if bridge else {},
        "rtsp": f"rtsp://{ip}:8554/{RTSP_PATH}",
        "rtsp_audio": f"rtsp://{ip}:8554/{RTSP_AUDIO_PATH}",
        "dockwatch": dockwatch_brief(),
        "calib": arena_calib.info(),
    })


def dockwatch_brief():
    """Short dock-watch state for /info (full state: GET /dockwatch)."""
    if dockwatch is None:
        return {"enabled": False}
    st = dockwatch.status()
    w, ev = st["watch"], st["last_event"]
    return {"enabled": True, "active": st["active"],
            "last_free_m": w.get("last_free_m") if w else None,
            "last_event": ({k: ev.get(k) for k in ("kind", "message", "free_m", "t", "still_closing_after_stop")
                            if k in ev} if ev else None)}


def with_dockwatch_notice(result):
    """Attach a pending dock-watch STOP notice (once) to an action/move result for the brother."""
    n = dockwatch.take_notice() if dockwatch is not None else None
    if n and isinstance(result, dict):
        result = {**result, "dockwatch_notice": n}
    return result


@app.get("/dockwatch")
def dockwatch_state():
    if dockwatch is None:
        return {"enabled": False, "reason": "EBO_DOCKWATCH=0 or no depth URL",
                "config": dockwatch_config()}
    return dockwatch.status()


class ParameterWrite(BaseModel):
    value: float


class VideoQualityWrite(BaseModel):
    level: str


@app.get("/parameters")
def parameters():
    return {"values": dict(bridge.parameters), "metadata": dict(bridge.parameter_meta),
            "supported": PARAMETERS}


@app.get("/parameters/discover")
def parameters_discover(timeout: float = 0.35):
    try:
        return bridge.discover_parameters(timeout=max(0.15, min(2.0, timeout)))
    except Exception as e:
        raise HTTPException(status_code=503, detail=str(e))


@app.get("/parameter/{group}/{key}")
def parameter(group: str, key: str):
    name = f"{group}-{key}"
    if name not in PARAMETERS:
        raise HTTPException(status_code=404, detail="unsupported EBO SE parameter")
    value = bridge.read_parameter(group, key)
    if value is None:
        raise HTTPException(status_code=504, detail="robot did not return the parameter")
    return {"name": name, "value": value, "metadata": bridge.parameter_meta.get(name, {})}


@app.put("/parameter/{group}/{key}")
def parameter_write(group: str, key: str, body: ParameterWrite):
    try:
        result = bridge.set_parameter(group, key, body.value)
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc
    if not result["acknowledged"]:
        raise HTTPException(status_code=504, detail={"message": "robot did not echo requested value", **result})
    return {"ok": True, "name": f"{group}-{key}", **result}


@app.get("/telemetry")
def telemetry():
    out = dict(bridge.telemetry)
    att = out.get("attitude")
    if att:   # firmware reports radians; add degrees for people and brothers
        out["attitude_deg"] = {k: round(math.degrees(att[k]), 2) for k in ("roll", "pitch", "yaw")}
    upd = getattr(bridge, "telemetry_updated", {})
    if upd:
        out["updated"] = {k: round(v, 1) for k, v in upd.items()}
    return out


@app.get("/telemetry/raw_ids")
def telemetry_raw_ids():
    """Diagnostics: which MAVLink message ids arrived over RDT, how often, and when."""
    now = time.time()
    return {str(k): {**v, "age_s": round(now - v["last"], 1)} for k, v in sorted(bridge.raw_ids.items())}


@app.get("/day-night")
def day_night():
    value = bridge.read_parameter("video", "night_vision")
    if value is None:
        raise HTTPException(status_code=504, detail="robot did not return day/night mode")
    mode = {0: "auto", 1: "day", 2: "night"}.get(int(value), "unknown")
    return {"value": value, "mode": mode, "colour_forced": int(value) == 1,
            "note": "auto is configured policy; firmware does not report the current IR-cut sensor state"}


@app.post("/video/lease")
def video_lease(body: dict):
    holder = str(body.get("holder") or "client")[:40]
    ttl_s = float(body.get("ttl_s") or 30.0)
    bridge.touch_video(holder, ttl_s)
    if not bridge.video_enabled or not bridge.video_ready():
        bridge.set_video(True)
    return {"ok": True, "holder": holder, "ttl_s": ttl_s,
            "video_enabled": bridge.video_enabled, "video_ready": bridge.video_ready()}


@app.delete("/video/lease/{holder}")
def video_lease_release(holder: str):
    bridge.release_video_lease(holder[:40])
    return {"ok": True, "holder": holder[:40]}


@app.post("/video/{state}")
def video(state: str):
    if state not in ("start", "stop"):
        raise HTTPException(status_code=400, detail="state must be start or stop")
    if state == "start":
        bridge.touch_video()
    ready = bridge.set_video(state == "start")
    if state == "start" and not ready:
        raise HTTPException(status_code=504, detail="video enabled but no publishable frame arrived before timeout")
    return {"ok": True, "video_enabled": bridge.video_enabled,
            "video_ready": bridge.video_ready(), "video_power_save": getattr(bridge, "_idle_power_save", False),
            "audio_preserved": bool(getattr(bridge, "audio_enabled", True)), "talkback_preserved": True}


@app.post("/audio/{state}")
def audio(state: str):
    if state not in ("start", "stop"):
        raise HTTPException(status_code=400, detail="state must be start or stop")
    enabled = state == "start"
    bridge.set_audio(enabled)
    return {"ok": True, "audio_enabled": bridge.audio_enabled,
            "ioctrl": hex(0x0300 if enabled else 0x0301)}


@app.get("/video/quality")
def video_quality():
    return {
        "level": bridge.video_quality,
        "updated": bridge.video_quality_updated or None,
        "ioctrl": hex(VIDEO_QUALITY_IOCTL),
        "profiles": {
            name: {"target_resolution": profile[2],
                   "target_bitrate_kbps": profile[1] or None}
            for name, profile in VIDEO_QUALITY_PROFILES.items()
        },
        "note": "level is the last bridge request; this firmware provides no quality readback",
    }


@app.put("/video/quality")
def video_quality_write(body: VideoQualityWrite):
    try:
        result = bridge.set_video_quality(body.level)
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc
    return {"ok": True, **result}


@app.post("/debug/ioctl")
def debug_ioctl(body: dict, request: Request):
    """Send one raw IOCTRL to the robot (local callers only). For probing
    undocumented commands, e.g. {"type": "0x320", "payload": "0000000002000000"}."""
    if request.client.host not in ("127.0.0.1", "::1"):
        raise HTTPException(status_code=403, detail="local only")
    io = int(str(body.get("type")), 0)
    data = bytes.fromhex(str(body.get("payload", "")))
    if not 0 < io < 0x10000 or len(data) > 256:
        raise HTTPException(status_code=400, detail="bad type or payload")
    bridge.send_ioctl(io, data)
    return {"ok": True, "type": hex(io), "bytes": len(data)}


@app.get("/video/ready")
def video_ready():
    return {"video_enabled": bridge.video_enabled, "video_ready": bridge.video_ready(),
            "frames_received": bridge.frame_count,
            "frames_published": bridge._published_frame_count}


@app.post("/photo", status_code=202)
def photo():
    # ROLA takes its UI screenshot and then asks the IPC to save the original
    # 1920x1080 frame to /DICM on the robot's SD card with this IOCTRL.
    bridge.send_ioctl(0x9901, bytes(8))
    return {"ok": True, "accepted": True, "storage": "/DICM"}


def _media_list():
    with bridge._media_lock:
        client = None
        try:
            client = bridge.open_media_client()
            return client.list_media()
        finally:
            if client:
                client.close()
            try: bridge.send_rdt(MAVLINK.file_server_close())
            except Exception: pass


@app.get("/media")
def media():
    try:
        items = _media_list()
    except (TimeoutError, OSError, MediaProtocolError) as exc:
        raise HTTPException(status_code=502, detail=str(exc)) from exc
    return {"count": len(items), "items": items}


@app.get("/media/{name}")
def media_file(name: str):
    if not name or name != Path(name).name or "/" in name or "\\" in name:
        raise HTTPException(status_code=400, detail="name must be a media basename")
    tmp_path = None
    with bridge._media_lock:
        client = None
        try:
            client = bridge.open_media_client()
            matches = [item for item in client.list_media() if item["name"] == name]
            if not matches:
                raise HTTPException(status_code=404, detail="media not found")
            if len(matches) > 1:
                raise HTTPException(status_code=409, detail="media basename is ambiguous")
            item = matches[0]
            maximum = int(os.environ.get("EBO_MEDIA_MAX_BYTES", str(512 * 1024 * 1024)))
            if item["size"] > maximum:
                raise HTTPException(status_code=413, detail="media exceeds EBO_MEDIA_MAX_BYTES")
            fd, raw_path = tempfile.mkstemp(prefix="ebo-media-", suffix=Path(name).suffix)
            os.close(fd)
            tmp_path = Path(raw_path)
            received = client.download(item["path"], tmp_path, item["size"])
            if received != item["size"]:
                raise MediaProtocolError(f"short media download ({received}/{item['size']})")
        except HTTPException:
            if tmp_path: tmp_path.unlink(missing_ok=True)
            raise
        except (TimeoutError, OSError, MediaProtocolError) as exc:
            if tmp_path: tmp_path.unlink(missing_ok=True)
            raise HTTPException(status_code=502, detail=str(exc)) from exc
        finally:
            if client:
                client.close()
            try: bridge.send_rdt(MAVLINK.file_server_close())
            except Exception: pass
    media_type = "image/jpeg" if name.lower().endswith(".jpg") else "video/x-msvideo"
    return FileResponse(tmp_path, filename=name, media_type=media_type,
                        background=BackgroundTask(tmp_path.unlink, missing_ok=True))


@app.get("/auto-return")
def auto_return():
    tasks = bridge.request_timed_tasks(3)
    full_day_dnd = any(task["enabled"] and task["weekdays"] == 0x7f and
                       task["start_hour"] == 0 and task["start_minute"] == 0 and
                       task["end_hour"] == 23 and task["end_minute"] == 59
                       for task in tasks)
    return {"auto_return": not full_day_dnd, "do_not_disturb_tasks": tasks,
            "derived": True}


class ScheduledSecurityTask(BaseModel):
    task_id: int = 0
    task_type: int
    enabled: bool = True
    weekdays: int = 0x7F
    start_hour: int
    start_minute: int
    end_hour: int
    end_minute: int
    security_type: int = 0
    security_disabled: int = 0
    security_air_mode: int = 0


@app.get("/security/tasks/{task_type}")
def security_tasks(task_type: int):
    try:
        tasks = bridge.request_timed_tasks(task_type)
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc
    return {"task_type": task_type, "tasks": tasks}


@app.put("/security/tasks")
def security_task_write(body: ScheduledSecurityTask):
    """Create/update a fixed-point (1), cruise (2), or do-not-disturb (3) schedule.

    Enabling a cruise entry authorizes later autonomous movement at its scheduled
    time.  The endpoint never starts an immediate patrol.
    """
    values = body.model_dump() if hasattr(body, "model_dump") else body.dict()
    task = TimedTask(**values)
    try:
        task.validate()
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc
    ack = bridge.set_timed_task(task)
    accepted = bool(ack and ack.get("result") == 0)
    if not accepted:
        raise HTTPException(status_code=504, detail={"message": "robot did not accept scheduled task", "ack": ack})
    return {"ok": True, "ack": ack, "warning": "enabled cruise tasks can move the robot at the scheduled time"}

class Move(BaseModel):
    ly: float = Field(default=0.0, ge=-1.0, le=1.0)
    rx: float = Field(default=0.0, ge=-1.0, le=1.0)
    duration: float = Field(default=0.4, gt=0.0, le=10.0)

@app.post("/move")
def move(m: Move, request: Request):
    refusal = dock_refusal(m.ly, m.rx, request.client.host if request.client else "-", "move")
    if refusal is not None:
        return with_dockwatch_notice(refusal)
    calib_tok = None
    if (bridge is not None and getattr(bridge, "connected", False) and not getattr(bridge, "paused", False)
            and m.ly > 0.20 and abs(m.rx) < 0.05 and m.duration >= 0.25):
        cmd_dist_m = ebo_visual_servo.calibrated_speed_mps(m.ly) * float(m.duration)
        if cmd_dist_m >= 0.03:
            calib_tok = arena_calib.start_calib(
                "forward",
                cmd_dist_m=cmd_dist_m,
                meta={"source": "ebo_bridge_move", "ly": m.ly, "duration": m.duration},
            )
    res = do_move(m.ly, m.rx, m.duration)
    if (calib_tok and isinstance(res, dict) and res.get("ok")
            and not res.get("stopped_by_guard") and not res.get("stopped_by_stall") and not res.get("stopped")):
        arena_calib.finish_calib(calib_tok)
    return with_dockwatch_notice(res)

# ---- POST /turn: turn by a MEASURED angle (closed loop with the robot's own camera) ----
# The firmware only knows a short "blip" or a full turn per pulse, so timing alone cannot hit an
# angle (tools/turncal). /turn sends one pulse at a time, measures the yaw between still frames of
# the robot camera (tools/ebo_turn_vision.py, run in a Python with numpy+OpenCV) and decides the next
# pulse from what is left. Details: app/ebo_turn.py, docs/SE_CONTROLS.md.
import ebo_turn
_REPO = Path(__file__).resolve().parent.parent
TURN_VISION_PYTHON = os.environ.get("EBO_TURN_VISION_PYTHON", "python3")
TURN_VISION_SCRIPT = os.environ.get("EBO_TURN_VISION_SCRIPT", str(_REPO / "tools" / "ebo_turn_vision.py"))
TURN_LENS = os.environ.get("EBO_TURN_LENS", str(_REPO / "config" / "ebo_se_fisheye_1920.json"))
TURN_PITCH_DEG = float(os.environ.get("EBO_TURN_PITCH_DEG", "15"))
_turn_lock = threading.Lock()
_turn_vision = None


def turn_vision():
    global _turn_vision
    if _turn_vision is None:
        url = (os.environ.get("EBO_TURN_RTSP_URL")
               or f"rtsp://{STREAM_USER}:{STREAM_PASS}@127.0.0.1:8554/{RTSP_PATH}")
        _turn_vision = ebo_turn.VisionClient(TURN_VISION_PYTHON, TURN_VISION_SCRIPT, url,
                                             TURN_LENS, TURN_PITCH_DEG)
    return _turn_vision


def _turn_pulse(rx, secs):
    refusal = dock_refusal(0.0, rx, "turn", "turn")
    if refusal is not None:
        return False, refusal, time.monotonic()
    r = do_move(0.0, rx, secs)
    return bool(r.get("ok")), r, time.monotonic()


def _turn_video_on():
    bridge.touch_video("turn", 45.0)
    if guard is not None and GUARD_VIDEO_KEEP_URL:
        try:
            guard._video_keep()     # also resets ebo-eye's idle pause timer
        except Exception:
            pass
    if not bridge.video_ready():
        bridge.set_video(True)
        # Allow ffmpeg/MediaMTX up to 2.5 s to publish the first IDR frame after Tier-1 idle wake
        t_end = time.monotonic() + 2.5
        while not bridge.video_ready() and time.monotonic() < t_end:
            time.sleep(0.1)
    return bridge.video_ready()


class Turn(BaseModel):
    deg: float = Field(ge=-360.0, le=360.0)          # + = right (clockwise seen from above)
    tol: float = Field(default=5.0, ge=1.0, le=30.0)
    max_pulses: int = Field(default=10, ge=1, le=20)


_turn_depth_tls = threading.local()


def _turn_config():
    """Load /turn config and apply cached arena-tracker auto-calibration turn_scale (clamped [0.75, 1.35])."""
    cfg = ebo_turn.load_config()
    eff_dps, calib_meta = arena_calib.effective_deg_per_s(cfg["deg_per_s"])
    cfg["deg_per_s"] = eff_dps
    cfg["_calib"] = calib_meta
    return cfg


def _turn_depth_last_meta():
    """Blank-wall metadata (view_blocked, free_ahead_m) from the most recent non-holding _turn_depth() fetch."""
    rd = getattr(_turn_depth_tls, "last_rd", None)
    if not isinstance(rd, dict):
        return None
    out = {
        "view_blocked": bool(rd.get("view_blocked") or rd.get("free_ahead_kind") == "blocked"),
        "free_ahead_m": rd.get("free_ahead_m"),
        "free_ahead_kind": rd.get("free_ahead_kind"),
    }
    if rd.get("std_luma") is not None:
        out["std_luma"] = rd.get("std_luma")
    return out


def _turn_depth():
    """Opportunistic depth-sector ranges of the current view (for /turn's parallax correction):
    [[deg (neg = left), metres (safety scale undone), kind], ...] from an already-warm /depth/live
    reading at most 1.5 s old; returns None immediately when depth is idle without waking GPU depth
    or pinning a video lease."""
    _turn_depth_tls.last_rd = None
    if dockwatch is None:
        return None
    need = time.time() - 1.5
    try:
        rd = dockwatch.fetch(hold=False)
    except Exception:
        return None
    if rd and float(rd.get("frame_t") or 0) >= need:
        _turn_depth_tls.last_rd = rd
        if rd.get("sectors"):
            ss = float(rd.get("safety_scale") or 1.0) or 1.0
            return [[float(x[0]), float(x[1]) / ss, x[2] if len(x) > 2 else "obstacle"]
                    for x in rd["sectors"] if x and x[1] is not None]
    return None


@app.post("/turn")
def turn(t: Turn, request: Request):
    client = request.client.host if request.client else "-"
    refusal = dock_refusal(0.0, 1.0 if t.deg >= 0 else -1.0, client, "turn")
    if refusal is not None:
        return with_dockwatch_notice(refusal)
    if bridge is None or bridge.paused:
        return {"ok": False, "reason": "bridge paused (connection released)"}
    if _servo_lock.locked():
        return {"ok": False, "reason": "servo_approach is running"}
    if not _turn_lock.acquire(blocking=False):
        return {"ok": False, "reason": "another turn is running"}
    calib_tok = None
    try:
        stop0 = _stop_count
        cfg = _turn_config()
        if not _turn_video_on():
            res = ebo_turn.run_timed_turn(t.deg, t.tol, _turn_pulse, cfg=cfg,
                                          log=lambda m: print(m, flush=True),
                                          stopped=lambda: _stop_count != stop0,
                                          method="camera_unavailable_timed")
            print("[turn] " + json.dumps({k: res.get(k) for k in
                  ("ok", "target_deg", "turned_deg", "error_deg", "uncertain", "blank_wall_fallback", "method", "reason")}),
                  flush=True)
            return with_dockwatch_notice(res)
        if getattr(bridge, "connected", False) and abs(float(t.deg)) >= 5.0:
            # arena-tracker heading is CCW-positive; EBO /turn +deg is CW right -> negate cmd_deg
            calib_tok = arena_calib.start_calib(
                "turn",
                cmd_deg=-float(t.deg),
                meta={"source": "ebo_bridge_turn", "target_deg": float(t.deg), "deg_per_s": cfg["deg_per_s"]},
            )
        try:
            res = ebo_turn.run_turn(t.deg, t.tol, t.max_pulses, _turn_pulse, turn_vision(),
                                    cfg, log=lambda m: print(m, flush=True),
                                    depth=_turn_depth, depth_meta=_turn_depth_last_meta,
                                    stopped=lambda: _stop_count != stop0)
        except ebo_turn.TurnError as e:
            send_motor()
            res = {"ok": False, "target_deg": t.deg, "turned_deg": None, "pulses": [],
                   "reason": f"vision: {e}"}
        if calib_tok and isinstance(res, dict) and res.get("ok") and not res.get("stalled"):
            arena_calib.finish_calib(calib_tok)
        print("[turn] " + json.dumps({k: res.get(k) for k in
              ("ok", "target_deg", "turned_deg", "error_deg", "uncertain", "blank_wall_fallback", "method", "reason")}),
              flush=True)
        return with_dockwatch_notice(res)
    finally:
        _turn_depth_tls.last_rd = None
        if bridge is not None and hasattr(bridge, "release_video_lease"):
            bridge.release_video_lease("turn")
        _turn_lock.release()


class GotoReq(BaseModel):
    u: Optional[float] = Field(default=None, ge=0.0, le=1.0, description="normalized image x (0=left, 1=right)")
    v: Optional[float] = Field(default=None, ge=0.0, le=1.0, description="normalized image y (0=top, 1=bottom)")
    bearing_deg: Optional[float] = Field(default=None, ge=-180.0, le=180.0, description="+ = right (CW)")
    range_m: Optional[float] = Field(default=None, ge=0.0, le=3.5, description="horizontal distance in metres")
    stop_m: float = Field(default=0.28, ge=0.15, le=1.0, description="stop this far short of the target")
    tol_deg: float = Field(default=7.0, ge=2.0, le=20.0)


def _fetch_depth_point(u: float, v: float, camera: str = "ebo_se"):
    base = os.environ.get("EBO_DEPTH_URL", "http://127.0.0.1:8040").rstrip("/")
    if "/depth/" in base:
        base = base.split("/depth/")[0]
    url = f"{base}/depth/point?camera={camera}&u={u:.4f}&v={v:.4f}"
    hdrs = {}
    if WEB_USER:
        hdrs["Authorization"] = "Basic " + base64.b64encode(f"{WEB_USER}:{WEB_PASS}".encode()).decode()
    req = urllib.request.Request(url, headers=hdrs)
    with urllib.request.build_opener(urllib.request.ProxyHandler({})).open(req, timeout=15) as r:
        return json.loads(r.read())


@app.post("/goto")
def goto(g: GotoReq, request: Request):
    """Point-and-go delivery: project (u, v) via local DepthPro2-B (or use bearing_deg + range_m),
    turn closed-loop to bearing, then drive guarded legs to range_m - stop_m."""
    client = request.client.host if request.client else "-"
    pt = None
    if g.u is not None and g.v is not None:
        try:
            pt = _fetch_depth_point(g.u, g.v, "ebo_se")
        except Exception as e:
            return {"ok": False, "reason": f"depth/point failed: {e}"}
        if not pt.get("ok"):
            return {"ok": False, "reason": pt.get("reason", "no depth at pixel"), "point": pt}
        if pt.get("view_blocked"):
            return {"ok": False, "reason": "view blocked", "point": pt}
        bearing = float(pt["bearing_deg"])
        rng = float(pt["range_m"])
    elif g.bearing_deg is not None and g.range_m is not None:
        bearing = float(g.bearing_deg)
        rng = float(g.range_m)
    else:
        raise HTTPException(status_code=400, detail="provide either (u, v) or (bearing_deg, range_m)")

    drive_m = max(0.0, min(2.5, rng - float(g.stop_m)))
    target_info = {"u": g.u, "v": g.v, "bearing_deg": round(bearing, 1), "range_m": round(rng, 3),
                   "stop_m": g.stop_m, "drive_m": round(drive_m, 3), "point": pt}
    stop0 = _stop_count
    turn_res = None
    if abs(bearing) > g.tol_deg:
        refusal = dock_refusal(0.0, 1.0 if bearing >= 0 else -1.0, client, "goto")
        if refusal is not None:
            return with_dockwatch_notice({**refusal, "target": target_info})
        if bridge.paused:
            return {"ok": False, "reason": "bridge paused", "target": target_info}
        if not _turn_lock.acquire(blocking=False):
            return {"ok": False, "reason": "another turn is running", "target": target_info}
        try:
            if not _turn_video_on():
                return {"ok": False, "reason": "robot video is not running", "target": target_info}
            turn_res = ebo_turn.run_turn(bearing, g.tol_deg, 10, _turn_pulse, turn_vision(),
                                         _turn_config(), log=lambda m: print(m, flush=True),
                                         depth=_turn_depth, depth_meta=_turn_depth_last_meta,
                                         stopped=lambda: _stop_count != stop0)
        finally:
            _turn_depth_tls.last_rd = None
            if bridge is not None and hasattr(bridge, "release_video_lease"):
                bridge.release_video_lease("turn")
            _turn_lock.release()
        if not turn_res.get("ok"):
            return with_dockwatch_notice({"ok": False, "phase": "turn", "reason": turn_res.get("reason"),
                                          "target": target_info, "turn": turn_res, "legs": [], "moved_m": 0.0})
    legs = []
    moved_m = 0.0
    rem = drive_m
    speed_mps = float(os.environ.get("EBO_GOTO_SPEED_MPS", "0.11"))
    while rem >= 0.04:
        if _stop_count != stop0:
            return with_dockwatch_notice({"ok": False, "phase": "drive", "reason": "stopped by /stop",
                                          "target": target_info, "turn": turn_res, "legs": legs, "moved_m": round(moved_m, 3)})
        leg_m = min(0.35, rem)
        dur = max(0.25, min(2.5, leg_m / speed_mps))
        r = do_move(0.6, 0.0, dur)
        est = float(r.get("moved_s") or 0.0) * speed_mps
        moved_m += est
        legs.append({"ask_m": round(leg_m, 3), "moved_s": r.get("moved_s"), "est_m": round(est, 3),
                     "ok": r.get("ok"), "stopped_by_guard": r.get("stopped_by_guard"), "reason": r.get("reason")})
        if not r.get("ok"):
            # Stopping because depth guard saw the target itself near stop_m is a clean guarded arrival
            return with_dockwatch_notice({"ok": bool(r.get("stopped_by_guard")), "arrived_by_guard": bool(r.get("stopped_by_guard")),
                                          "phase": "drive", "reason": r.get("reason") or "stopped",
                                          "target": target_info, "turn": turn_res, "legs": legs, "moved_m": round(moved_m, 3)})
        rem -= est
    return with_dockwatch_notice({"ok": True, "phase": "done", "reason": "arrived",
                                  "target": target_info, "turn": turn_res, "legs": legs, "moved_m": round(moved_m, 3)})


# ---- POST /servo_approach: 10-12 Hz closed-loop visual servoing & VFH-lite glide ----
import ebo_visual_servo
_servo_lock = threading.Lock()


class ServoApproachReq(BaseModel):
    mode: str = Field(default="patch", description="'patch' | 'dock' | 'bearing'")
    u: Optional[float] = Field(default=None, ge=0.0, le=1.0, description="normalized image x (0=left, 1=right)")
    v: Optional[float] = Field(default=None, ge=0.0, le=1.0, description="normalized image y (0=top, 1=bottom)")
    bbox: Optional[list[float]] = Field(default=None, description="optional [u0, v0, u1, v1] normalized box")
    color_hint: Optional[str] = Field(default=None, description="optional color hint (yellow|red|blue|green|orange|white)")
    bearing_deg: Optional[float] = Field(default=None, ge=-180.0, le=180.0, description="target bearing (+ = right) for mode='bearing'")
    dist_m: Optional[float] = Field(default=None, ge=0.05, le=3.0, description="target travel distance (m) for mode='bearing'")
    stop_m: Optional[float] = Field(default=None, ge=0.18, le=1.5, description="stop distance (default 0.30 patch/bearing, 0.45 dock)")
    max_s: float = Field(default=8.0, ge=0.5, le=15.0, description="max servo duration (s)")
    max_ly: float = Field(default=0.68, ge=0.25, le=0.85, description="max forward throttle")
    avoid_overhangs: bool = Field(default=True, description="repel from low furniture overhangs")
    center_tol_deg: float = Field(default=6.0, ge=2.0, le=20.0, description="dock/patch dead-center tolerance (deg)")
    min_conf: float = Field(default=0.42, ge=0.15, le=0.95, description="tracker fail-closed confidence threshold")
    hfov_deg: float = Field(default=92.0, ge=40.0, le=140.0, description="horizontal camera FOV (deg)")


def _servo_video_on(ttl_s: float = 25.0) -> bool:
    bridge.touch_video("servo", ttl_s)
    if guard is not None and GUARD_VIDEO_KEEP_URL:
        try:
            guard._video_keep()
        except Exception:
            pass
    if not bridge.video_ready():
        bridge.set_video(True)
        t_end = time.monotonic() + 2.5
        while not bridge.video_ready() and time.monotonic() < t_end:
            time.sleep(0.1)
    return bridge.video_ready()


def _servo_depth_live_url() -> str:
    if GUARD_URL:
        return GUARD_URL
    if DOCKWATCH_URL:
        return DOCKWATCH_URL
    base = os.environ.get("EBO_DEPTH_URL", "http://127.0.0.1:8040").rstrip("/")
    if "/depth/" in base:
        base = base.split("/depth/")[0]
    return f"{base}/depth/live"


_servo_opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def _servo_fetch_depth_live():
    url = _servo_depth_live_url()
    hdrs = {}
    if WEB_USER:
        hdrs["Authorization"] = "Basic " + base64.b64encode(f"{WEB_USER}:{WEB_PASS}".encode()).decode()
    req = urllib.request.Request(url, headers=hdrs)
    with _servo_opener.open(req, timeout=0.5) as r:
        return json.loads(r.read())


def _make_servo_grabber():
    url = (os.environ.get("EBO_TURN_RTSP_URL")
           or f"rtsp://{STREAM_USER}:{STREAM_PASS}@127.0.0.1:8554/{RTSP_PATH}")
    gr = ebo_visual_servo.RtspFrameGrabber(url)
    gr.start()
    return gr


@app.post("/servo_approach")
def servo_approach(req: ServoApproachReq, request: Request):
    """10-12 Hz closed-loop visual servoing glide ('patch' | 'dock' | 'bearing') with VFH-lite
    obstacle/overhang repulsion, DepthGuard, progressive stop, and arc-weighted ΔI stall guard."""
    mode = str(req.mode).strip().lower()
    if mode not in ("patch", "dock", "bearing"):
        raise HTTPException(status_code=400, detail="mode must be 'patch', 'dock', or 'bearing'")
    if mode == "patch" and (req.u is None or req.v is None) and not (req.bbox and len(req.bbox) == 4):
        raise HTTPException(status_code=400, detail="mode='patch' requires (u, v) or 4-element bbox")
    if mode == "bearing" and (req.bearing_deg is None or req.dist_m is None):
        raise HTTPException(status_code=400, detail="mode='bearing' requires bearing_deg and dist_m")

    client = request.client.host if request.client else "-"
    if bridge is None or bridge.paused:
        return {"ok": False, "arrived": False, "mode": mode, "reason": "bridge paused (connection released)"}
    refusal = dock_refusal(0.5, 0.2, client, "servo_approach")
    if refusal is not None:
        return with_dockwatch_notice({**refusal, "arrived": False, "mode": mode})
    if not _servo_lock.acquire(blocking=False):
        return {"ok": False, "arrived": False, "mode": mode, "reason": "another servo_approach is running"}
    if not _turn_lock.acquire(blocking=False):
        _servo_lock.release()
        return {"ok": False, "arrived": False, "mode": mode, "reason": "a turn is currently running"}

    grabber = None
    stop0 = _stop_count
    mid = None
    try:
        if guard is not None:
            with guard.lock:
                guard.move_id += 1
                mid = guard.move_id
                guard.trip = None
                guard.active_ly = min(0.36, req.max_ly)

        def _guarded_send_motor(ly=0.0, rx=0.0, lx=0.0, ry=0.0, buttons=0):
            if guard is not None:
                with guard.lock:
                    if ly > 0.0 and guard.trip is not None and guard.trip.get("move_id") == mid:
                        return
                    send_motor(ly=ly, rx=rx, lx=lx, ry=ry, buttons=buttons)
            else:
                send_motor(ly=ly, rx=rx, lx=lx, ry=ry, buttons=buttons)

        def _guard_arm(ly_val, hold_s):
            if guard is None:
                return
            with guard.lock:
                guard.active_ly = ly_val
                if ly_val is not None and ly_val > 0.0 and hold_s > 0.0:
                    guard.forward_until = time.monotonic() + float(hold_s)
                else:
                    guard.forward_until = 0.0

        def _guard_trip():
            if guard is None:
                return None
            with guard.lock:
                tr = guard.trip
                return tr if (tr is not None and tr.get("move_id") == mid) else None

        frame_src = None
        if mode in ("patch", "dock"):
            if not _servo_video_on(req.max_s + 15.0):
                return with_dockwatch_notice({
                    "ok": False, "arrived": False, "mode": mode, "reason": "robot video is not running",
                })
            grabber = _make_servo_grabber()
            frame_src = grabber.latest

        ctrl = ebo_visual_servo.VisualServoController(
            send_motor_fn=_guarded_send_motor,
            depth_live_fn=_servo_fetch_depth_live,
            depth_point_fn=(lambda u_val, v_val: _fetch_depth_point(u_val, v_val, "ebo_se")) if mode != "bearing" else None,
            frame_source=frame_src,
            acquire_video_fn=_servo_video_on,
            release_video_fn=lambda: bridge.release_video_lease("servo"),
            dock_refusal_fn=lambda ly_val, rx_val: dock_refusal(ly_val, rx_val, client, "servo_approach"),
            wait_depth_ready_fn=(lambda: guard.wait_ready(GUARD_START_WAIT_S)) if guard is not None else None,
            warmup_fn=warmup_if_idle,
            battery_sample_fn=_live_battery_sample if STALL_GUARD_ENABLED else None,
            progressive_stop_fn=progressive_stop_free_m,
            stall_threshold_fn=stall_delta_threshold_a,
            base_stop_free_fn=(lambda: guard.stop_free_m(0.0)) if guard is not None else (lambda: STOP_FREE_DEFAULT),
            guard_trip_fn=_guard_trip if guard is not None else None,
            guard_arm_fn=_guard_arm if guard is not None else None,
            is_stopped_fn=lambda: _stop_count != stop0,
            path_note_fn=path_since_dock_note,
            motor_frame_s=MOTOR_FRAME_S,
            stale_s=max(GUARD_STALE_S, 0.65),
            stall_warmup_s=STALL_WARMUP_S,
            stall_min_ly=STALL_MIN_LY,
            log_fn=lambda m: print(m, flush=True),
        )
        res = ctrl.run(
            mode=mode,
            u=req.u,
            v=req.v,
            bbox=req.bbox,
            color_hint=req.color_hint,
            bearing_deg=req.bearing_deg,
            dist_m=req.dist_m,
            stop_m=req.stop_m,
            max_s=req.max_s,
            max_ly=req.max_ly,
            avoid_overhangs=req.avoid_overhangs,
            center_tol_deg=req.center_tol_deg,
            min_conf=req.min_conf,
            hfov_deg=req.hfov_deg,
        )
        print("[servo] " + json.dumps({k: res.get(k) for k in
              ("ok", "arrived", "mode", "reason", "elapsed_s", "ticks", "end_dist_m", "final_err_deg", "mean_hz")}),
              flush=True)
        return with_dockwatch_notice(res)
    finally:
        if grabber is not None:
            try:
                grabber.close()
            except Exception:
                pass
        if guard is not None:
            with guard.lock:
                guard.active_ly = None
                if mid is None or guard.move_id == mid:
                    guard.forward_until = 0.0
        try:
            send_motor()
        except Exception:
            pass
        try:
            bridge.release_video_lease("servo")
        except Exception:
            pass
        _turn_lock.release()
        _servo_lock.release()


# Analog joystick: the panel POSTs the current vector at ~15 Hz while dragging. Each call
# sends ONE motor frame (no trailing stop) so motion is continuous; a server-side watchdog
# stops the robot if updates stop arriving (release, navigation away, network drop).
_last_drive = 0.0
_stop_count = 0   # POST /stop calls (a /drive that waited for depth does not move after one)

@app.post("/drive")
def drive(m: Move, request: Request):
    global _last_drive
    refusal = dock_refusal(m.ly, m.rx, request.client.host if request.client else "-", "drive")
    if refusal is not None:
        return refusal
    if guard is not None and m.ly > 0:
        # forward: only on a fresh good depth verdict; the guard thread stops it mid-way
        guard.active_ly = m.ly
        t_call = time.monotonic()
        guard.want(1.0)
        v = guard.fresh_verdict(t_call - 0.15)
        if v is None or (not v[0] and v[1].get("no_fresh_reading")):
            # guard idle or no fresh reading (video paused): one call waits (waking the stream
            # if needed), the others are refused at once; nothing moves after a /stop meanwhile
            if not guard.drive_wait.acquire(blocking=False):
                send_motor()
                return _guard_result({"reason": "waiting for depth (waking the stream)",
                                      "stop_free_m": guard.stop_free_m()}, "drive")
            try:
                stops = _stop_count
                v = guard.wait_ready(GUARD_DRIVE_WAIT_S)
            finally:
                guard.drive_wait.release()
            if _stop_count != stops:
                return _guard_result({**v[1], "reason": "stopped while waiting for depth"}, "drive")
            t_call = time.monotonic()
        if v is not None and v[0] and link_idle():
            # warm the idle link only once the guard said yes (a refusal never warms up)
            if not _warm_lock.acquire(blocking=False):
                return {"ok": True, "warming": True}
            try:
                warmup_if_idle()
            finally:
                _warm_lock.release()
            t_call = time.monotonic()
        with guard.lock:
            if v is None or v[0]:   # re-check atomically with the motor frame
                v = guard.fresh_verdict(t_call - 0.15)
            if v is None or not v[0]:
                send_motor()
                _last_drive = 0.0
                info = v[1] if v else {"reason": "waiting for depth", "stop_free_m": guard.stop_free_m()}
                return _guard_result(info, "drive")
            guard.forward_until = time.monotonic() + 0.4
            send_motor(ly=m.ly, rx=m.rx)
        _last_drive = time.monotonic()
        return {"ok": True}
    if (m.ly != 0 or m.rx != 0) and link_idle():
        if not _warm_lock.acquire(blocking=False):
            return {"ok": True, "warming": True}   # another call is warming the link up
        try:
            warmup_if_idle()
        finally:
            _warm_lock.release()
    send_motor(ly=m.ly, rx=m.rx)
    _last_drive = time.monotonic()
    return {"ok": True}

def _drive_watchdog():
    """F54 #24: monotonic 20 ms deadman repeating zero frames so a dropped packet never leaves EBO rolling."""
    global _last_drive
    while True:
        time.sleep(0.02)
        if _last_drive and (time.monotonic() - _last_drive) > 0.35:
            _last_drive = 0.0
            if guard is not None:
                guard.active_ly = None
            try:
                with cmdlog.origin("watchdog"):
                    for _ in range(4):
                        send_motor()   # repeated deadman stop
                        time.sleep(0.02)
            except Exception: pass

@app.post("/stop")
def stop():
    global _last_drive, _stop_count
    _last_drive = 0.0
    _stop_count += 1
    if dockwatch is not None:
        dockwatch.cancel()
    for _ in range(3): send_motor(); time.sleep(0.02)
    return {"ok": True}

BASIC_ACTIONS = ("dock", "undock", "autoreturn_off", "autoreturn_on")


def action_catalog():
    """Every name POST /action/{name} accepts; tricks (firmware motion routines) carry moves=True."""
    out = [{"name": n, "moves": False} for n in BASIC_ACTIONS + tuple(PARAM_TOGGLES)]
    out += [{"name": n, "moves": True, "trick": True, "command": c}
            for n, c in SPECIAL_MOTION_COMMANDS.items()]
    return out


@app.get("/actions")
def actions():
    return {"actions": action_catalog()}


def trick_refusal(force: bool):
    """Why a trick must not start now (None = allowed). Tricks are firmware routines that run on
    their own once sent (the bridge cannot meter or reliably stop them), so they are gated at the
    start: refused while the robot is charging/docked or its charge state is unknown, and - when the
    depth guard is on - unless one fresh depth reading shows room ahead. force=True skips both."""
    if force:
        return None
    charge = bridge.charge if bridge else -1
    if charge != 0:
        return {"reason": "robot is charging/docked" if charge == 1 else f"charge state not unplugged ({charge})",
                "charge": charge}
    if guard is not None:
        ok, info = guard.wait_ready(GUARD_START_WAIT_S)
        if not ok:
            return {**{k: v for k, v in info.items() if k != "reason"},
                    "reason": f"depth guard: {info.get('reason')}"}
    return None


def do_trick(name: str, force: bool = False, client: str = "-"):
    """Gate, log and send one trick. Every call is logged ([trick] SENT / REFUSED / FAILED)."""
    base = {"action": name, "command": SPECIAL_MOTION_COMMANDS[name], "force": force,
            "charge": bridge.charge if bridge else -1, "battery": bridge.battery if bridge else -1,
            "client": client}
    refusal = trick_refusal(force)
    if refusal is not None:
        print(f"[trick] REFUSED {json.dumps({**base, **refusal})}", flush=True)
        return {"ok": False, "refused": True, "action": name, **refusal}
    try:
        do_action(name)
    except Exception as exc:
        print(f"[trick] FAILED {json.dumps({**base, 'error': type(exc).__name__})}", flush=True)
        return {"ok": False, "action": name, "err": type(exc).__name__}
    print(f"[trick] SENT {json.dumps(base)}", flush=True)
    return {"ok": True, "action": name, "trick": True, "force": force}


@app.post("/action/{name}")
def action(name: str, request: Request, force: int = 0, final_approach: Optional[int] = None,
           payload: Optional[dict] = Body(default=None)):
    client = request.client.host if request.client else "-"
    if final_approach is None and isinstance(payload, dict) and "final_approach" in payload:
        final_approach = 1 if payload.get("final_approach") else 0
    if name in SPECIAL_MOTION_COMMANDS:
        return with_dockwatch_notice(do_trick(name, bool(force), client))
    if name == "undock":
        return with_dockwatch_notice(do_undock(client))
    if name == "dock":
        notice = dockwatch.take_notice() if dockwatch is not None else None   # an older STOP
        ok = do_action("dock", final_approach=None if final_approach is None else bool(final_approach))
        if not ok and _last_dock_refused is not None:
            out = {"ok": False, "refused": True, "action": "dock",
                   "reason": _last_dock_refused["reason"],
                   "dockwatch": {"watching": False}}
            if _last_dock_final is not None:
                out["final_approach"] = _last_dock_final
            if _last_dock_prewake is not None:
                out["prewake"] = _last_dock_prewake
            if notice:
                out["dockwatch_notice"] = notice
            return out
        out = {"ok": True, "action": "dock"}
        if _last_dock_final is not None:
            out["final_approach"] = _last_dock_final
        if dockwatch is not None:
            w = dockwatch.status()["watch"] or {}
            out["dockwatch"] = {"watching": True, "watch_id": w.get("watch_id"),
                                "stop_m": w.get("stop_m", DOCKWATCH_STOP_M),
                                "timeout_s": w.get("timeout_s", DOCKWATCH_TIMEOUT_S)}
            if w.get("pre_dock_blocked"):
                out["dockwatch"]["pre_dock_blocked"] = True
        else:
            out["dockwatch"] = {"watching": False}
        if _last_dock_prewake is not None:
            out["prewake"] = _last_dock_prewake
        if notice:
            out["dockwatch_notice"] = notice
        return out
    return with_dockwatch_notice({"ok": True, "action": name} if do_action(name) else {"ok": False, "err": "unknown"})

@app.post("/connection/{state}")
def connection(state: str):
    # state = "stop" (release the robot for the Enabot app) or "start" (reconnect)
    if state == "stop":
        bridge.pause_bridge()
    elif state == "start":
        bridge.resume_bridge()
    else:
        return {"ok": False, "err": "unknown"}
    return {"ok": True, "paused": bridge.paused}


@app.websocket("/ws/talk")
async def talk(websocket: WebSocket):
    if not _valid_basic_auth(websocket.headers.get("authorization")):
        await websocket.close(code=4401, reason="Unauthorized")
        return
    if not _talk_owner.acquire(blocking=False):
        await websocket.close(code=4409, reason="Talkback already in use")
        return

    started = False
    try:
        await websocket.accept()
        if not bridge or bridge.paused:
            await websocket.send_json({"type": "error", "error": "bridge unavailable"})
            await websocket.close(code=1013)
            return
        try:
            await run_in_threadpool(bridge.speaker_start, 12.0)
            started = True
        except Exception as exc:
            print("[supervisor] talkback start failed:", type(exc).__name__, flush=True)
            await websocket.send_json({"type": "error", "error": "speaker start failed"})
            await websocket.close(code=1011)
            return

        await websocket.send_json({"type": "ready", "format": "pcm_s16le", "rate": 8000,
                                   "channels": 1, "max_bytes": 1280})

        async def _speaker_watch():   # robot session lost -> close, ebo-eye reopens the speaker
            while True:
                await asyncio.sleep(1.0)
                if bridge is None or bridge._speaker_lost.is_set():
                    print("[supervisor] talkback: speaker lost, closing talk session", flush=True)
                    await websocket.close(code=1011, reason="speaker lost")
                    return
        watch = asyncio.create_task(_speaker_watch())
        # At 8 kHz mono PCM16 the natural rate is 16 kB/s. Allow a 200 ms burst,
        # then reject clients that continuously outrun real time.
        budget = 3200.0
        last = time.monotonic()
        while True:
            pcm = await websocket.receive_bytes()
            now = time.monotonic()
            budget = min(3200.0, budget + (now - last) * 16000.0)
            last = now
            if not pcm or len(pcm) > 1280 or len(pcm) % 2 or len(pcm) > budget:
                await websocket.close(code=1008, reason="Invalid PCM stream")
                return
            budget -= len(pcm)
            await run_in_threadpool(bridge.speaker_send_pcm, pcm)
    except (WebSocketDisconnect, RuntimeError):
        pass
    finally:
        if "watch" in locals():
            watch.cancel()
        if started and bridge:
            try: await run_in_threadpool(bridge.speaker_stop)
            except Exception: pass
        _talk_owner.release()


if __name__ == "__main__":
    bridge = Bridge()
    threading.Thread(target=_drive_watchdog, name="drive-watchdog", daemon=True).start()
    if GUARD_URL:
        guard = DepthGuard(GUARD_URL, GUARD_CONFIG, WEB_USER, WEB_PASS)
        print(f"[guard] forward-move depth guard on (config {GUARD_CONFIG or '-'}, "
              f"stop_free_m {guard.stop_free_m():.2f})", flush=True)
    if DOCKWATCH_ON and (DOCKWATCH_URL or GUARD_URL):
        dockwatch = DockWatch(DOCKWATCH_URL or GUARD_URL, WEB_USER, WEB_PASS)
        print(f"[dockwatch] on ({DOCKWATCH_URL or GUARD_URL}) {json.dumps(dockwatch_config())}", flush=True)
    else:
        print("[dockwatch] off" + ("" if DOCKWATCH_ON else " (EBO_DOCKWATCH=0)"), flush=True)
    mqtt_host = os.environ.get("EBO_MQTT_HOST")
    if mqtt_host:
        try:
            from ebo_mqtt import EBOMqtt
            di = dict(DEVICE_INFO); di["ip_pi"] = lan_ip()
            EBOMqtt(bridge, do_action, do_move, di, mqtt_host,
                    int(os.environ.get("EBO_MQTT_PORT", "1883")),
                    os.environ.get("EBO_MQTT_USER") or None, os.environ.get("EBO_MQTT_PASS") or None)
            print(f"[supervisor] MQTT -> {mqtt_host}", flush=True)
        except Exception as e:
            print("[supervisor] MQTT error:", e, flush=True)
    # Keep power_save_saved.json on disk across systemd restarts so _restore_leftover_power_save()
    # reliably restores IR/eyes on the next fresh connect (child QEMU may already be stopping on SIGTERM).
    uvicorn.run(app, host=BIND_HOST, port=PORT, log_level="warning")
