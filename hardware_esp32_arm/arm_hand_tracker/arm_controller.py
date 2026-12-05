#!/usr/bin/env python3
"""
Robotic Arm Vision & Telemetry Suite · Industrial Grade Control System
======================================================================
Calibrated 4-DOF + 1-Gripper Robotic Arm Controller with Real Forward/Inverse
Kinematics, Digital Twin, ESP32 Serial Communication, and MediaPipe Tracking.
Synchronized with test_FK_ui.py and physical hardware parameters.
"""

# ── Environment & Core Setup (MUST precede cv2, mediapipe, TFLite) ───────────
import os
import sys

# Add parent directory to path to import kinematics.py
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

os.environ["MEDIAPIPE_DISABLE_GPU"] = "1"
os.environ["TF_CPP_MIN_LOG_LEVEL"]  = "3"
os.environ["GLOG_minloglevel"]      = "2"
os.environ["OPENCV_LOG_LEVEL"]      = "SILENT"

import tkinter as tk
from tkinter import ttk, messagebox
import threading
import time
import math
import queue
import urllib.request

import cv2
cv2.setNumThreads(1)  # Must be 1 before MediaPipe import to eliminate threading segfaults

import mediapipe as mp
from mediapipe.tasks import python as mp_tasks
from mediapipe.tasks.python import vision as mp_vision
from mediapipe.tasks.python.vision.core.vision_task_running_mode import VisionTaskRunningMode

import serial
import serial.tools.list_ports
from PIL import Image, ImageTk
import numpy as np

# Import exact validated kinematics equations
import kinematics


# ══════════════════════════════════════════════════════════════════════════════
#  ROBOTIC SYSTEM KINEMATICS & PHYSICAL LIMITS (SYNCHRONIZED WITH test_FK_ui.py)
# ══════════════════════════════════════════════════════════════════════════════
SERVO_LIMITS = {
    "base":     {"min": int(kinematics.SERVO_LIMITS["s0"]["min"]), "max": int(kinematics.SERVO_LIMITS["s0"]["max"]), "name": "Base Yaw",       "id": "J1"},
    "shoulder": {"min": int(kinematics.SERVO_LIMITS["s1"]["min"]), "max": int(kinematics.SERVO_LIMITS["s1"]["max"]), "name": "Shoulder Pitch",  "id": "J2"},
    "elbow":    {"min": int(kinematics.SERVO_LIMITS["s2"]["min"]), "max": int(kinematics.SERVO_LIMITS["s2"]["max"]), "name": "Elbow Pitch",     "id": "J3"},
    "wrist":    {"min": int(kinematics.SERVO_LIMITS["s3"]["min"]), "max": int(kinematics.SERVO_LIMITS["s3"]["max"]), "name": "Wrist Pitch",     "id": "J4"},
    "gripper":  {"min": int(kinematics.SERVO_LIMITS["gripper"]["min"]), "max": int(kinematics.SERVO_LIMITS["gripper"]["max"]), "name": "End Effector", "id": "EE"},
}

POSES = {
    "HOME":   [kinematics.POSES["HOME"]["s0"],  kinematics.POSES["HOME"]["s1"],  kinematics.POSES["HOME"]["s2"],  kinematics.POSES["HOME"]["s3"],  kinematics.POSES["HOME"]["gripper"]],
    "STAND":  [kinematics.POSES["STAND"]["s0"], kinematics.POSES["STAND"]["s1"], kinematics.POSES["STAND"]["s2"], kinematics.POSES["STAND"]["s3"], kinematics.POSES["STAND"]["gripper"]],
    "SIT":    [kinematics.POSES["SIT"]["s0"],   kinematics.POSES["SIT"]["s1"],   kinematics.POSES["SIT"]["s2"],   kinematics.POSES["SIT"]["s3"],   kinematics.POSES["SIT"]["gripper"]],
}

JOINT_ORDER = ["base", "shoulder", "elbow", "wrist", "gripper"]


# ══════════════════════════════════════════════════════════════════════════════
#  PRECISION INDUSTRIAL DESIGN SYSTEM (SLATE & ELECTRIC SKY)
# ══════════════════════════════════════════════════════════════════════════════
THEME = {
    # Elevation Surfaces
    "bg_root":       "#0A0E17",   # Deepest obsidian base
    "bg_card":       "#111726",   # Elevated card surface
    "bg_header":     "#151E31",   # Header and navbar surface
    "bg_input":      "#192338",   # Input well and slider trough
    "bg_hover":      "#22304C",   # Interactive hover state
    "bg_active":     "#2C3E63",   # Selected / Active element

    # Precise Borders
    "border_subtle": "#1E2A42",   # Subtle 1px structural border
    "border_card":   "#253452",   # Card outline
    "border_focus":  "#38BDF8",   # Active focus ring

    # Telemetry & Status Accents
    "primary":       "#38BDF8",   # Electric Sky Blue
    "primary_dim":   "#0284C7",   # Deeper sky blue
    "emerald":       "#10B981",   # Active / Nominal / Online
    "emerald_dim":   "#065F46",   # Emerald pill bg
    "amber":         "#F59E0B",   # Caution / Approaching Limit / Collision
    "amber_dim":     "#78350F",   # Amber pill bg
    "rose":          "#EF4444",   # Emergency / Critical / Offline
    "rose_dim":      "#7F1D1D",   # Rose pill bg
    "indigo":        "#818CF8",   # Secondary video feed / ESP-CAM
    "indigo_dim":    "#3730A3",

    # Text & Typography Weights
    "text_bright":   "#F8FAFC",   # Primary data & headings
    "text_regular":  "#CBD5E1",   # Body labels
    "text_muted":    "#64748B",   # Units, timestamps, borders
    "text_dim":      "#334155",   # Grid lines and inactive tracks

    # Dial & Gauge Colors
    "gauge_track":   "#192338",
    "gauge_needle":  "#38BDF8",
    "gauge_center":  "#0A0E17",
}

FONT_UI   = "Ubuntu"
FONT_MONO = "Ubuntu Mono"


# ══════════════════════════════════════════════════════════════════════════════
#  SERIAL COMMUNICATION MANAGER
# ══════════════════════════════════════════════════════════════════════════════
class SerialManager:
    """High-performance thread-safe serial manager with target coalescing,
    adaptive pacing matched to ESP32 physical servo speed (15ms/deg),
    and zero buffer backlog."""

    JOINT_ALIASES = {
        "base": "b", "b": "b",
        "shoulder": "s", "s": "s",
        "elbow": "e", "e": "e",
        "wrist": "w", "w": "w",
        "gripper": "g", "g": "g",
    }
    CANONICAL_JOINTS = {
        "b": "base", "base": "base",
        "s": "shoulder", "shoulder": "shoulder",
        "e": "elbow", "elbow": "elbow",
        "w": "wrist", "wrist": "wrist",
        "g": "gripper", "gripper": "gripper",
    }

    def __init__(self):
        self.ser = None
        self.connected = False
        self._lock = threading.Lock()
        self._target_lock = threading.Lock()
        self._pending_joints = {}
        self._cmd_q = queue.Queue(maxsize=10)
        self._current_angles = {
            "base": 90,
            "shoulder": 0,
            "elbow": 155,
            "wrist": 140,
            "gripper": 65,
        }
        self._running = False
        self.tx_count = 0

    def connect(self, port, baud=115200):
        try:
            with self._lock:
                if self.ser and self.ser.is_open:
                    self.ser.close()
                self.ser = serial.Serial(port, baud, timeout=0.05)
                self.connected = True
                self.tx_count = 0
            with self._target_lock:
                self._pending_joints.clear()
                while not self._cmd_q.empty():
                    try:
                        self._cmd_q.get_nowait()
                    except queue.Empty:
                        break
                # Default arm pose on ESP32 boot is POSE_HOME
                self._current_angles = {
                    "base": 90,
                    "shoulder": 0,
                    "elbow": 155,
                    "wrist": 140,
                    "gripper": 65,
                }
            self._running = True
            threading.Thread(target=self._loop, daemon=True).start()
            return True
        except Exception as e:
            self.connected = False
            return str(e)

    def disconnect(self):
        self._running = False
        self.connected = False
        with self._lock:
            if self.ser and self.ser.is_open:
                try:
                    self.ser.close()
                except Exception:
                    pass

    def set_joint_target(self, joint, angle):
        """Coalesce joint target: immediately updates desired angle for joint,
        dropping any unsent intermediate angles so the physical arm never lags."""
        if not self.connected:
            return
        canon = self.CANONICAL_JOINTS.get(joint.lower())
        if canon:
            with self._target_lock:
                self._pending_joints[canon] = int(round(angle))

    def send(self, cmd):
        if not self.connected:
            return
        cmd = str(cmd).strip()
        parts = cmd.split()
        # If it's a joint command like "base 90" or "b 90", route to target coalescer
        if len(parts) == 2 and parts[0].lower() in self.CANONICAL_JOINTS:
            try:
                self.set_joint_target(parts[0], float(parts[1]))
                return
            except ValueError:
                pass

        # Otherwise it's a high-priority discrete command (e.g. "home", "stand", "sit", "stop")
        try:
            self._cmd_q.put_nowait(cmd)
            self.tx_count += 1
        except queue.Full:
            pass

    def sync_pose(self, pose_name_or_angles):
        """Sync internal angle tracking when a full pose is dispatched."""
        with self._target_lock:
            self._pending_joints.clear()
            if isinstance(pose_name_or_angles, str):
                p_upper = pose_name_or_angles.upper()
                if p_upper in POSES:
                    for i, j in enumerate(JOINT_ORDER):
                        self._current_angles[j] = POSES[p_upper][i]
            elif isinstance(pose_name_or_angles, (list, tuple)):
                for i, j in enumerate(JOINT_ORDER):
                    if i < len(pose_name_or_angles):
                        self._current_angles[j] = int(round(pose_name_or_angles[i]))

    def _loop(self):
        while self._running:
            # 1. Drain incoming bytes from ESP32 so OS buffer never bloats
            try:
                with self._lock:
                    if self.ser and self.ser.is_open and self.ser.in_waiting:
                        self.ser.read(self.ser.in_waiting)
            except Exception:
                pass

            # 2. Check for immediate discrete commands (home, stand, sit, stop, etc.)
            try:
                cmd = self._cmd_q.get_nowait()
                with self._lock:
                    if self.ser and self.ser.is_open:
                        self.ser.write((cmd + "\n").encode())
                        self.ser.flush()
                cmd_lower = cmd.lower()
                if cmd_lower in ["home", "stand", "sit"]:
                    self.sync_pose(cmd_lower)
                    time.sleep(0.4)  # Give ESP32 parallel moveTo time to complete
                continue
            except queue.Empty:
                pass

            # 3. Check for coalesced joint target
            target_to_send = None
            with self._target_lock:
                if self._pending_joints:
                    best_joint = None
                    max_diff = 0
                    for j, tgt in list(self._pending_joints.items()):
                        cur = self._current_angles.get(j, tgt)
                        diff = abs(tgt - cur)
                        if diff >= 2:  # Ignore micro-jitter below 2 degrees
                            if diff > max_diff:
                                max_diff = diff
                                best_joint = j
                        else:
                            del self._pending_joints[j]

                    if best_joint is not None:
                        tgt_angle = self._pending_joints[best_joint]
                        del self._pending_joints[best_joint]
                        target_to_send = (best_joint, tgt_angle, max_diff)

            if target_to_send:
                j_name, tgt_angle, diff = target_to_send
                alias = self.JOINT_ALIASES.get(j_name, j_name)
                wire_cmd = f"{alias} {tgt_angle}\n"
                with self._lock:
                    if self.ser and self.ser.is_open:
                        try:
                            self.ser.write(wire_cmd.encode())
                            self.ser.flush()
                            self.tx_count += 1
                            self._current_angles[j_name] = tgt_angle
                        except Exception:
                            self.connected = False
                            break

                # Fast serial dispatch (15ms pacing between joint writes)
                time.sleep(0.015)
            else:
                time.sleep(0.015)

    @staticmethod
    def list_ports():
        all_p = serial.tools.list_ports.comports()
        usb = [p.device for p in all_p
               if "USB" in (p.description or "") or "ttyUSB" in p.device or "ttyACM" in p.device]
        return usb or [p.device for p in all_p if "n/a" not in (p.description or "").lower()]


# ══════════════════════════════════════════════════════════════════════════════
#  COMPUTER VISION: MEDIAPIPE TASKS HAND TRACKER
# ══════════════════════════════════════════════════════════════════════════════
_MODEL_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hand_landmarker.task")
_MODEL_URL  = ("https://storage.googleapis.com/mediapipe-models/"
               "hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task")

_HAND_CONNECTIONS = [
    (0,1),(1,2),(2,3),(3,4),        # Thumb
    (0,5),(5,6),(6,7),(7,8),        # Index
    (0,9),(9,10),(10,11),(11,12),   # Middle
    (0,13),(13,14),(14,15),(15,16), # Ring
    (0,17),(17,18),(18,19),(19,20), # Pinky
    (5,9),(9,13),(13,17),           # Palm arch
]

class HandTracker:
    def __init__(self):
        if not os.path.exists(_MODEL_PATH):
            urllib.request.urlretrieve(_MODEL_URL, _MODEL_PATH)
        base_opts = mp_tasks.BaseOptions(model_asset_path=_MODEL_PATH)
        opts = mp_vision.HandLandmarkerOptions(
            base_options=base_opts,
            running_mode=VisionTaskRunningMode.VIDEO,
            num_hands=1,
            min_hand_detection_confidence=0.65,
            min_hand_presence_confidence=0.55,
            min_tracking_confidence=0.55,
        )
        self._lm = mp_vision.HandLandmarker.create_from_options(opts)
        self._ts = 0

    def process(self, frame_rgb):
        self._ts += 33
        return self._lm.detect_for_video(
            mp.Image(image_format=mp.ImageFormat.SRGB, data=frame_rgb), self._ts)

    def has_hand(self, r):
        return r is not None and len(r.hand_landmarks) > 0

    def draw_skeleton(self, img, r):
        """Render high-contrast skeletal telemetry overlay."""
        if not self.has_hand(r):
            return img
        h, w = img.shape[:2]
        lm = r.hand_landmarks[0]

        # Draw smooth joint bones
        for a, b in _HAND_CONNECTIONS:
            pt1 = (int(lm[a].x * w), int(lm[a].y * h))
            pt2 = (int(lm[b].x * w), int(lm[b].y * h))
            cv2.line(img, pt1, pt2, (56, 189, 248), 2, cv2.LINE_AA)

        # Draw precision nodes
        for i, pt in enumerate(lm):
            cx = int(pt.x * w)
            cy = int(pt.y * h)
            if i in (4, 8, 12, 16, 20):
                cv2.circle(img, (cx, cy), 5, (16, 185, 129), -1, cv2.LINE_AA)
                cv2.circle(img, (cx, cy), 7, (248, 250, 252), 1, cv2.LINE_AA)
            else:
                cv2.circle(img, (cx, cy), 3, (248, 250, 252), -1, cv2.LINE_AA)
                cv2.circle(img, (cx, cy), 4, (56, 189, 248), 1, cv2.LINE_AA)

        # Bounding box
        xs = [int(p.x * w) for p in lm]
        ys = [int(p.y * h) for p in lm]
        pad = 14
        x_min, x_max = max(0, min(xs) - pad), min(w, max(xs) + pad)
        y_min, y_max = max(0, min(ys) - pad), min(h, max(ys) + pad)
        cv2.rectangle(img, (x_min, y_min), (x_max, y_max), (56, 189, 248), 1, cv2.LINE_AA)

        return img

    def get_angles(self, r, fw, fh):
        """
        Calibrated hand gesture mapping strictly bounded by physical limits:
        - Base: 20° (left) to 180° (right), center at 90°
        - Shoulder: 0° (up) to 120° (down)
        - Elbow: 0° (up) to 155° (down)
        - Wrist: 0° (up) to 160° (down)
        - Gripper: 0° (open) to 65° (close)
        """
        if not self.has_hand(r):
            return None
        lm = r.hand_landmarks[0]
        wrist, thmb, idx_t = lm[0], lm[4], lm[8]
        idx_p, pnk = lm[5], lm[17]

        # 1. Base yaw: wrist horizontal movement [0.15, 0.85] -> [180, 20]
        lim_b = SERVO_LIMITS["base"]
        base = int(np.clip(np.interp(wrist.x, [0.15, 0.85], [lim_b["max"], lim_b["min"]]), lim_b["min"], lim_b["max"]))

        # 2. Shoulder pitch: wrist vertical height [0.15, 0.85] -> [0, 120]
        lim_s = SERVO_LIMITS["shoulder"]
        shoulder = int(np.clip(np.interp(wrist.y, [0.15, 0.85], [lim_s["min"], lim_s["max"]]), lim_s["min"], lim_s["max"]))

        # 3. Elbow pitch: forearm incline relative to wrist [-0.25, 0.25] -> [0, 155]
        lim_e = SERVO_LIMITS["elbow"]
        elbow = int(np.clip(np.interp(idx_p.y - wrist.y, [-0.25, 0.25], [lim_e["min"], lim_e["max"]]), lim_e["min"], lim_e["max"]))

        # 4. Wrist pitch: palm roll angle [-0.15, 0.15] -> [0, 160]
        lim_w = SERVO_LIMITS["wrist"]
        wrist_a = int(np.clip(np.interp(pnk.y - idx_p.y, [-0.15, 0.15], [lim_w["min"], lim_w["max"]]), lim_w["min"], lim_w["max"]))

        # 5. Gripper pinch distance: thumb tip to index tip [18px, 0.22*w] -> [65, 0]
        lim_g = SERVO_LIMITS["gripper"]
        pinch_dist = math.sqrt(((thmb.x - idx_t.x) * fw)**2 + ((thmb.y - idx_t.y) * fh)**2)
        gripper = int(np.clip(np.interp(pinch_dist, [18, fw * 0.22], [lim_g["max"], lim_g["min"]]), lim_g["min"], lim_g["max"]))

        return {
            "base": base,
            "shoulder": shoulder,
            "elbow": elbow,
            "wrist": wrist_a,
            "gripper": gripper
        }

    def close(self):
        if self._lm:
            self._lm.close()


# ══════════════════════════════════════════════════════════════════════════════
#  CAMERA STREAM MANAGER
# ══════════════════════════════════════════════════════════════════════════════
class CamManager:
    """Asynchronous video capture worker thread with MJPEG and HTTP snapshot support."""
    def __init__(self):
        self._lock = threading.Lock()
        self.last_frame = None
        self._running = False
        self._thread = None

    def open(self, src):
        self.close()
        self._running = True
        self._thread = threading.Thread(target=self._loop, args=(src,), daemon=True)
        self._thread.start()

    def _loop(self, src):
        # Handle ESP32-CAM and network HTTP sources
        if isinstance(src, str) and src.startswith("http"):
            base = src.rstrip("/")
            if base.endswith(":81/stream"):
                capture_url = base.replace(":81/stream", "/capture")
            elif base.endswith("/stream"):
                capture_url = base.replace("/stream", "/capture")
            elif not base.endswith("/capture"):
                capture_url = base + "/capture"
            else:
                capture_url = base

            # Try cv2.VideoCapture first
            cap = cv2.VideoCapture(src)
            use_cap = False
            if cap.isOpened():
                ret, frame = cap.read()
                if ret and frame is not None:
                    use_cap = True
                    with self._lock:
                        self.last_frame = frame

            if use_cap:
                while self._running:
                    ret, frame = cap.read()
                    if ret and frame is not None:
                        with self._lock:
                            self.last_frame = frame
                    else:
                        time.sleep(0.03)
                cap.release()
                return

            cap.release()
            # Fast HTTP snapshot polling fallback (works directly with standard ESP32 CameraWebServer)
            while self._running:
                try:
                    req = urllib.request.Request(capture_url, headers={"User-Agent": "Mozilla/5.0"})
                    with urllib.request.urlopen(req, timeout=1.5) as resp:
                        img_bytes = resp.read()
                    img_np = np.frombuffer(img_bytes, np.uint8)
                    frame = cv2.imdecode(img_np, cv2.IMREAD_COLOR)
                    if frame is not None:
                        with self._lock:
                            self.last_frame = frame
                except Exception:
                    time.sleep(0.1)
                time.sleep(0.03)
        else:
            # Standard webcam index or local video device
            cap = cv2.VideoCapture(src)
            if not cap.isOpened():
                self._running = False
                return
            while self._running:
                ret, frame = cap.read()
                if ret and frame is not None:
                    with self._lock:
                        self.last_frame = frame
                else:
                    time.sleep(0.04)
            cap.release()

    def get_frame(self):
        with self._lock:
            return self.last_frame.copy() if self.last_frame is not None else None

    def close(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
            self._thread = None
        with self._lock:
            self.last_frame = None


# ══════════════════════════════════════════════════════════════════════════════
#  UI COMPONENT 1: PRECISION RADIAL ARC GAUGE
# ══════════════════════════════════════════════════════════════════════════════
class ModernServoGauge(tk.Canvas):
    """
    Precision aerospace circular gauge with tick marks, limit markers,
    and dynamic color progressions.
    """
    GW, GH = 142, 108

    def __init__(self, parent, joint_key, label_id, title, min_a, max_a, **kw):
        super().__init__(parent, width=self.GW, height=self.GH,
                         bg=THEME["bg_card"], highlightthickness=0, **kw)
        self.joint_key = joint_key
        self.label_id  = label_id
        self.title     = title
        self.min_a     = min_a
        self.max_a     = max_a
        self._val      = min_a
        self._active   = False
        self._redraw()

    def update_val(self, angle, active=False):
        val = int(np.clip(angle, self.min_a, self.max_a))
        if val != self._val or active != self._active:
            self._val = val
            self._active = active
            self._redraw()

    def _redraw(self):
        self.delete("all")
        W, H = self.GW, self.GH
        cx = W // 2
        cy = H - 18
        R  = 44
        SW = 8

        span = max(self.max_a - self.min_a, 1)
        frac = float(np.clip((self._val - self.min_a) / span, 0.0, 1.0))

        if self._active:
            stroke_col = THEME["emerald"]
        elif frac >= 0.90 or frac <= 0.05:
            stroke_col = THEME["amber"]
        else:
            stroke_col = THEME["primary"]

        # Track arc
        self.create_arc(
            cx - R, cy - R, cx + R, cy + R,
            start=0, extent=180,
            outline=THEME["gauge_track"], width=SW, style="arc"
        )

        # Active progress arc
        if frac > 0.01:
            self.create_arc(
                cx - R, cy - R, cx + R, cy + R,
                start=180, extent=-(frac * 180),
                outline=stroke_col, width=SW, style="arc"
            )

        # Graduated tick marks
        for t in (0.0, 0.25, 0.5, 0.75, 1.0):
            rad = math.radians(180 - t * 180)
            inner_r = R - 8
            outer_r = R + 4 if t in (0.0, 0.5, 1.0) else R + 1
            x1 = cx + inner_r * math.cos(rad)
            y1 = cy - inner_r * math.sin(rad)
            x2 = cx + outer_r * math.cos(rad)
            y2 = cy - outer_r * math.sin(rad)
            tick_col = THEME["text_muted"] if t in (0.0, 0.5, 1.0) else THEME["border_subtle"]
            self.create_line(x1, y1, x2, y2, fill=tick_col, width=1)

        # Needle indicator
        needle_rad = math.radians(180 - frac * 180)
        nx = cx + (R - 5) * math.cos(needle_rad)
        ny = cy - (R - 5) * math.sin(needle_rad)
        self.create_line(cx, cy, nx, ny, fill=stroke_col, width=2)
        self.create_oval(cx - 3, cy - 3, cx + 3, cy + 3, fill=stroke_col, outline="")

        # Joint identifier pill
        self.create_rectangle(cx - 24, 6, cx + 24, 20, fill=THEME["bg_input"], outline=THEME["border_subtle"])
        self.create_text(cx, 13, text=f"{self.label_id} · {self.title[:4].upper()}",
                         font=(FONT_UI, 7, "bold"), fill=THEME["text_regular"])

        # Telemetry readout
        self.create_text(cx, cy - 24, text=f"{self._val}°",
                         font=(FONT_MONO, 13, "bold"), fill=stroke_col)

        # Boundary labels
        self.create_text(cx - R - 2, cy + 4, text=f"{self.min_a}°",
                         font=(FONT_MONO, 7), fill=THEME["text_muted"], anchor="e")
        self.create_text(cx + R + 2, cy + 4, text=f"{self.max_a}°",
                         font=(FONT_MONO, 7), fill=THEME["text_muted"], anchor="w")


# ══════════════════════════════════════════════════════════════════════════════
#  UI COMPONENT 2: CALIBRATED 3D PROJECTION KINEMATIC DIGITAL TWIN
# ══════════════════════════════════════════════════════════════════════════════
class KinematicArmView(tk.Canvas):
    """
    True physical kinematics visualizer: synchronized with test_FK_ui.py.
    Uses exact link dimensions (L0=12cm, L1=19cm, L2=13.5cm) from kinematics.py.
    and true orthographic base rotation projection:
      X_proj = X_base + Link_r * cos(t0)
      Y_proj = Y_base - Link_z
    Includes real-time self-collision checking.
    """
    def __init__(self, parent, width=340, height=220, **kw):
        super().__init__(parent, width=width, height=height,
                         bg=THEME["bg_card"], highlightthickness=1,
                         highlightbackground=THEME["border_card"], **kw)
        self.W = width
        self.H = height
        self.render_pose([90, 0, 155, 140, 65])

    def render_pose(self, angles_dict_or_list):
        if isinstance(angles_dict_or_list, dict):
            s0 = angles_dict_or_list.get("base", 90)
            s1 = angles_dict_or_list.get("shoulder", 0)
            s2 = angles_dict_or_list.get("elbow", 155)
            s3 = angles_dict_or_list.get("wrist", 140)
            grp = angles_dict_or_list.get("gripper", 65)
        else:
            s0, s1, s2, s3, grp = angles_dict_or_list[0], angles_dict_or_list[1], angles_dict_or_list[2], angles_dict_or_list[3], angles_dict_or_list[4]

        self.delete("all")
        W, H = self.W, self.H

        # Compute Forward Kinematics and collision state from kinematics.py
        fk_result = kinematics.fk(s0, s1, s2, s3, grp)
        collision = fk_result.get("collision", False)
        ee_x_cm = fk_result["x"] * 100.0
        ee_y_cm = fk_result["y"] * 100.0
        ee_z_cm = fk_result["z"] * 100.0
        ee_pitch = fk_result["pitch"]

        # Exact Joint Angles in Radians [calibrated from test_FK_ui.py]
        t0 = np.radians(s0)
        m1 = s1
        m2 = kinematics.ELBOW_HOME - s2
        m3 = kinematics.WRIST_HOME - s3
        mg = kinematics.GRIPPER_HOME - grp

        t1 = np.radians(60.0 + m1)
        t2 = np.radians(110.0 - m2)
        t3 = np.radians(50.0 - m3)

        # Physical link lengths in cm [always read from kinematics.py]
        L0_cm = kinematics.L0 * 100.0
        L1_cm = kinematics.L1 * 100.0
        L2_cm = kinematics.L2 * 100.0
        L3_cm = kinematics.get_L3(grp) * 100.0
        wrist_angle = t1 + t2 + t3

        # Canvas Projection Geometry
        max_reach = L0_cm + L1_cm + L2_cm + 16.5
        scale = (H * 0.72) / max_reach

        ox = W // 2
        oy = int(H * 0.88)

        # Cartesian Backdrop Gridlines
        for gx in range(20, W, 40):
            self.create_line(gx, 0, gx, H, fill=THEME["bg_input"], width=1, dash=(2, 4))
        for gy in range(20, H, 40):
            self.create_line(0, gy, W, gy, fill=THEME["bg_input"], width=1, dash=(2, 4))

        # Ground Reference Line (Z=0)
        self.create_line(15, oy, W - 15, oy, fill=THEME["border_card"], width=2)
        self.create_text(24, oy + 10, text="GROUND (Z=0)", font=(FONT_MONO, 6), fill=THEME["text_dim"])

        # Base Turntable Ellipse (showing yaw orientation)
        turntable_r = 24
        self.create_oval(ox - turntable_r, oy - 6, ox + turntable_r, oy + 6,
                         fill=THEME["bg_input"], outline=THEME["border_card"], width=1)
        # Azimuth direction pointer line
        ptr_x = ox - turntable_r * np.cos(t0)
        ptr_y = oy - turntable_r * 0.25 * np.sin(t0)
        self.create_line(ox, oy, ptr_x, ptr_y, fill=THEME["amber"], width=2)

        # Joint Coordinates [from test_FK_ui.py lines 208-220]
        x_base = ox
        y_base = oy - L0_cm * scale

        x1 = x_base + L1_cm * np.cos(t1) * np.cos(t0) * scale
        y1 = y_base - L1_cm * np.sin(t1) * scale

        x2 = x1 + L2_cm * np.cos(t1 + t2) * np.cos(t0) * scale
        y2 = y1 - L2_cm * np.sin(t1 + t2) * scale

        x3 = x2 + L3_cm * np.cos(wrist_angle) * np.cos(t0) * scale
        y3 = y2 - L3_cm * np.sin(wrist_angle) * scale

        # Draw Links with Industrial Color Palette
        col_link = THEME["amber"] if collision else THEME["primary"]

        # Pedestal (L0)
        self.create_line(ox, oy, x_base, y_base, fill=THEME["text_muted"], width=5, capstyle=tk.ROUND)
        # Link 1 (Shoulder to Elbow, L1)
        self.create_line(x_base, y_base, x1, y1, fill=col_link, width=5, capstyle=tk.ROUND)
        # Link 2 (Forearm, L2)
        self.create_line(x1, y1, x2, y2, fill=THEME["primary_dim"] if not collision else THEME["amber_dim"], width=4, capstyle=tk.ROUND)
        # Link 3 (Wrist to Gripper, L3)
        self.create_line(x2, y2, x3, y3, fill=THEME["indigo"], width=3, capstyle=tk.ROUND)

        # Joint Pivot Bearings
        for pt, rad, col in [((x_base, y_base), 6, col_link), ((x1, y1), 5, THEME["primary_dim"]), ((x2, y2), 4, THEME["indigo"])]:
            self.create_oval(pt[0] - rad, pt[1] - rad, pt[0] + rad, pt[1] + rad, fill=THEME["bg_card"], outline=col, width=2)
            self.create_oval(pt[0] - 2, pt[1] - 2, pt[0] + 2, pt[1] + 2, fill=col, outline="")

        # Gripper Tool Point
        self.create_oval(x3 - 4, y3 - 4, x3 + 4, y3 + 4, fill=THEME["text_bright"], outline=THEME["amber"], width=1)

        # Base Angle Badge (Left / Centre / Right)
        sector = "CENTRE" if abs(s0 - 90) < 8 else ("RIGHT" if s0 > 90 else "LEFT")
        self.create_text(ox, oy + 18, text=f"BASE: {int(s0)}° ({sector})", font=(FONT_MONO, 7, "bold"), fill=THEME["text_muted"])

        # Title and Live Cartesian Telemetry Readout
        self.create_text(12, 14, text="PHYSICAL DIGITAL TWIN", font=(FONT_UI, 8, "bold"), fill=THEME["text_muted"], anchor="w")
        self.create_text(W - 12, 14,
                         text=f"TIP [X:{ee_x_cm:.1f} Y:{ee_y_cm:.1f} Z:{ee_z_cm:.1f} cm | {int(ee_pitch)}°]",
                         font=(FONT_MONO, 7, "bold"), fill=THEME["primary"], anchor="e")

        # Collision Banner
        if collision:
            self.create_rectangle(12, H - 24, 140, H - 6, fill=THEME["amber_dim"], outline=THEME["amber"])
            self.create_text(76, H - 15, text="⚠ COLLISION RISK", font=(FONT_UI, 7, "bold"), fill=THEME["text_bright"])


# ══════════════════════════════════════════════════════════════════════════════
#  MAIN ROBOTIC ARM CONTROLLER GUI APPLICATION
# ══════════════════════════════════════════════════════════════════════════════
class RoboticArmGUI:
    W, H     = 1480, 930
    CAM_W    = 580
    CAM_H    = 420
    ESP_W    = 340
    ESP_H    = 220

    def __init__(self):
        # Hardware backend
        self.serial_mgr    = SerialManager()
        self.hand_tracker  = None
        self._htrack_lock  = threading.Lock()
        self.hand_cam      = CamManager()
        self.esp_cam       = CamManager()

        # Motion & Telemetry State
        self.tracking_active = False
        self.smooth          = {j: float(POSES["HOME"][i]) for i, j in enumerate(JOINT_ORDER)}
        self.ALPHA           = 0.40

        # Manual Joint Sliders State
        self._updating_sliders_internal = False
        self.slider_vars                = {}
        self.slider_badges              = {}
        self.slider_widgets             = {}
        self.live_stream_var            = None
        self._ctrl_view_mode            = "sliders"

        # Throttling & Detection
        self._throttle   = {}
        self._last_t     = {}
        self._det_result = None
        self._det_lock   = threading.Lock()
        self._det_thread = None

        # Telemetry Diagnostics
        self._fps_count   = 0
        self._fps_ts      = time.time()
        self._fps         = 0.0
        self._pulse_state = False

        self._build_root()
        self._build_ui()
        self._start_loop()
        self._start_heartbeat()

    # ──────────────────────────────────────────────────────────────────────────
    #  TKINTER WINDOW ROOT & SYSTEM STYLING
    # ──────────────────────────────────────────────────────────────────────────
    def _build_root(self):
        self.root = tk.Tk()
        self.root.title("AERO·ARM ROBOTICS SUITE // ESP32 VISION & TELEMETRY CONTROLLER")
        self.root.configure(bg=THEME["bg_root"])
        self.root.geometry(f"{self.W}x{self.H}+15+15")
        self.root.minsize(1280, 800)

        s = ttk.Style(self.root)
        s.theme_use("clam")

        s.configure("TCombobox",
                    fieldbackground=THEME["bg_input"],
                    background=THEME["bg_input"],
                    foreground=THEME["text_bright"],
                    selectbackground=THEME["primary_dim"],
                    selectforeground=THEME["text_bright"],
                    bordercolor=THEME["border_subtle"],
                    lightcolor=THEME["border_subtle"],
                    darkcolor=THEME["border_subtle"],
                    padding=5)
        s.map("TCombobox", fieldbackground=[("readonly", THEME["bg_input"])])

        s.configure("TScale",
                    background=THEME["bg_card"],
                    troughcolor=THEME["bg_input"],
                    sliderthickness=12,
                    sliderrelief="flat")

        s.configure("Vertical.TScrollbar",
                    background=THEME["bg_input"],
                    troughcolor=THEME["bg_card"],
                    arrowcolor=THEME["text_muted"],
                    bordercolor=THEME["border_subtle"],
                    relief="flat")

    # ──────────────────────────────────────────────────────────────────────────
    #  MAIN LAYOUT ASSEMBLY
    # ──────────────────────────────────────────────────────────────────────────
    def _build_ui(self):
        self._build_top_navbar()

        body = tk.Frame(self.root, bg=THEME["bg_root"])
        body.pack(fill=tk.BOTH, expand=True, padx=12, pady=(6, 8))

        # Left Column: Hardware Config & Setup
        col_left = tk.Frame(body, bg=THEME["bg_root"], width=270)
        col_left.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 8))
        col_left.pack_propagate(False)

        # Center Column: Primary Vision Feed, Kinematics & End-Effector View
        col_center = tk.Frame(body, bg=THEME["bg_root"])
        col_center.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        # Right Column: Servo Telemetry Gauges, Manual Jogging & Diagnostics
        col_right = tk.Frame(body, bg=THEME["bg_root"], width=350)
        col_right.pack(side=tk.RIGHT, fill=tk.Y, padx=(8, 0))
        col_right.pack_propagate(False)

        self._build_left_panel(col_left)
        self._build_center_panel(col_center)
        self._build_right_panel(col_right)
        self._build_bottom_statusbar()

    # ──────────────────────────────────────────────────────────────────────────
    #  TOP NAVIGATION & TELEMETRY APP BAR
    # ──────────────────────────────────────────────────────────────────────────
    def _build_top_navbar(self):
        nav = tk.Frame(self.root, bg=THEME["bg_header"], height=54,
                       highlightbackground=THEME["border_card"], highlightthickness=1)
        nav.pack(fill=tk.X, side=tk.TOP)
        nav.pack_propagate(False)

        brand_frame = tk.Frame(nav, bg=THEME["bg_header"])
        brand_frame.pack(side=tk.LEFT, padx=16, pady=10)

        icv = tk.Canvas(brand_frame, width=24, height=24, bg=THEME["bg_header"], highlightthickness=0)
        icv.pack(side=tk.LEFT, padx=(0, 8))
        icv.create_line(4, 20, 20, 20, fill=THEME["primary"], width=2)
        icv.create_line(12, 20, 8, 12, fill=THEME["primary"], width=2)
        icv.create_line(8, 12, 16, 6, fill=THEME["emerald"], width=2)
        icv.create_oval(6, 10, 10, 14, fill=THEME["text_bright"], outline="")
        icv.create_oval(14, 4, 18, 8, fill=THEME["amber"], outline="")

        tk.Label(brand_frame, text="AERO·ARM",
                 font=(FONT_UI, 13, "bold"), bg=THEME["bg_header"], fg=THEME["text_bright"]).pack(side=tk.LEFT)
        tk.Label(brand_frame, text="  4-DOF KINEMATIC CONTROLLER",
                 font=(FONT_UI, 8), bg=THEME["bg_header"], fg=THEME["text_muted"]).pack(side=tk.LEFT, pady=(3, 0))

        status_box = tk.Frame(nav, bg=THEME["bg_header"])
        status_box.pack(side=tk.RIGHT, padx=16, pady=8)

        estop_btn = tk.Button(
            status_box, text="⚠ EMERGENCY E-STOP",
            font=(FONT_UI, 8, "bold"), bg=THEME["rose"], fg=THEME["text_bright"],
            activebackground=THEME["rose_dim"], activeforeground=THEME["text_bright"],
            bd=0, padx=12, pady=6, cursor="hand2", relief="flat",
            command=self._emergency_stop
        )
        estop_btn.pack(side=tk.RIGHT, padx=(10, 0))

        self._chip_serial = self._create_status_pill(status_box, "UART: DISCONNECTED", THEME["text_muted"], THEME["bg_input"])
        self._chip_serial.pack(side=tk.RIGHT, padx=4)

        self._chip_tracking = self._create_status_pill(status_box, "TRACKING: OFF", THEME["text_muted"], THEME["bg_input"])
        self._chip_tracking.pack(side=tk.RIGHT, padx=4)

        self._chip_model = self._create_status_pill(status_box, "AI: READY", THEME["primary"], THEME["bg_input"])
        self._chip_model.pack(side=tk.RIGHT, padx=4)

        self._hb_cv = tk.Canvas(status_box, width=12, height=12, bg=THEME["bg_header"], highlightthickness=0)
        self._hb_cv.pack(side=tk.RIGHT, padx=(0, 6))
        self._hb_dot = self._hb_cv.create_oval(2, 2, 10, 10, fill=THEME["rose"], outline="")

    def _create_status_pill(self, parent, text, fg, bg):
        f = tk.Frame(parent, bg=bg, padx=9, pady=4,
                     highlightbackground=THEME["border_subtle"], highlightthickness=1)
        lbl = tk.Label(f, text=text, font=(FONT_UI, 8, "bold"), bg=bg, fg=fg)
        lbl.pack()
        f._lbl = lbl
        return f

    def _set_pill(self, pill, text, fg, bg):
        pill.configure(bg=bg)
        pill._lbl.configure(text=text, fg=fg, bg=bg)

    # ──────────────────────────────────────────────────────────────────────────
    #  LEFT PANEL: SYSTEM CONNECTION & CAMERA CONTROLS
    # ──────────────────────────────────────────────────────────────────────────
    def _build_left_panel(self, parent):
        # 1. Serial Connection
        c_conn = self._create_card(parent, "SERIAL HARDWARE LINK")
        c_conn.pack(fill=tk.X, pady=(0, 8))

        self._field_title(c_conn, "TARGET PORT")
        p_row = tk.Frame(c_conn, bg=THEME["bg_card"])
        p_row.pack(fill=tk.X, padx=12, pady=(2, 6))

        self.port_var = tk.StringVar()
        self.port_cb  = ttk.Combobox(p_row, textvariable=self.port_var, state="readonly",
                                     font=(FONT_MONO, 8))
        self.port_cb.pack(side=tk.LEFT, fill=tk.X, expand=True)

        refresh_btn = tk.Button(
            p_row, text="⟳", font=(FONT_UI, 9, "bold"), bg=THEME["bg_input"],
            fg=THEME["primary"], activebackground=THEME["bg_hover"],
            bd=0, padx=8, pady=2, cursor="hand2", relief="flat",
            command=self._refresh_ports
        )
        refresh_btn.pack(side=tk.RIGHT, padx=(6, 0))

        self._field_title(c_conn, "BAUD RATE")
        self.baud_var = tk.StringVar(value="115200")
        ttk.Combobox(c_conn, textvariable=self.baud_var, font=(FONT_MONO, 8),
                     values=["9600", "57600", "115200", "230400"]).pack(fill=tk.X, padx=12, pady=(2, 8))

        self.conn_btn = self._styled_button(c_conn, "CONNECT HARDWARE", self._toggle_connect,
                                            THEME["primary"], THEME["bg_root"])
        self.conn_btn.pack(fill=tk.X, padx=12, pady=(0, 12))

        # 2. Camera Feeds
        c_cam = self._create_card(parent, "OPTICAL SENSOR FEEDS")
        c_cam.pack(fill=tk.X, pady=(0, 8))

        self._field_title(c_cam, "TRACKING WEBCAM (INDEX / RTSP)")
        self.webcam_var = tk.StringVar(value="0")
        self._styled_entry(c_cam, self.webcam_var).pack(fill=tk.X, padx=12, pady=(2, 6))

        self.cam_btn = self._styled_button(c_cam, "OPEN WEBCAM", self._toggle_webcam,
                                           THEME["bg_input"], THEME["text_bright"],
                                           border=THEME["border_subtle"])
        self.cam_btn.pack(fill=tk.X, padx=12, pady=(0, 10))

        self._field_title(c_cam, "ESP32-CAM STREAM URL")
        self.esp_url_var = tk.StringVar(value="http://10.199.47.109")
        self._styled_entry(c_cam, self.esp_url_var, font=(FONT_MONO, 8)).pack(fill=tk.X, padx=12, pady=(2, 6))

        self.esp_btn = self._styled_button(c_cam, "CONNECT ESP-CAM", self._toggle_esp_cam,
                                           THEME["bg_input"], THEME["indigo"],
                                           border=THEME["border_subtle"])
        self.esp_btn.pack(fill=tk.X, padx=12, pady=(0, 12))

        # 3. Parameters
        c_tuning = self._create_card(parent, "TRACKING PARAMETERS")
        c_tuning.pack(fill=tk.X, pady=(0, 8))

        self._field_title(c_tuning, "EMA SMOOTHING COEFFICIENT (α)")
        self.alpha_var = tk.DoubleVar(value=0.40)
        s_box = tk.Frame(c_tuning, bg=THEME["bg_card"])
        s_box.pack(fill=tk.X, padx=12, pady=(2, 4))
        ttk.Scale(s_box, from_=0.02, to=1.0, variable=self.alpha_var, orient="horizontal",
                  command=lambda v: setattr(self, "ALPHA", float(v))).pack(side=tk.LEFT, fill=tk.X, expand=True)
        self._alpha_readout = tk.Label(s_box, text="0.40", font=(FONT_MONO, 8),
                                       bg=THEME["bg_card"], fg=THEME["primary"], width=4)
        self._alpha_readout.pack(side=tk.RIGHT, padx=(4, 0))
        self.alpha_var.trace_add("write", lambda *_: self._alpha_readout.configure(
            text=f"{self.alpha_var.get():.2f}"))

        self._field_title(c_tuning, "SERIAL TRANSMISSION RATE")
        r_box = tk.Frame(c_tuning, bg=THEME["bg_card"])
        r_box.pack(fill=tk.X, padx=12, pady=(2, 12))
        self.rate_var = tk.IntVar(value=20)
        ttk.Scale(r_box, from_=2, to=30, variable=self.rate_var, orient="horizontal").pack(
            side=tk.LEFT, fill=tk.X, expand=True)
        self._rate_readout = tk.Label(r_box, text="20 Hz", font=(FONT_MONO, 8),
                                      bg=THEME["bg_card"], fg=THEME["primary"], width=5)
        self._rate_readout.pack(side=tk.RIGHT, padx=(4, 0))
        self.rate_var.trace_add("write", lambda *_: self._rate_readout.configure(
            text=f"{self.rate_var.get()} Hz"))

        self._refresh_ports()

    # ──────────────────────────────────────────────────────────────────────────
    #  CENTER PANEL: PRIMARY VISION HUD & MULTI-VIEW STAGE
    # ──────────────────────────────────────────────────────────────────────────
    def _build_center_panel(self, parent):
        stage_hdr = tk.Frame(parent, bg=THEME["bg_root"])
        stage_hdr.pack(fill=tk.X, pady=(0, 6))

        tk.Label(stage_hdr, text="PRIMARY OPTICAL TRACKING FEED",
                 font=(FONT_UI, 10, "bold"), bg=THEME["bg_root"], fg=THEME["text_bright"]).pack(side=tk.LEFT)

        self.track_btn = tk.Button(
            stage_hdr, text="▶ START TRACKING",
            font=(FONT_UI, 9, "bold"), bg=THEME["emerald"], fg=THEME["bg_root"],
            activebackground=THEME["emerald_dim"], activeforeground=THEME["text_bright"],
            bd=0, padx=16, pady=5, cursor="hand2", relief="flat",
            command=self._toggle_tracking
        )
        self.track_btn.pack(side=tk.RIGHT)

        # ── Primary feed container (fills remaining vertical space above split row) ──
        cam_container = tk.Frame(parent, bg=THEME["bg_card"],
                                 highlightbackground=THEME["border_card"], highlightthickness=1)
        cam_container.pack(fill=tk.BOTH, expand=True, pady=(0, 8))

        self.hand_cv = tk.Canvas(cam_container, width=self.CAM_W, height=self.CAM_H,
                                 bg="#060A12", highlightthickness=0)
        self.hand_cv.pack(fill=tk.BOTH, expand=True)
        self.hand_cv.bind("<Configure>", self._on_hand_cv_resize)
        self._draw_feed_standby(self.hand_cv, self.CAM_W, self.CAM_H,
                                "PRIMARY OPTICAL FEED", "Initialize webcam to begin real-time hand tracking")

        # ── Bottom split row: fixed height so both sub-views are equally proportioned ──
        split_wrapper = tk.Frame(parent, bg=THEME["bg_root"], height=self.ESP_H + 34)
        split_wrapper.pack(fill=tk.X, pady=(0, 0))
        split_wrapper.pack_propagate(False)

        split_row = tk.Frame(split_wrapper, bg=THEME["bg_root"])
        split_row.pack(fill=tk.BOTH, expand=True)

        # 1. ESP32-CAM Viewport
        esp_card = tk.Frame(split_row, bg=THEME["bg_card"],
                            highlightbackground=THEME["border_card"], highlightthickness=1)
        esp_card.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 4))

        esp_title_bar = tk.Frame(esp_card, bg=THEME["bg_card"])
        esp_title_bar.pack(fill=tk.X, padx=10, pady=6)
        tk.Label(esp_title_bar, text="ESP32-CAM · END EFFECTOR",
                 font=(FONT_UI, 8, "bold"), bg=THEME["bg_card"], fg=THEME["text_muted"]).pack(side=tk.LEFT)
        self._esp_status_lbl = tk.Label(esp_title_bar, text="OFFLINE",
                                        font=(FONT_MONO, 7, "bold"), bg=THEME["bg_input"], fg=THEME["text_muted"],
                                        padx=6, pady=2)
        self._esp_status_lbl.pack(side=tk.RIGHT)

        self.esp_cv = tk.Canvas(esp_card, bg="#060A12", highlightthickness=0)
        self.esp_cv.pack(fill=tk.BOTH, expand=True)
        self._draw_feed_standby(self.esp_cv, self.ESP_W, self.ESP_H,
                                "END-EFFECTOR CAMERA", "Stream ready at designated IP")

        # 2. Digital Twin Viewport (Forward Kinematics)
        kin_card = tk.Frame(split_row, bg=THEME["bg_card"],
                            highlightbackground=THEME["border_card"], highlightthickness=1)
        kin_card.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True, padx=(4, 0))

        kin_title_bar = tk.Frame(kin_card, bg=THEME["bg_card"])
        kin_title_bar.pack(fill=tk.X, padx=10, pady=6)
        tk.Label(kin_title_bar, text="CALIBRATED KINEMATIC TWIN",
                 font=(FONT_UI, 8, "bold"), bg=THEME["bg_card"], fg=THEME["text_muted"]).pack(side=tk.LEFT)

        self.kin_view = KinematicArmView(kin_card, width=340, height=self.ESP_H)
        self.kin_view.pack(fill=tk.BOTH, expand=True)

    # ──────────────────────────────────────────────────────────────────────────
    #  RIGHT PANEL: SERVO GAUGES, PRESETS & TERMINAL
    # ──────────────────────────────────────────────────────────────────────────
    def _build_right_panel(self, parent):
        # 1. Servo Control & Telemetry Card (Sliders + Gauges with View Switcher)
        ctrl_card = tk.Frame(parent, bg=THEME["bg_card"],
                             highlightbackground=THEME["border_card"], highlightthickness=1)
        ctrl_card.pack(fill=tk.X, pady=(0, 6))

        t_box = tk.Frame(ctrl_card, bg=THEME["bg_card"])
        t_box.pack(fill=tk.X, padx=10, pady=(6, 4))

        tk.Label(t_box, text="SERVO CONTROL & TELEMETRY", font=(FONT_UI, 8, "bold"),
                 bg=THEME["bg_card"], fg=THEME["text_muted"]).pack(side=tk.LEFT)

        # View Switcher Tabs: [ 🎚 SLIDERS ] [ 📊 GAUGES ] [ ⊞ BOTH ]
        tab_box = tk.Frame(t_box, bg=THEME["bg_input"],
                           highlightbackground=THEME["border_subtle"], highlightthickness=1)
        tab_box.pack(side=tk.RIGHT)

        self.btn_view_sliders = tk.Button(
            tab_box, text="🎚 SLIDERS", font=(FONT_UI, 7, "bold"),
            bg=THEME["primary_dim"], fg=THEME["text_bright"],
            activebackground=THEME["primary"], activeforeground=THEME["text_bright"],
            bd=0, padx=6, pady=2, cursor="hand2", relief="flat",
            command=lambda: self._switch_ctrl_view("sliders")
        )
        self.btn_view_sliders.pack(side=tk.LEFT)

        self.btn_view_gauges = tk.Button(
            tab_box, text="📊 GAUGES", font=(FONT_UI, 7, "bold"),
            bg=THEME["bg_input"], fg=THEME["text_muted"],
            activebackground=THEME["bg_hover"], activeforeground=THEME["text_bright"],
            bd=0, padx=6, pady=2, cursor="hand2", relief="flat",
            command=lambda: self._switch_ctrl_view("gauges")
        )
        self.btn_view_gauges.pack(side=tk.LEFT)

        self.btn_view_both = tk.Button(
            tab_box, text="⊞ BOTH", font=(FONT_UI, 7, "bold"),
            bg=THEME["bg_input"], fg=THEME["text_muted"],
            activebackground=THEME["bg_hover"], activeforeground=THEME["text_bright"],
            bd=0, padx=6, pady=2, cursor="hand2", relief="flat",
            command=lambda: self._switch_ctrl_view("both")
        )
        self.btn_view_both.pack(side=tk.LEFT)

        tk.Frame(ctrl_card, bg=THEME["border_subtle"], height=1).pack(fill=tk.X)

        # ── Frame 1: Interactive Manual Joint Sliders ──
        self.frame_sliders = tk.Frame(ctrl_card, bg=THEME["bg_card"])

        slider_config = [
            ("base",     "J1", "Base Yaw",       THEME["primary"]),
            ("shoulder", "J2", "Shoulder Pitch", THEME["primary_dim"]),
            ("elbow",    "J3", "Elbow Pitch",    THEME["emerald"]),
            ("wrist",    "J4", "Wrist Pitch",    THEME["indigo"]),
            ("gripper",  "EE", "Claw Aperture",  THEME["amber"]),
        ]

        self.slider_vars    = {}
        self.slider_badges  = {}
        self.slider_widgets = {}

        for key, j_id, name, accent_col in slider_config:
            lim = SERVO_LIMITS[key]
            init_val = self.smooth[key]

            row_container = tk.Frame(self.frame_sliders, bg=THEME["bg_card"])
            row_container.pack(fill=tk.X, pady=(2, 3))

            hdr = tk.Frame(row_container, bg=THEME["bg_card"])
            hdr.pack(fill=tk.X, padx=8, pady=(0, 1))

            pill = tk.Label(hdr, text=f"{j_id} · {name.upper()}", font=(FONT_UI, 7, "bold"),
                            fg=accent_col, bg=THEME["bg_input"], padx=5, pady=1)
            pill.pack(side=tk.LEFT)

            tk.Label(hdr, text=f"[{lim['min']}°–{lim['max']}°]", font=(FONT_MONO, 7),
                     fg=THEME["text_muted"], bg=THEME["bg_card"]).pack(side=tk.LEFT, padx=(6, 0))

            badge = tk.Label(hdr, text=f"{int(init_val)}°", font=(FONT_MONO, 8, "bold"),
                             fg=accent_col, bg=THEME["bg_input"],
                             padx=6, pady=1, highlightbackground=THEME["border_subtle"], highlightthickness=1)
            badge.pack(side=tk.RIGHT)
            self.slider_badges[key] = badge

            s_row = tk.Frame(row_container, bg=THEME["bg_card"])
            s_row.pack(fill=tk.X, padx=8, pady=(0, 1))

            btn_minus = tk.Button(s_row, text="−", font=(FONT_MONO, 8, "bold"),
                                  bg=THEME["bg_input"], fg=THEME["text_regular"],
                                  activebackground=THEME["bg_hover"], activeforeground=THEME["text_bright"],
                                  bd=0, width=2, height=1, relief="flat", cursor="hand2",
                                  command=lambda k=key: self._step_slider(k, -1))
            btn_minus.pack(side=tk.LEFT, padx=(0, 4))

            s_var = tk.DoubleVar(value=init_val)
            self.slider_vars[key] = s_var
            scale = ttk.Scale(s_row, from_=lim["min"], to=lim["max"],
                              variable=s_var, orient="horizontal",
                              command=lambda v, k=key: self._on_slider_moved(k, v))
            scale.pack(side=tk.LEFT, fill=tk.X, expand=True)
            scale.bind("<ButtonRelease-1>", lambda e, k=key: self._on_slider_release(k))
            self.slider_widgets[key] = scale

            btn_plus = tk.Button(s_row, text="+", font=(FONT_MONO, 8, "bold"),
                                 bg=THEME["bg_input"], fg=THEME["text_regular"],
                                 activebackground=THEME["bg_hover"], activeforeground=THEME["text_bright"],
                                 bd=0, width=2, height=1, relief="flat", cursor="hand2",
                                 command=lambda k=key: self._step_slider(k, +1))
            btn_plus.pack(side=tk.RIGHT, padx=(4, 0))

        # Controls & Live Stream Toggle Bar
        ctrl_bar = tk.Frame(self.frame_sliders, bg=THEME["bg_card"])
        ctrl_bar.pack(fill=tk.X, padx=8, pady=(4, 6))

        self.live_stream_var = tk.BooleanVar(value=True)
        cb = tk.Checkbutton(
            ctrl_bar, text="LIVE AUTO-SEND", variable=self.live_stream_var,
            font=(FONT_UI, 7, "bold"), bg=THEME["bg_card"], fg=THEME["text_regular"],
            activebackground=THEME["bg_card"], activeforeground=THEME["primary"],
            selectcolor=THEME["bg_input"], bd=0, highlightthickness=0, cursor="hand2"
        )
        cb.pack(side=tk.LEFT)

        btn_reset = tk.Button(
            ctrl_bar, text="⟲ RESET", font=(FONT_UI, 7, "bold"),
            bg=THEME["bg_input"], fg=THEME["text_muted"],
            activebackground=THEME["bg_hover"], activeforeground=THEME["text_bright"],
            bd=0, padx=8, pady=3, cursor="hand2", relief="flat",
            command=self._reset_sliders_home
        )
        btn_reset.pack(side=tk.RIGHT, padx=(4, 0))

        btn_exec = tk.Button(
            ctrl_bar, text="⚡ EXECUTE", font=(FONT_UI, 7, "bold"),
            bg=THEME["primary_dim"], fg=THEME["text_bright"],
            activebackground=THEME["primary"], activeforeground=THEME["text_bright"],
            bd=0, padx=10, pady=3, cursor="hand2", relief="flat",
            command=self._execute_slider_angles
        )
        btn_exec.pack(side=tk.RIGHT)

        # ── Frame 2: Dial Gauges View ──
        self.frame_gauges = tk.Frame(ctrl_card, bg=THEME["bg_card"])

        g_grid = tk.Frame(self.frame_gauges, bg=THEME["bg_card"])
        g_grid.pack(fill=tk.X, padx=6, pady=4)

        self.gauges = {}
        gauge_config = [
            ("base",     "J1", "Base",     0, 0),
            ("shoulder", "J2", "Shoulder", 0, 1),
            ("elbow",    "J3", "Elbow",    1, 0),
            ("wrist",    "J4", "Wrist",    1, 1),
        ]
        for key, j_id, name, r, c in gauge_config:
            lim = SERVO_LIMITS[key]
            g = ModernServoGauge(g_grid, key, j_id, name, lim["min"], lim["max"])
            g.grid(row=r, column=c, padx=4, pady=2)
            self.gauges[key] = g

        # Centered Gripper Gauge
        grip_frame = tk.Frame(self.frame_gauges, bg=THEME["bg_card"])
        grip_frame.pack(fill=tk.X, padx=10, pady=(2, 6))

        glim = SERVO_LIMITS["gripper"]
        ggrip = ModernServoGauge(grip_frame, "gripper", "EE", "Gripper", glim["min"], glim["max"])
        ggrip.pack(side=tk.LEFT, padx=(0, 10))
        self.gauges["gripper"] = ggrip

        ap_box = tk.Frame(grip_frame, bg=THEME["bg_card"])
        ap_box.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, pady=10)
        tk.Label(ap_box, text="APERTURE PROGRESSION", font=(FONT_UI, 7, "bold"),
                 bg=THEME["bg_card"], fg=THEME["text_muted"]).pack(anchor="w")

        self._grip_ap_cv = tk.Canvas(ap_box, height=14, bg=THEME["bg_input"], highlightthickness=0)
        self._grip_ap_cv.pack(fill=tk.X, pady=(4, 0))
        self._grip_ap_bar = self._grip_ap_cv.create_rectangle(0, 0, 0, 14, fill=THEME["amber"], outline="")

        # Activate default view mode (Sliders)
        self._switch_ctrl_view("sliders")

        # 2. Presets & Quick Poses
        p_card = self._create_card(parent, "PRESET POSES & SEQUENCES")
        p_card.pack(fill=tk.X, pady=(0, 8))

        poses_row = tk.Frame(p_card, bg=THEME["bg_card"])
        poses_row.pack(fill=tk.X, padx=10, pady=8)

        for pname in ["HOME", "STAND", "SIT"]:
            b = tk.Button(
                poses_row, text=pname, font=(FONT_UI, 8, "bold"),
                bg=THEME["bg_input"], fg=THEME["primary"],
                activebackground=THEME["bg_hover"], activeforeground=THEME["text_bright"],
                bd=0, pady=6, cursor="hand2", relief="flat",
                command=lambda n=pname: self._send_pose(n)
            )
            b.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)
            b.bind("<Enter>", lambda e, w=b: w.configure(bg=THEME["bg_hover"]))
            b.bind("<Leave>", lambda e, w=b: w.configure(bg=THEME["bg_input"]))

        # 3. Manual Command & Terminal Log
        t_card = self._create_card(parent, "SERIAL TERMINAL & LOG")
        t_card.pack(fill=tk.BOTH, expand=True)

        cmd_row = tk.Frame(t_card, bg=THEME["bg_card"])
        cmd_row.pack(fill=tk.X, padx=10, pady=(6, 4))

        self.cmd_var = tk.StringVar()
        cmd_ent = self._styled_entry(cmd_row, self.cmd_var, font=(FONT_MONO, 8))
        cmd_ent.pack(side=tk.LEFT, fill=tk.X, expand=True)
        cmd_ent.bind("<Return>", self._send_manual_cmd)

        send_btn = tk.Button(
            cmd_row, text="SEND", font=(FONT_UI, 8, "bold"),
            bg=THEME["primary_dim"], fg=THEME["text_bright"],
            activebackground=THEME["primary"],
            bd=0, padx=10, pady=4, cursor="hand2", relief="flat",
            command=self._send_manual_cmd
        )
        send_btn.pack(side=tk.RIGHT, padx=(6, 0))

        log_frame = tk.Frame(t_card, bg=THEME["bg_card"])
        log_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=(2, 8))

        sb = ttk.Scrollbar(log_frame, orient="vertical")
        sb.pack(side=tk.RIGHT, fill=tk.Y)

        self.log_txt = tk.Text(log_frame, font=(FONT_MONO, 8), bg=THEME["bg_root"],
                               fg=THEME["text_muted"], bd=0, wrap=tk.WORD,
                               state=tk.DISABLED, yscrollcommand=sb.set,
                               insertbackground=THEME["primary"])
        self.log_txt.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb.config(command=self.log_txt.yview)

        self.log_txt.tag_configure("ok",   foreground=THEME["emerald"])
        self.log_txt.tag_configure("err",  foreground=THEME["rose"])
        self.log_txt.tag_configure("warn", foreground=THEME["amber"])
        self.log_txt.tag_configure("cmd",  foreground=THEME["primary"])
        self.log_txt.tag_configure("info", foreground=THEME["text_muted"])

    # ──────────────────────────────────────────────────────────────────────────
    #  BOTTOM TELEMETRY STATUS BAR
    # ──────────────────────────────────────────────────────────────────────────
    def _build_bottom_statusbar(self):
        bar = tk.Frame(self.root, bg=THEME["bg_header"], height=24,
                       highlightbackground=THEME["border_subtle"], highlightthickness=1)
        bar.pack(fill=tk.X, side=tk.BOTTOM)
        bar.pack_propagate(False)

        self._sb_conn = tk.Label(bar, text="HARDWARE: DISCONNECTED", font=(FONT_MONO, 8),
                                 bg=THEME["bg_header"], fg=THEME["text_muted"])
        self._sb_conn.pack(side=tk.LEFT, padx=12)

        self._sb_fps = tk.Label(bar, text="FPS: 0.0", font=(FONT_MONO, 8),
                                bg=THEME["bg_header"], fg=THEME["primary"])
        self._sb_fps.pack(side=tk.LEFT, padx=8)

        self._sb_tx = tk.Label(bar, text="TX: 0", font=(FONT_MONO, 8),
                               bg=THEME["bg_header"], fg=THEME["text_muted"])
        self._sb_tx.pack(side=tk.LEFT, padx=8)

        self._sb_det = tk.Label(bar, text="TARGET: NO HAND", font=(FONT_MONO, 8),
                                bg=THEME["bg_header"], fg=THEME["text_muted"])
        self._sb_det.pack(side=tk.LEFT, padx=8)

        self._sb_tcp = tk.Label(bar, text="TIP → X:0 Y:0 Z:0 cm", font=(FONT_MONO, 8),
                                bg=THEME["bg_header"], fg=THEME["primary"])
        self._sb_tcp.pack(side=tk.RIGHT, padx=12)

    # ──────────────────────────────────────────────────────────────────────────
    #  UI FACTORY HELPERS
    # ──────────────────────────────────────────────────────────────────────────
    def _create_card(self, parent, title):
        card = tk.Frame(parent, bg=THEME["bg_card"],
                        highlightbackground=THEME["border_card"], highlightthickness=1)
        t_box = tk.Frame(card, bg=THEME["bg_card"])
        t_box.pack(fill=tk.X, padx=12, pady=(8, 6))

        tk.Label(t_box, text=title, font=(FONT_UI, 8, "bold"),
                 bg=THEME["bg_card"], fg=THEME["text_muted"]).pack(side=tk.LEFT)
        tk.Frame(card, bg=THEME["border_subtle"], height=1).pack(fill=tk.X)
        return card

    def _field_title(self, parent, text):
        tk.Label(parent, text=text, font=(FONT_UI, 7, "bold"),
                 bg=THEME["bg_card"], fg=THEME["text_muted"],
                 anchor="w").pack(fill=tk.X, padx=12, pady=(6, 1))

    def _styled_button(self, parent, text, cmd, bg, fg, border=None):
        b = tk.Button(parent, text=text, font=(FONT_UI, 8, "bold"),
                      bg=bg, fg=fg, activebackground=THEME["bg_hover"],
                      activeforeground=fg, bd=0, pady=7, cursor="hand2", relief="flat",
                      command=cmd)
        if border:
            b.configure(highlightbackground=border, highlightthickness=1)
        return b

    def _styled_entry(self, parent, var, font=(FONT_UI, 8)):
        return tk.Entry(parent, textvariable=var, font=font,
                        bg=THEME["bg_input"], fg=THEME["text_bright"],
                        insertbackground=THEME["primary"], bd=0,
                        highlightthickness=1, highlightbackground=THEME["border_subtle"],
                        highlightcolor=THEME["primary"])

    def _on_hand_cv_resize(self, event):
        """Redraw the standby graphic whenever the primary feed canvas is resized."""
        if not self.hand_cam._running:
            self._draw_feed_standby(self.hand_cv, event.width, event.height,
                                    "PRIMARY OPTICAL FEED",
                                    "Initialize webcam to begin real-time hand tracking")

    def _draw_feed_standby(self, canvas, w, h, title, subtitle):
        canvas.delete("all")
        canvas.create_rectangle(0, 0, w, h, fill="#060A12", outline="")

        for x in range(30, w, 40):
            for y in range(30, h, 40):
                canvas.create_oval(x - 1, y - 1, x + 1, y + 1, fill=THEME["bg_input"], outline="")

        cx, cy = w // 2, h // 2
        canvas.create_line(cx - 24, cy, cx + 24, cy, fill=THEME["border_card"], width=1)
        canvas.create_line(cx, cy - 24, cx, cy + 24, fill=THEME["border_card"], width=1)
        canvas.create_oval(cx - 6, cy - 6, cx + 6, cy + 6, outline=THEME["border_card"], width=1)

        canvas.create_text(cx, cy + 28, text=title, font=(FONT_UI, 10, "bold"), fill=THEME["text_muted"])
        canvas.create_text(cx, cy + 46, text=subtitle, font=(FONT_UI, 8), fill=THEME["text_dim"])

    # ──────────────────────────────────────────────────────────────────────────
    #  LOGGING & SYSTEM HEARTBEAT
    # ──────────────────────────────────────────────────────────────────────────
    def _log(self, msg, tag="info"):
        def _do():
            self.log_txt.configure(state=tk.NORMAL)
            ts = time.strftime("%H:%M:%S")
            prefix = {
                "ok":   "[NOMINAL] ",
                "err":  "[ERROR]   ",
                "warn": "[WARN]    ",
                "cmd":  "[TX/CMD]  ",
                "info": "[INFO]    "
            }.get(tag, "[SYS]     ")
            self.log_txt.insert(tk.END, f"{ts} {prefix}{msg}\n", tag)
            self.log_txt.see(tk.END)
            self.log_txt.configure(state=tk.DISABLED)

            line_count = int(self.log_txt.index("end-1c").split(".")[0])
            if line_count > 300:
                self.log_txt.configure(state=tk.NORMAL)
                self.log_txt.delete("1.0", "50.0")
                self.log_txt.configure(state=tk.DISABLED)
        self.root.after(0, _do)

    def _start_heartbeat(self):
        self._heartbeat_pulse()

    def _heartbeat_pulse(self):
        self._pulse_state = not self._pulse_state
        if self.serial_mgr.connected:
            dot_col = THEME["emerald"] if self._pulse_state else THEME["emerald_dim"]
        else:
            dot_col = THEME["rose"] if self._pulse_state else THEME["rose_dim"]
        self._hb_cv.itemconfig(self._hb_dot, fill=dot_col)
        self.root.after(650, self._heartbeat_pulse)

    # ──────────────────────────────────────────────────────────────────────────
    #  HARDWARE CONNECTION CONTROLLER
    # ──────────────────────────────────────────────────────────────────────────
    def _refresh_ports(self):
        ports = SerialManager.list_ports()
        self.port_cb["values"] = ports
        if ports:
            self.port_var.set(ports[0])

    def _toggle_connect(self):
        if self.serial_mgr.connected:
            self.serial_mgr.disconnect()
            self.conn_btn.configure(text="CONNECT HARDWARE", bg=THEME["primary"])
            self._set_pill(self._chip_serial, "UART: DISCONNECTED", THEME["text_muted"], THEME["bg_input"])
            self._sb_conn.configure(text="HARDWARE: DISCONNECTED", fg=THEME["text_muted"])
            self._log("Disconnected from serial link.", "warn")
        else:
            port = self.port_var.get()
            if not port:
                self._log("No serial port specified.", "err")
                return
            res = self.serial_mgr.connect(port, int(self.baud_var.get()))
            if res is True:
                self.conn_btn.configure(text="DISCONNECT HARDWARE", bg=THEME["rose"])
                self._set_pill(self._chip_serial, f"UART: {port}", THEME["emerald"], THEME["emerald_dim"])
                self._sb_conn.configure(text=f"HARDWARE: {port} ONLINE", fg=THEME["emerald"])
                self._log(f"Serial link established: {port} @ {self.baud_var.get()} baud", "ok")
            else:
                self._log(f"Connection failed: {res}", "err")

    # ──────────────────────────────────────────────────────────────────────────
    #  CAMERA STREAM CONTROLLERS
    # ──────────────────────────────────────────────────────────────────────────
    def _toggle_webcam(self):
        if self.hand_cam._running:
            self.hand_cam.close()
            self.cam_btn.configure(text="OPEN WEBCAM", bg=THEME["bg_input"])
            _w = self.hand_cv.winfo_width() or self.CAM_W
            _h = self.hand_cv.winfo_height() or self.CAM_H
            self._draw_feed_standby(self.hand_cv, _w, _h,
                                    "PRIMARY OPTICAL FEED", "Initialize webcam to begin tracking")
            if self.tracking_active:
                self._stop_tracking()
            self._log("Webcam feed terminated.", "warn")
        else:
            src_str = self.webcam_var.get().strip()
            try:
                src = int(src_str)
            except ValueError:
                src = src_str
            self.hand_cam.open(src)
            time.sleep(0.4)
            if self.hand_cam._running:
                self.cam_btn.configure(text="CLOSE WEBCAM", bg=THEME["rose"])
                self._log(f"Webcam initialized successfully: {src}", "ok")
            else:
                self._log(f"Failed to open optical source: {src}", "err")

    def _toggle_esp_cam(self):
        if self.esp_cam._running:
            self.esp_cam.close()
            self.esp_btn.configure(text="CONNECT ESP-CAM", bg=THEME["bg_input"])
            _w = self.esp_cv.winfo_width() or self.ESP_W
            _h = self.esp_cv.winfo_height() or self.ESP_H
            self._draw_feed_standby(self.esp_cv, _w, _h,
                                    "END-EFFECTOR CAMERA", "Stream ready at designated IP")
            self._esp_status_lbl.configure(text="OFFLINE", fg=THEME["text_muted"])
            self._log("ESP32-CAM stream terminated.", "warn")
        else:
            url = self.esp_url_var.get().strip()
            self._log(f"Connecting to ESP32-CAM at {url}...", "info")
            self.esp_cam.open(url)
            t_start = time.time()
            connected = False
            while time.time() - t_start < 1.5:
                if self.esp_cam.get_frame() is not None:
                    connected = True
                    break
                time.sleep(0.1)

            if connected or self.esp_cam._running:
                self.esp_btn.configure(text="DISCONNECT ESP-CAM", bg=THEME["rose"])
                self._esp_status_lbl.configure(text="ONLINE", fg=THEME["emerald"])
                self._log(f"ESP32-CAM feed active: {url}", "ok")
            else:
                self.esp_cam.close()
                self._log(f"Failed to connect to ESP32-CAM at {url}", "err")

    # ──────────────────────────────────────────────────────────────────────────
    #  TRACKING & MOVEMENT CONTROLLER
    # ──────────────────────────────────────────────────────────────────────────
    def _toggle_tracking(self):
        if self.tracking_active:
            self._stop_tracking()
        else:
            self._start_tracking()

    def _start_tracking(self):
        if not self.hand_cam._running:
            self._log("Optical feed required. Open webcam before starting tracking.", "err")
            return

        def _init_model_worker():
            with self._htrack_lock:
                if self.hand_tracker is None:
                    self._log("Compiling MediaPipe Vision Tasks model...", "info")
                    try:
                        self.hand_tracker = HandTracker()
                        self._log("Hand landmark tracking engine nominal.", "ok")
                        self.root.after(0, lambda: self._set_pill(
                            self._chip_model, "AI: READY", THEME["emerald"], THEME["emerald_dim"]))
                    except Exception as e:
                        self._log(f"Model initialization error: {e}", "err")
                        return

            self.tracking_active = True
            if self._det_thread is None or not self._det_thread.is_alive():
                self._det_thread = threading.Thread(target=self._detection_loop, daemon=True)
                self._det_thread.start()

            self.root.after(0, self._on_tracking_started)

        threading.Thread(target=_init_model_worker, daemon=True).start()

    def _on_tracking_started(self):
        self._set_pill(self._chip_tracking, "TRACKING: ACTIVE", THEME["emerald"], THEME["emerald_dim"])
        self.track_btn.configure(text="⏹ STOP TRACKING", bg=THEME["rose"], activebackground=THEME["rose_dim"])
        self._log("Autonomous hand tracking engaged.", "ok")

    def _stop_tracking(self):
        self.tracking_active = False
        self._set_pill(self._chip_tracking, "TRACKING: OFF", THEME["text_muted"], THEME["bg_input"])
        self.track_btn.configure(text="▶ START TRACKING", bg=THEME["emerald"], activebackground=THEME["emerald_dim"])
        self._sb_det.configure(text="TARGET: NO HAND", fg=THEME["text_muted"])
        self._log("Tracking halted. Controller in manual standby.", "warn")

    def _detection_loop(self):
        while True:
            if not self.tracking_active:
                time.sleep(0.04)
                continue
            frame = self.hand_cam.get_frame()
            if frame is None:
                time.sleep(0.03)
                continue
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            with self._htrack_lock:
                if self.hand_tracker is None:
                    time.sleep(0.03)
                    continue
                try:
                    result = self.hand_tracker.process(rgb)
                except Exception:
                    time.sleep(0.03)
                    continue
            with self._det_lock:
                self._det_result = result

    # ──────────────────────────────────────────────────────────────────────────
    #  SAFETY & POSES
    # ──────────────────────────────────────────────────────────────────────────
    def _emergency_stop(self):
        self._stop_tracking()
        self.serial_mgr.send("stop")
        self._log("EMERGENCY STOP EXECUTED. Transmission halted.", "err")

    def _switch_ctrl_view(self, mode):
        self._ctrl_view_mode = mode
        tabs = [
            (self.btn_view_sliders, "sliders"),
            (self.btn_view_gauges,  "gauges"),
            (self.btn_view_both,    "both")
        ]
        for btn, m in tabs:
            if m == mode:
                btn.configure(bg=THEME["primary_dim"], fg=THEME["text_bright"])
            else:
                btn.configure(bg=THEME["bg_input"], fg=THEME["text_muted"])

        if mode == "sliders":
            self.frame_gauges.pack_forget()
            self.frame_sliders.pack(fill=tk.X, padx=8, pady=(4, 6))
        elif mode == "gauges":
            self.frame_sliders.pack_forget()
            self.frame_gauges.pack(fill=tk.X, padx=6, pady=4)
        elif mode == "both":
            self.frame_sliders.pack(fill=tk.X, padx=8, pady=(4, 6))
            self.frame_gauges.pack(fill=tk.X, padx=6, pady=4)

    def _on_slider_moved(self, joint, val_str):
        if self._updating_sliders_internal:
            return
        val = int(round(float(val_str)))
        lim = SERVO_LIMITS[joint]
        val = int(np.clip(val, lim["min"], lim["max"]))

        if joint in self.slider_vars:
            self.slider_vars[joint].set(val)
        if joint in self.slider_badges:
            self.slider_badges[joint].configure(text=f"{val}°")

        self.smooth[joint] = float(val)

        if joint in self.gauges:
            self.gauges[joint].update_val(val, active=self.tracking_active)

        self.kin_view.render_pose(self.smooth)
        self._update_telemetry_views()

        if self.live_stream_var and self.live_stream_var.get() and self.serial_mgr.connected:
            self._send_joint(joint, val)

    def _on_slider_release(self, joint):
        if self._updating_sliders_internal:
            return
        val = int(round(self.slider_vars[joint].get()))
        self.smooth[joint] = float(val)
        if joint in self.gauges:
            self.gauges[joint].update_val(val, active=self.tracking_active)
        self.kin_view.render_pose(self.smooth)
        self._update_telemetry_views()

        if self.live_stream_var and self.live_stream_var.get() and self.serial_mgr.connected:
            self._send_joint(joint, val)

    def _step_slider(self, joint, delta):
        cur = self.slider_vars[joint].get()
        lim = SERVO_LIMITS[joint]
        new_val = int(np.clip(cur + delta, lim["min"], lim["max"]))
        self.slider_vars[joint].set(new_val)
        self._on_slider_moved(joint, new_val)
        self._on_slider_release(joint)

    def _sync_sliders_from_smooth(self):
        self._updating_sliders_internal = True
        for j in JOINT_ORDER:
            val = int(round(self.smooth[j]))
            if j in self.slider_vars:
                self.slider_vars[j].set(val)
            if j in self.slider_badges:
                self.slider_badges[j].configure(text=f"{val}°")
        self._updating_sliders_internal = False

    def _execute_slider_angles(self):
        for j in JOINT_ORDER:
            val = int(round(self.slider_vars[j].get()))
            self._send_joint(j, val)
        b = int(self.slider_vars["base"].get())
        s = int(self.slider_vars["shoulder"].get())
        e = int(self.slider_vars["elbow"].get())
        w = int(self.slider_vars["wrist"].get())
        g = int(self.slider_vars["gripper"].get())
        self._log(f"Slider Angles Dispatched -> B:{b}° S:{s}° E:{e}° W:{w}° G:{g}°", "cmd")

    def _reset_sliders_home(self):
        self._send_pose("HOME")

    def _update_telemetry_views(self):
        s0_i = int(round(self.smooth["base"]))
        s1_i = int(round(self.smooth["shoulder"]))
        s2_i = int(round(self.smooth["elbow"]))
        s3_i = int(round(self.smooth["wrist"]))
        g_i  = int(round(self.smooth["gripper"]))

        fk_stat = kinematics.fk(s0_i, s1_i, s2_i, s3_i, g_i)
        coll_str = "⚠ COLLISION" if fk_stat.get("collision", False) else "● OK"
        self._sb_tcp.configure(
            text=f"TIP → X:{fk_stat['x']*100:.1f} Y:{fk_stat['y']*100:.1f} Z:{fk_stat['z']*100:.1f} cm | {coll_str}"
        )

        gfrac = self.smooth["gripper"] / float(SERVO_LIMITS["gripper"]["max"])
        bar_w = self._grip_ap_cv.winfo_width() or 180
        self._grip_ap_cv.coords(self._grip_ap_bar, 0, 0, bar_w * gfrac, 14)

        if not self.tracking_active:
            self._sb_det.configure(
                fg=THEME["primary"],
                text=f"MANUAL: B:{s0_i}° S:{s1_i}° E:{s2_i}° W:{s3_i}° G:{g_i}°"
            )

    def _send_pose(self, name):
        angles = POSES[name]
        self.serial_mgr.send(name.lower())
        self.serial_mgr.sync_pose(name)
        self._log(f"Pose Dispatched -> {name} {angles}", "cmd")
        for i, j in enumerate(JOINT_ORDER):
            self.smooth[j] = float(angles[i])
            self._throttle[j] = angles[i]
            if j in self.gauges:
                self.gauges[j].update_val(angles[i], self.tracking_active)
        self.kin_view.render_pose(angles)
        self._sync_sliders_from_smooth()
        self._update_telemetry_views()

    def _send_joint(self, joint, angle):
        angle = int(np.clip(angle, SERVO_LIMITS[joint]["min"], SERVO_LIMITS[joint]["max"]))
        if abs(angle - self._throttle.get(joint, -9999)) < 2:
            return
        self._throttle[joint] = angle
        self.serial_mgr.set_joint_target(joint, angle)

    def _send_manual_cmd(self, event=None):
        cmd = self.cmd_var.get().strip()
        if cmd:
            self.serial_mgr.send(cmd)
            self._log(f"Manual Command: {cmd}", "cmd")
            self.cmd_var.set("")

    # ──────────────────────────────────────────────────────────────────────────
    #  OPTICAL HUD OVERLAY
    # ──────────────────────────────────────────────────────────────────────────
    def _render_hud(self, img_rgb, detected):
        h, w = img_rgb.shape[:2]

        status_text = "TRACKING LOCKED" if detected else ("STANDBY" if not self.tracking_active else "SEEKING HAND")
        status_col  = (16, 185, 129) if detected else ((245, 158, 11) if self.tracking_active else (100, 116, 139))

        cv2.rectangle(img_rgb, (16, 16), (200, 44), (10, 14, 23), -1)
        cv2.rectangle(img_rgb, (16, 16), (200, 44), (37, 52, 82), 1, cv2.LINE_AA)
        cv2.circle(img_rgb, (30, 30), 4, status_col, -1, cv2.LINE_AA)
        cv2.putText(img_rgb, status_text, (42, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (248, 250, 252), 1, cv2.LINE_AA)

        info_text = f"{self._fps:.1f} FPS · {w}x{h}"
        cv2.rectangle(img_rgb, (w - 160, 16), (w - 16, 44), (10, 14, 23), -1)
        cv2.rectangle(img_rgb, (w - 160, 16), (w - 16, 44), (37, 52, 82), 1, cv2.LINE_AA)
        cv2.putText(img_rgb, info_text, (w - 148, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (148, 163, 184), 1, cv2.LINE_AA)

        cx, cy = w // 2, h // 2
        cv2.line(img_rgb, (cx - 16, cy), (cx + 16, cy), (56, 189, 248), 1, cv2.LINE_AA)
        cv2.line(img_rgb, (cx, cy - 16), (cx, cy + 16), (56, 189, 248), 1, cv2.LINE_AA)
        cv2.circle(img_rgb, (cx, cy), 3, (56, 189, 248), 1, cv2.LINE_AA)

        return img_rgb

    # ──────────────────────────────────────────────────────────────────────────
    #  MAIN RENDER LOOP
    # ──────────────────────────────────────────────────────────────────────────
    def _start_loop(self):
        self.root.after(33, self._main_render_loop)

    def _main_render_loop(self):
        self._fps_count += 1
        now = time.time()
        if now - self._fps_ts >= 1.0:
            self._fps = self._fps_count / (now - self._fps_ts)
            self._fps_ts = now
            self._fps_count = 0
            self._sb_fps.configure(text=f"FPS: {self._fps:.1f}")
            self._sb_tx.configure(text=f"TX: {self.serial_mgr.tx_count}")

        self._render_hand_camera()
        self._render_esp_camera()
        self.root.after(33, self._main_render_loop)

    def _render_hand_camera(self):
        frame = self.hand_cam.get_frame()
        if frame is None:
            return

        # Mirror horizontally (flip on vertical axis) — natural selfie/webcam view
        frame = cv2.flip(frame, 1)

        with self._det_lock:
            result = self._det_result

        display = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        h, w = display.shape[:2]

        if result is not None:
            with self._htrack_lock:
                if self.hand_tracker:
                    display = self.hand_tracker.draw_skeleton(display.copy(), result)

        detected = (result is not None and self.hand_tracker is not None
                    and self.hand_tracker.has_hand(result))

        display = self._render_hud(display, detected)

        if self.tracking_active and detected:
            with self._htrack_lock:
                angles = self.hand_tracker.get_angles(result, w, h) if self.hand_tracker else None

            if angles:
                # Exponential moving average filter
                for j in JOINT_ORDER:
                    self.smooth[j] = self.ALPHA * angles[j] + (1 - self.ALPHA) * self.smooth[j]

                hz = self.rate_var.get()
                now = time.time()
                for j in JOINT_ORDER:
                    if now - self._last_t.get(j, 0) >= 1.0 / hz:
                        self._send_joint(j, int(round(self.smooth[j])))
                        self._last_t[j] = now

                for j in JOINT_ORDER:
                    val = int(round(self.smooth[j]))
                    if j in self.gauges:
                        self.gauges[j].update_val(val, True)

                # Keep interactive sliders synchronized with tracked hand
                self._sync_sliders_from_smooth()

                # Update 2D/3D Forward Kinematics Digital Twin & Telemetry
                self.kin_view.render_pose(self.smooth)
                self._update_telemetry_views()

                s0_i = int(self.smooth["base"])
                s1_i = int(self.smooth["shoulder"])
                s2_i = int(self.smooth["elbow"])
                s3_i = int(self.smooth["wrist"])
                g_i  = int(self.smooth["gripper"])

                self._sb_det.configure(
                    fg=THEME["emerald"],
                    text=f"TARGET: LOCKED  "
                         f"B:{s0_i}° "
                         f"S:{s1_i}° "
                         f"E:{s2_i}° "
                         f"W:{s3_i}° "
                         f"G:{g_i}°"
                )
        elif self.tracking_active and not detected:
            self._sb_det.configure(fg=THEME["amber"], text="TARGET: SEARCHING (Bring hand into frame)")
            for j in JOINT_ORDER:
                self.gauges[j].update_val(int(round(self.smooth[j])), False)

        self._frame_to_canvas(self.hand_cv, display)

    # ──────────────────────────────────────────────────────────────────────────
    #  SHARED: ASPECT-RATIO-PRESERVING FRAME COMPOSITOR
    # ──────────────────────────────────────────────────────────────────────────
    def _frame_to_canvas(self, canvas, rgb_array):
        """Scale rgb_array to fit canvas while preserving aspect ratio.
        The image is centred; unused regions stay black (letterbox / pillarbox)."""
        cw = canvas.winfo_width()  or canvas.winfo_reqwidth()  or 1
        ch = canvas.winfo_height() or canvas.winfo_reqheight() or 1
        fh, fw = rgb_array.shape[:2]

        # Compute scale that fits the frame inside the canvas
        scale = min(cw / fw, ch / fh)
        nw = max(1, int(fw * scale))
        nh = max(1, int(fh * scale))

        # Resize keeping aspect ratio
        img = Image.fromarray(rgb_array).resize((nw, nh), Image.BILINEAR)

        # Black canvas background (already black, but re-clear anyway)
        canvas.delete("all")
        canvas.create_rectangle(0, 0, cw, ch, fill="#060A12", outline="")

        # Place centred
        ox = (cw - nw) // 2
        oy = (ch - nh) // 2
        photo = ImageTk.PhotoImage(img)
        canvas.create_image(ox, oy, anchor="nw", image=photo)
        canvas._photo = photo

    def _render_esp_camera(self):
        frame = self.esp_cam.get_frame()
        if frame is None:
            return
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        self._frame_to_canvas(self.esp_cv, rgb)

    # ──────────────────────────────────────────────────────────────────────────
    #  APPLICATION LIFECYCLE
    # ──────────────────────────────────────────────────────────────────────────
    def run(self):
        self._log("AERO·ARM INDUSTRIAL SUITE INITIALIZED", "ok")
        self._log("Calibrated Kinematics & Collision Engine Nominal.", "info")
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.mainloop()

    def _on_close(self):
        self.tracking_active = False
        self.hand_cam.close()
        self.esp_cam.close()
        self.serial_mgr.disconnect()
        with self._htrack_lock:
            if self.hand_tracker:
                try:
                    self.hand_tracker.close()
                except Exception:
                    pass
        self.root.destroy()


# ══════════════════════════════════════════════════════════════════════════════
if __name__ == "__main__":
    RoboticArmGUI().run()
