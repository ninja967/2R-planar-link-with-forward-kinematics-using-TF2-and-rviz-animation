#!/usr/bin/env python3
"""
⚡ Calibrated Inverse Kinematics (IK) Test & Calibration Suite
============================================================
Give Cartesian coordinates (X, Y, Z in cm) and End-Effector Pitch
to compute the exact required hardware servo angles (s0, s1, s2, s3, s4)
with real-time forward-kinematics parity verification, digital twin rendering,
collision detection, and optional ESP32 serial dispatch.
"""

import sys
import os
import math
import tkinter as tk
from tkinter import ttk
import numpy as np

# Ensure kinematics.py from the same directory is importable
CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
if CURRENT_DIR not in sys.path:
    sys.path.insert(0, CURRENT_DIR)

import kinematics

# Optional serial for hardware testing
try:
    import serial
    import serial.tools.list_ports
    HAS_SERIAL = True
except ImportError:
    HAS_SERIAL = False


THEME = {
    "bg_root":       "#0A0E17",
    "bg_card":       "#111726",
    "bg_header":     "#151E31",
    "bg_input":      "#192338",
    "bg_hover":      "#222F4C",
    "border_card":   "#253452",
    "border_subtle": "#1E2A42",
    "primary":       "#38BDF8",   # Electric Sky
    "primary_dim":   "#0284C7",
    "emerald":       "#10B981",   # Nominal / Success
    "amber":         "#F59E0B",   # Warning / Collision
    "rose":          "#EF4444",   # Error / Unreachable
    "indigo":        "#818CF8",
    "text_bright":   "#F8FAFC",
    "text_regular":  "#CBD5E1",
    "text_muted":    "#64748B",
    "text_dim":      "#334155",
}

FONT_UI   = "Ubuntu" if "Ubuntu" in ("Ubuntu",) else "Helvetica"
FONT_MONO = "Ubuntu Mono" if "Ubuntu Mono" in ("Ubuntu Mono",) else "Courier"


class InverseKinematicsUI:
    def __init__(self, root):
        self.root = root
        self.root.title("🦾 Robotic Arm · Inverse Kinematics (IK) Studio")
        self.root.geometry("1100x760")
        self.root.minsize(1000, 680)
        self.root.configure(bg=THEME["bg_root"])

        self.ser = None
        self._updating = False

        # Target Cartesian coordinates in centimeters
        # Defaults to calibrated HOME position (X=0.0, Y=-15.8, Z=22.0, Pitch=220°)
        self.x_var = tk.DoubleVar(value=0.0)
        self.y_var = tk.DoubleVar(value=-15.8)
        self.z_var = tk.DoubleVar(value=22.0)
        self.pitch_var = tk.DoubleVar(value=220.0)
        self.gripper_var = tk.DoubleVar(value=65.0)
        self.auto_pitch_var = tk.BooleanVar(value=False)

        # Computed solutions
        self.solutions = []
        self.selected_sol_idx = 0

        self._build_style()
        self._build_ui()
        self.solve_ik()

    def _build_style(self):
        s = ttk.Style(self.root)
        s.theme_use("clam")
        s.configure("TScale",
                    background=THEME["bg_card"],
                    troughcolor=THEME["bg_input"],
                    sliderthickness=12,
                    sliderrelief="flat")
        s.configure("TCombobox",
                    fieldbackground=THEME["bg_input"],
                    background=THEME["bg_input"],
                    foreground=THEME["text_bright"],
                    bordercolor=THEME["border_subtle"])

    def _build_ui(self):
        # 1. Top Navbar
        nav = tk.Frame(self.root, bg=THEME["bg_header"], height=48,
                       highlightbackground=THEME["border_card"], highlightthickness=1)
        nav.pack(fill=tk.X, side=tk.TOP)
        nav.pack_propagate(False)

        brand = tk.Frame(nav, bg=THEME["bg_header"])
        brand.pack(side=tk.LEFT, padx=16, pady=8)
        tk.Label(brand, text="AERO·ARM", font=(FONT_UI, 12, "bold"),
                 bg=THEME["bg_header"], fg=THEME["primary"]).pack(side=tk.LEFT)
        tk.Label(brand, text="  INVERSE KINEMATICS SOLVER & VERIFIER",
                 font=(FONT_UI, 8), bg=THEME["bg_header"], fg=THEME["text_muted"]).pack(side=tk.LEFT, pady=(3, 0))

        # Hardware connection row in nav
        self._build_serial_bar(nav)

        # 2. Main Content Layout
        body = tk.Frame(self.root, bg=THEME["bg_root"])
        body.pack(fill=tk.BOTH, expand=True, padx=12, pady=10)

        # Left Column: Cartesian Inputs & Presets (Width: 440px)
        left_col = tk.Frame(body, bg=THEME["bg_root"], width=440)
        left_col.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10))
        left_col.pack_propagate(False)

        self._build_cartesian_inputs(left_col)
        self._build_preset_targets(left_col)
        self._build_ik_solutions_card(left_col)

        # Right Column: Visualizer Canvas & Angle Readout
        right_col = tk.Frame(body, bg=THEME["bg_root"])
        right_col.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        self._build_twin_canvas(right_col)
        self._build_telemetry_footer(right_col)

    def _build_serial_bar(self, parent):
        s_frame = tk.Frame(parent, bg=THEME["bg_header"])
        s_frame.pack(side=tk.RIGHT, padx=16, pady=6)

        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(s_frame, textvariable=self.port_var, width=12, font=(FONT_MONO, 8))
        self.port_cb.pack(side=tk.LEFT, padx=4)

        tk.Button(s_frame, text="⟳", font=(FONT_UI, 8, "bold"), bg=THEME["bg_input"],
                  fg=THEME["primary"], bd=0, padx=6, pady=2, cursor="hand2",
                  command=self.refresh_ports).pack(side=tk.LEFT, padx=2)

        self.btn_conn = tk.Button(s_frame, text="CONNECT", font=(FONT_UI, 8, "bold"),
                                  bg=THEME["primary_dim"], fg=THEME["text_bright"],
                                  bd=0, padx=8, pady=2, cursor="hand2",
                                  command=self.toggle_serial)
        self.btn_conn.pack(side=tk.LEFT, padx=4)

        self.lbl_conn_status = tk.Label(s_frame, text="● OFFLINE", font=(FONT_MONO, 8, "bold"),
                                        bg=THEME["bg_header"], fg=THEME["text_muted"])
        self.lbl_conn_status.pack(side=tk.LEFT, padx=6)
        self.refresh_ports()

    def refresh_ports(self):
        if not HAS_SERIAL:
            self.port_cb["values"] = ["No pyserial"]
            return
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_cb["values"] = ports
        if ports:
            self.port_var.set(ports[0])

    def toggle_serial(self):
        if not HAS_SERIAL:
            return
        if self.ser and self.ser.is_open:
            self.ser.close()
            self.ser = None
            self.btn_conn.configure(text="CONNECT", bg=THEME["primary_dim"])
            self.lbl_conn_status.configure(text="● OFFLINE", fg=THEME["text_muted"])
            return

        port = self.port_var.get().strip()
        if not port:
            return
        try:
            self.ser = serial.Serial(port, 115200, timeout=1)
            self.btn_conn.configure(text="DISCONNECT", bg=THEME["amber"])
            self.lbl_conn_status.configure(text="● CONNECTED", fg=THEME["emerald"])
        except Exception as e:
            self.lbl_conn_status.configure(text=f"● FAIL: {str(e)[:15]}", fg=THEME["rose"])

    def _build_cartesian_inputs(self, parent):
        card = tk.Frame(parent, bg=THEME["bg_card"],
                        highlightbackground=THEME["border_card"], highlightthickness=1)
        card.pack(fill=tk.X, pady=(0, 8))

        # Card Title
        thdr = tk.Frame(card, bg=THEME["bg_card"])
        thdr.pack(fill=tk.X, padx=12, pady=(8, 4))
        tk.Label(thdr, text="TARGET CARTESIAN COORDINATES", font=(FONT_UI, 8, "bold"),
                 bg=THEME["bg_card"], fg=THEME["text_muted"]).pack(side=tk.LEFT)
        tk.Frame(card, bg=THEME["border_subtle"], height=1).pack(fill=tk.X)

        fields = [
            ("X AXIS (LATERAL / SWIVEL)", self.x_var, -45.0, 45.0, "cm", THEME["primary"]),
            ("Y AXIS (FORWARD REACH)",    self.y_var, -50.0, 50.0, "cm", THEME["primary_dim"]),
            ("Z AXIS (VERTICAL HEIGHT)",  self.z_var,  -5.0, 60.0, "cm", THEME["emerald"]),
            ("TOOL PITCH ANGLE (ϕ)",      self.pitch_var, -90.0, 270.0, "°", THEME["indigo"]),
            ("GRIPPER APERTURE",          self.gripper_var, 0.0, 65.0, "°", THEME["amber"]),
        ]

        self.coord_entries = {}
        for title, var, min_v, max_v, unit, col in fields:
            f_box = tk.Frame(card, bg=THEME["bg_card"])
            f_box.pack(fill=tk.X, padx=12, pady=(4, 2))

            h_row = tk.Frame(f_box, bg=THEME["bg_card"])
            h_row.pack(fill=tk.X)
            tk.Label(h_row, text=title, font=(FONT_UI, 7, "bold"),
                     bg=THEME["bg_card"], fg=col).pack(side=tk.LEFT)

            # Direct numeric entry
            ent = tk.Entry(h_row, font=(FONT_MONO, 8, "bold"), width=7,
                           bg=THEME["bg_input"], fg=THEME["text_bright"],
                           insertbackground=THEME["primary"], bd=0, justify="right",
                           highlightbackground=THEME["border_subtle"], highlightthickness=1)
            ent.pack(side=tk.RIGHT)
            ent.insert(0, f"{var.get():.1f}")
            ent.bind("<Return>", lambda e, v=var, en=ent: self._on_entry_commit(v, en))
            ent.bind("<FocusOut>", lambda e, v=var, en=ent: self._on_entry_commit(v, en))
            self.coord_entries[title] = ent

            tk.Label(h_row, text=unit, font=(FONT_MONO, 7),
                     bg=THEME["bg_card"], fg=THEME["text_muted"]).pack(side=tk.RIGHT, padx=(0, 4))

            # Continuous slider
            scale = ttk.Scale(f_box, from_=min_v, to=max_v, variable=var, orient="horizontal",
                              command=lambda v, vr=var, en=ent: self._on_slider_change(vr, en, v))
            scale.pack(fill=tk.X, pady=(1, 2))

        # Auto-Pitch checkbox
        ap_frame = tk.Frame(card, bg=THEME["bg_card"])
        ap_frame.pack(fill=tk.X, padx=12, pady=(2, 8))
        cb = tk.Checkbutton(
            ap_frame, text="⚡ AUTO-SOLVE PITCH (Sweeps optimal pitch if current is unreachable)",
            variable=self.auto_pitch_var, font=(FONT_UI, 7, "bold"),
            bg=THEME["bg_card"], fg=THEME["text_regular"], selectcolor=THEME["bg_input"],
            activebackground=THEME["bg_card"], bd=0, highlightthickness=0,
            command=self.solve_ik
        )
        cb.pack(side=tk.LEFT)

    def _build_preset_targets(self, parent):
        card = tk.Frame(parent, bg=THEME["bg_card"],
                        highlightbackground=THEME["border_card"], highlightthickness=1)
        card.pack(fill=tk.X, pady=(0, 8))

        thdr = tk.Frame(card, bg=THEME["bg_card"])
        thdr.pack(fill=tk.X, padx=12, pady=(6, 4))
        tk.Label(thdr, text="HARDWARE BENCHMARK TARGETS", font=(FONT_UI, 8, "bold"),
                 bg=THEME["bg_card"], fg=THEME["text_muted"]).pack(side=tk.LEFT)
        tk.Frame(card, bg=THEME["border_subtle"], height=1).pack(fill=tk.X)

        p_row = tk.Frame(card, bg=THEME["bg_card"])
        p_row.pack(fill=tk.X, padx=10, pady=8)

        presets = [
            ("HOME POSE",   0.0, -15.8, 22.0, 220.0, 65.0),
            ("STAND HIGH",  0.0, -19.9, 42.4, 185.0,  0.0),
            ("SIT DESK",    0.0, -35.9,  2.9, 175.0, 65.0),
            ("FRONT REACH", 0.0, -42.0, 15.0, 180.0, 30.0),
        ]
        for name, x, y, z, pit, grp in presets:
            btn = tk.Button(
                p_row, text=name, font=(FONT_UI, 7, "bold"),
                bg=THEME["bg_input"], fg=THEME["primary"],
                activebackground=THEME["bg_hover"], activeforeground=THEME["text_bright"],
                bd=0, pady=5, cursor="hand2", relief="flat",
                command=lambda xx=x, yy=y, zz=z, pp=pit, gg=grp: self._apply_target(xx, yy, zz, pp, gg)
            )
            btn.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)

    def _build_ik_solutions_card(self, parent):
        self.sol_card = tk.Frame(parent, bg=THEME["bg_card"],
                                 highlightbackground=THEME["border_card"], highlightthickness=1)
        self.sol_card.pack(fill=tk.BOTH, expand=True)

        thdr = tk.Frame(self.sol_card, bg=THEME["bg_card"])
        thdr.pack(fill=tk.X, padx=12, pady=(6, 4))
        tk.Label(thdr, text="COMPUTED HARDWARE SERVO ANGLES", font=(FONT_UI, 8, "bold"),
                 bg=THEME["bg_card"], fg=THEME["text_muted"]).pack(side=tk.LEFT)

        self.sol_badge = tk.Label(thdr, text="SOLVING...", font=(FONT_MONO, 7, "bold"),
                                  bg=THEME["bg_input"], fg=THEME["emerald"], padx=6, pady=1)
        self.sol_badge.pack(side=tk.RIGHT)
        tk.Frame(self.sol_card, bg=THEME["border_subtle"], height=1).pack(fill=tk.X)

        # Servo Angles Output Grid
        self.angle_grid = tk.Frame(self.sol_card, bg=THEME["bg_card"])
        self.angle_grid.pack(fill=tk.X, padx=10, pady=8)

        self.angle_badges = {}
        joints = [
            ("s0", "J1 · BASE YAW",       "20°–180°", THEME["primary"]),
            ("s1", "J2 · SHOULDER PITCH", "0°–120°",  THEME["primary_dim"]),
            ("s2", "J3 · ELBOW PITCH",    "0°–155°",  THEME["emerald"]),
            ("s3", "J4 · WRIST PITCH",    "0°–160°",  THEME["indigo"]),
            ("s4", "EE · CLAW APERTURE",  "0°–65°",   THEME["amber"]),
        ]
        for key, name, limit, col in joints:
            box = tk.Frame(self.angle_grid, bg=THEME["bg_input"],
                           highlightbackground=THEME["border_subtle"], highlightthickness=1)
            box.pack(fill=tk.X, pady=2)

            tk.Label(box, text=name, font=(FONT_UI, 7, "bold"),
                     fg=col, bg=THEME["bg_input"], padx=6, pady=4).pack(side=tk.LEFT)
            tk.Label(box, text=f"[{limit}]", font=(FONT_MONO, 7),
                     fg=THEME["text_muted"], bg=THEME["bg_input"]).pack(side=tk.LEFT)

            b_val = tk.Label(box, text="--°", font=(FONT_MONO, 10, "bold"),
                             fg=THEME["text_bright"], bg=THEME["bg_input"], padx=8)
            b_val.pack(side=tk.RIGHT)
            self.angle_badges[key] = b_val

        # Verification check and dispatch
        act_box = tk.Frame(self.sol_card, bg=THEME["bg_card"])
        act_box.pack(fill=tk.X, padx=10, pady=(6, 8))

        self.lbl_verify = tk.Label(act_box, text="VERIFICATION: OK", font=(FONT_MONO, 7),
                                   bg=THEME["bg_card"], fg=THEME["emerald"])
        self.lbl_verify.pack(side=tk.LEFT)

        self.btn_dispatch = tk.Button(
            act_box, text="⚡ DISPATCH TO ROBOT", font=(FONT_UI, 8, "bold"),
            bg=THEME["primary_dim"], fg=THEME["text_bright"],
            activebackground=THEME["primary"], activeforeground=THEME["text_bright"],
            bd=0, padx=12, pady=4, cursor="hand2", relief="flat",
            command=self.dispatch_angles
        )
        self.btn_dispatch.pack(side=tk.RIGHT)

    def _build_twin_canvas(self, parent):
        c_card = tk.Frame(parent, bg=THEME["bg_card"],
                          highlightbackground=THEME["border_card"], highlightthickness=1)
        c_card.pack(fill=tk.BOTH, expand=True, pady=(0, 8))

        thdr = tk.Frame(c_card, bg=THEME["bg_card"])
        thdr.pack(fill=tk.X, padx=12, pady=(6, 4))
        tk.Label(thdr, text="CALIBRATED KINEMATIC TWIN & TARGET TRACKER", font=(FONT_UI, 8, "bold"),
                 bg=THEME["bg_card"], fg=THEME["text_muted"]).pack(side=tk.LEFT)

        self.lbl_canvas_coords = tk.Label(thdr, text="TARGET: X:0 Y:0 Z:0", font=(FONT_MONO, 7),
                                          bg=THEME["bg_card"], fg=THEME["primary"])
        self.lbl_canvas_coords.pack(side=tk.RIGHT)
        tk.Frame(c_card, bg=THEME["border_subtle"], height=1).pack(fill=tk.X)

        self.canvas_w = 600
        self.canvas_h = 440
        self.canvas = tk.Canvas(c_card, width=self.canvas_w, height=self.canvas_h,
                                bg="#060A12", highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True)

    def _build_telemetry_footer(self, parent):
        bar = tk.Frame(parent, bg=THEME["bg_card"], height=40,
                       highlightbackground=THEME["border_card"], highlightthickness=1)
        bar.pack(fill=tk.X)

        self.lbl_ik_status = tk.Label(
            bar, text="IK ENGINE: READY", font=(FONT_MONO, 8, "bold"),
            bg=THEME["bg_card"], fg=THEME["emerald"], padx=12, pady=8
        )
        self.lbl_ik_status.pack(side=tk.LEFT)

        self.lbl_reach_radial = tk.Label(
            bar, text="RADIAL DISTANCE (R): 0.0 cm", font=(FONT_MONO, 8),
            bg=THEME["bg_card"], fg=THEME["text_muted"], padx=12
        )
        self.lbl_reach_radial.pack(side=tk.RIGHT)

    def _on_slider_change(self, var, entry_widget, val_str):
        if self._updating:
            return
        val = float(val_str)
        entry_widget.delete(0, tk.END)
        entry_widget.insert(0, f"{val:.1f}")
        self.solve_ik()

    def _on_entry_commit(self, var, entry_widget):
        try:
            val = float(entry_widget.get().strip())
            var.set(val)
            self.solve_ik()
        except ValueError:
            entry_widget.delete(0, tk.END)
            entry_widget.insert(0, f"{var.get():.1f}")

    def _apply_target(self, x, y, z, pitch, gripper):
        self._updating = True
        self.x_var.set(x)
        self.y_var.set(y)
        self.z_var.set(z)
        self.pitch_var.set(pitch)
        self.gripper_var.set(gripper)

        for k, v in [
            ("X AXIS (LATERAL / SWIVEL)", x),
            ("Y AXIS (FORWARD REACH)", y),
            ("Z AXIS (VERTICAL HEIGHT)", z),
            ("TOOL PITCH ANGLE (ϕ)", pitch),
            ("GRIPPER APERTURE", gripper),
        ]:
            if k in self.coord_entries:
                self.coord_entries[k].delete(0, tk.END)
                self.coord_entries[k].insert(0, f"{v:.1f}")

        self._updating = False
        self.solve_ik()

    def solve_ik(self):
        x_m = self.x_var.get() / 100.0
        y_m = self.y_var.get() / 100.0
        z_m = self.z_var.get() / 100.0
        pitch = self.pitch_var.get()
        gripper = self.gripper_var.get()

        r_cm = math.sqrt(self.x_var.get()**2 + self.y_var.get()**2)
        self.lbl_reach_radial.configure(text=f"RADIAL REACH: {r_cm:.1f} cm (Max: 50.0 cm)")

        # Current servo estimate for cost minimization
        current_servos = (
            90.0,
            float(self.angle_badges["s1"].cget("text").replace("°", "").replace("--", "0")),
            float(self.angle_badges["s2"].cget("text").replace("°", "").replace("--", "155")),
            float(self.angle_badges["s3"].cget("text").replace("°", "").replace("--", "140")),
        )

        sols = kinematics.ik(x_m, y_m, z_m, pitch, gripper)

        # Auto pitch sweep if current pitch has no solution and auto-pitch is checked
        if len(sols) == 0 and self.auto_pitch_var.get():
            for p_cand in range(0, 360, 5):
                sols_cand = kinematics.ik(x_m, y_m, z_m, p_cand, gripper)
                if len(sols_cand) > 0:
                    pitch = float(p_cand)
                    self.pitch_var.set(pitch)
                    if "TOOL PITCH ANGLE (ϕ)" in self.coord_entries:
                        self.coord_entries["TOOL PITCH ANGLE (ϕ)"].delete(0, tk.END)
                        self.coord_entries["TOOL PITCH ANGLE (ϕ)"].insert(0, f"{pitch:.1f}")
                    sols = sols_cand
                    break

        if len(sols) == 0:
            self.sol_badge.configure(text="⚠ UNREACHABLE", fg=THEME["rose"])
            self.lbl_ik_status.configure(text="IK ENGINE: TARGET OUT OF REACH / EXCEEDS PHYSICAL LIMITS", fg=THEME["rose"])
            self.lbl_verify.configure(text="VERIFICATION: NO SOLUTION", fg=THEME["rose"])
            for k in ["s0", "s1", "s2", "s3", "s4"]:
                self.angle_badges[k].configure(text="--°", fg=THEME["text_muted"])
            self.draw_canvas(None)
            return

        best = kinematics.best_solution(x_m, y_m, z_m, pitch, current_servos, gripper)
        if best is None:
            best = sols[0]

        s0, s1, s2, s3 = best["s0"], best["s1"], best["s2"], best["s3"]
        collision = best.get("collision", False)

        # Update angle badges
        self.angle_badges["s0"].configure(text=f"{int(round(s0))}°", fg=THEME["primary"])
        self.angle_badges["s1"].configure(text=f"{int(round(s1))}°", fg=THEME["primary_dim"])
        self.angle_badges["s2"].configure(text=f"{int(round(s2))}°", fg=THEME["emerald"])
        self.angle_badges["s3"].configure(text=f"{int(round(s3))}°", fg=THEME["indigo"])
        self.angle_badges["s4"].configure(text=f"{int(round(gripper))}°", fg=THEME["amber"])

        if collision:
            self.sol_badge.configure(text="⚠ COLLISION DETECTED", fg=THEME["amber"])
            self.lbl_ik_status.configure(text="IK ENGINE: SOLUTION REACHABLE BUT LINKS ARE IN COLLISION CLEARANCE (<3.5cm)", fg=THEME["amber"])
        else:
            self.sol_badge.configure(text=f"● REACHABLE ({len(sols)} SOL)", fg=THEME["emerald"])
            self.lbl_ik_status.configure(text="IK ENGINE: SOLUTION NOMINAL · 100% HARDWARE BOUND COMPLIANT", fg=THEME["emerald"])

        # Parity Check: run Forward Kinematics on computed angles
        fk_check = kinematics.fk(s0, s1, s2, s3, gripper)
        dx = (fk_check["x"] - x_m) * 100.0
        dy = (fk_check["y"] - y_m) * 100.0
        dz = (fk_check["z"] - z_m) * 100.0
        err_dist = math.sqrt(dx*dx + dy*dy + dz*dz)

        self.lbl_verify.configure(
            text=f"FK ERROR: Δ = {err_dist*10:.3f} mm [X:{fk_check['x']*100:.1f} Y:{fk_check['y']*100:.1f} Z:{fk_check['z']*100:.1f} cm]",
            fg=THEME["emerald"] if err_dist < 0.05 else THEME["amber"]
        )

        self.draw_canvas(best)

    def draw_canvas(self, sol):
        self.canvas.delete("all")
        W = self.canvas.winfo_width() or self.canvas_w
        H = self.canvas.winfo_height() or self.canvas_h

        # Coordinate axes & grid
        for gx in range(30, W, 40):
            self.canvas.create_line(gx, 0, gx, H, fill="#0E1524", width=1, dash=(2, 4))
        for gy in range(30, H, 40):
            self.canvas.create_line(0, gy, W, gy, fill="#0E1524", width=1, dash=(2, 4))

        max_reach = kinematics.L0 + kinematics.L1 + kinematics.L2 + 0.170
        scale = (H * 0.72) / (max_reach * 100.0)

        ox = W // 2
        oy = int(H * 0.88)

        # Ground line
        self.canvas.create_line(20, oy, W - 20, oy, fill=THEME["border_card"], width=2)
        self.canvas.create_text(30, oy + 12, text="GROUND PLANE (Z = 0)", font=(FONT_MONO, 7), fill=THEME["text_dim"])

        # Base turntable indicator
        turntable_r = 30
        self.canvas.create_oval(ox - turntable_r, oy - 8, ox + turntable_r, oy + 8,
                                fill=THEME["bg_input"], outline=THEME["border_subtle"])

        if sol is None:
            # Draw target crosshair in red
            x_cm = self.x_var.get()
            y_cm = self.y_var.get()
            z_cm = self.z_var.get()
            t0 = math.atan2(y_cm, x_cm)
            r_cm = math.sqrt(x_cm**2 + y_cm**2)
            tx = ox + r_cm * math.cos(t0) * scale
            ty = oy - z_cm * scale
            self.canvas.create_line(tx - 10, ty, tx + 10, ty, fill=THEME["rose"], width=2)
            self.canvas.create_line(tx, ty - 10, tx, ty + 10, fill=THEME["rose"], width=2)
            self.canvas.create_text(tx + 14, ty, text=f"UNREACHABLE TARGET\n[{x_cm:.1f}, {y_cm:.1f}, {z_cm:.1f}]",
                                    font=(FONT_MONO, 8, "bold"), fill=THEME["rose"], anchor="w")
            return

        s0, s1, s2, s3 = sol["s0"], sol["s1"], sol["s2"], sol["s3"]
        g = self.gripper_var.get()
        collision = sol.get("collision", False)

        # Joint coordinates matching test_FK_ui.py
        t0 = np.radians(s0)
        t1, t2, t3 = kinematics.servo_to_joint(s1, s2, s3)

        L0_cm = kinematics.L0 * 100.0
        L1_cm = kinematics.L1 * 100.0
        L2_cm = kinematics.L2 * 100.0
        L3_cm = kinematics.get_L3(g) * 100.0

        x_base = ox
        y_base = oy - L0_cm * scale

        x1 = x_base + L1_cm * np.cos(t1) * np.cos(t0) * scale
        y1 = y_base - L1_cm * np.sin(t1) * scale

        x2 = x1 + L2_cm * np.cos(t1 + t2) * np.cos(t0) * scale
        y2 = y1 - L2_cm * np.sin(t1 + t2) * scale

        wrist_angle = t1 + t2 + t3
        x3 = x2 + L3_cm * np.cos(wrist_angle) * np.cos(t0) * scale
        y3 = y2 - L3_cm * np.sin(wrist_angle) * scale

        # Draw Base azimuth pointer
        ptr_x = ox - turntable_r * np.cos(t0)
        ptr_y = oy - turntable_r * 0.25 * np.sin(t0)
        self.canvas.create_line(ox, oy, ptr_x, ptr_y, fill=THEME["amber"], width=2)

        # Links
        c_link = THEME["amber"] if collision else THEME["primary"]
        # Pedestal (L0)
        self.canvas.create_line(ox, oy, x_base, y_base, fill=THEME["text_muted"], width=5, capstyle=tk.ROUND)
        # Shoulder -> Elbow (L1)
        self.canvas.create_line(x_base, y_base, x1, y1, fill=c_link, width=5, capstyle=tk.ROUND)
        # Elbow -> Wrist (L2)
        self.canvas.create_line(x1, y1, x2, y2, fill=THEME["emerald"] if not collision else THEME["amber"], width=4, capstyle=tk.ROUND)
        # Wrist -> Tool Tip (L3)
        self.canvas.create_line(x2, y2, x3, y3, fill=THEME["indigo"], width=3, capstyle=tk.ROUND)

        # Joint bearings
        for pt, r, col in [((x_base, y_base), 6, c_link), ((x1, y1), 5, THEME["emerald"]), ((x2, y2), 4, THEME["indigo"])]:
            self.canvas.create_oval(pt[0]-r, pt[1]-r, pt[0]+r, pt[1]+r, fill=THEME["bg_card"], outline=col, width=2)
            self.canvas.create_oval(pt[0]-2, pt[1]-2, pt[0]+2, pt[1]+2, fill=col, outline="")

        # Target Crosshair (Golden Yellow)
        self.canvas.create_line(x3 - 8, y3, x3 + 8, y3, fill=THEME["amber"], width=2)
        self.canvas.create_line(x3, y3 - 8, x3, y3 + 8, fill=THEME["amber"], width=2)
        self.canvas.create_oval(x3 - 3, y3 - 3, x3 + 3, y3 + 3, fill=THEME["text_bright"], outline="")

        # Target label
        self.lbl_canvas_coords.configure(
            text=f"TIP REACHED → X:{self.x_var.get():.1f} Y:{self.y_var.get():.1f} Z:{self.z_var.get():.1f} cm | Pitch: {int(self.pitch_var.get())}°"
        )

    def dispatch_angles(self):
        s0 = self.angle_badges["s0"].cget("text").replace("°", "")
        s1 = self.angle_badges["s1"].cget("text").replace("°", "")
        s2 = self.angle_badges["s2"].cget("text").replace("°", "")
        s3 = self.angle_badges["s3"].cget("text").replace("°", "")
        s4 = self.angle_badges["s4"].cget("text").replace("°", "")

        if "--" in s0:
            return

        cmd = f"{s0},{s1},{s2},{s3},{s4}\n"
        if self.ser and self.ser.is_open:
            self.ser.write(cmd.encode())
            # Also send joint names for esp_code.ino compatibility
            self.ser.write(f"base {s0}\n".encode())
            self.ser.write(f"shoulder {s1}\n".encode())
            self.ser.write(f"elbow {s2}\n".encode())
            self.ser.write(f"wrist {s3}\n".encode())
            self.ser.write(f"gripper {s4}\n".encode())
            self.lbl_ik_status.configure(text=f"DISPATCHED TO HARDWARE: {cmd.strip()}", fg=THEME["emerald"])
        else:
            self.lbl_ik_status.configure(text=f"OFFLINE: Would dispatch: {cmd.strip()}", fg=THEME["amber"])


if __name__ == "__main__":
    root = tk.Tk()
    app = InverseKinematicsUI(root)
    root.mainloop()
