"""Piccolo Leg Rig - inverse kinematics, 3D visualisation and command streaming for a 3-DOF leg.

Run:  py -3 leg_rig.py      (works without hardware in simulation mode)
"""

import math
import os
import sys
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(1, os.path.join(HERE, "..", "PiccoloGuiPy"))

from gamepad import Gamepad  # noqa: E402
from leg_config import JOINT_NAMES, RigConfig  # noqa: E402
from leg_kinematics import (actuator_to_joint_angles, angle_to_counts, counts_to_angle,  # noqa: E402
                            forward_kinematics, inverse_kinematics, joint_to_actuator_angles,
                            joint_to_actuator_torques, static_joint_torques)
from leg_motion import PATTERNS, gamepad_foot_velocity, pattern_offset, pattern_path  # noqa: E402
from leg_view import LegView  # noqa: E402

try:
    from leg_link import LegLink, SerialError
    LINK_IMPORT_ERROR = None
except Exception as exc:  # pyserial missing etc. -> simulation only
    LegLink, LINK_IMPORT_ERROR = None, exc

    class SerialError(Exception):
        pass

CONFIG_PATH = os.path.join(HERE, "leg_config.json")
POSITION_MODE = 3
TICK_MS = 20
MAX_FPS = 25.0
SIM_TIME_CONSTANT_S = 0.08
ARM_MISMATCH_DEG = 10.0

BG = "#1e2228"
PANEL = "#262b33"
FIELD = "#313742"
FG = "#d7dce4"
MUTED = "#8f99a8"
ACCENT = "#3fa7f5"
GOOD = "#2ecc71"
WARN = "#f0b429"
BAD = "#e74c3c"


def _setup_style(root):
    root.configure(background=BG)
    style = ttk.Style(root)
    style.theme_use("clam")
    style.configure(".", background=PANEL, foreground=FG, fieldbackground=FIELD, bordercolor="#3a404a",
                    lightcolor=PANEL, darkcolor=PANEL, troughcolor=FIELD, font=("Segoe UI", 9))
    style.configure("TFrame", background=PANEL)
    style.configure("Root.TFrame", background=BG)
    style.configure("TLabel", background=PANEL, foreground=FG)
    style.configure("Muted.TLabel", background=PANEL, foreground=MUTED)
    style.configure("Root.TLabel", background=BG, foreground=FG)
    style.configure("Title.TLabel", background=BG, foreground=FG, font=("Segoe UI Semibold", 12))
    style.configure("Value.TLabel", background=PANEL, foreground=FG, font=("Consolas", 10))
    style.configure("TLabelframe", background=PANEL, bordercolor="#3a404a")
    style.configure("TLabelframe.Label", background=PANEL, foreground=ACCENT, font=("Segoe UI Semibold", 9))
    style.configure("TButton", background="#3a414d", foreground=FG, borderwidth=0, padding=(8, 4))
    style.map("TButton", background=[("active", "#4a5262"), ("disabled", "#2c3139")],
              foreground=[("disabled", "#666e7a")])
    style.configure("Root.TButton", background="#2f353f")
    style.configure("TCheckbutton", background=PANEL, foreground=FG)
    style.map("TCheckbutton", background=[("active", PANEL)])
    style.configure("Root.TCheckbutton", background=BG, foreground=FG)
    style.map("Root.TCheckbutton", background=[("active", BG)])
    style.configure("TNotebook", background=BG, borderwidth=0)
    style.configure("TNotebook.Tab", background="#2c3139", foreground=MUTED, padding=(12, 5))
    style.map("TNotebook.Tab", background=[("selected", PANEL)], foreground=[("selected", FG)])
    style.configure("TEntry", fieldbackground=FIELD, foreground=FG, insertcolor=FG)
    style.configure("TSpinbox", fieldbackground=FIELD, foreground=FG, arrowcolor=FG, insertcolor=FG)
    style.configure("TCombobox", fieldbackground=FIELD, foreground=FG, arrowcolor=FG)
    style.map("TCombobox", fieldbackground=[("readonly", FIELD)], foreground=[("readonly", FG)])
    root.option_add("*TCombobox*Listbox.background", FIELD)
    root.option_add("*TCombobox*Listbox.foreground", FG)
    style.configure("Horizontal.TScale", background=ACCENT, troughcolor=FIELD)
    style.configure("Treeview", background=PANEL, fieldbackground=PANEL, foreground=FG, rowheight=24,
                    font=("Consolas", 10))
    style.configure("Treeview.Heading", background="#2f353f", foreground=MUTED, font=("Segoe UI Semibold", 9))
    style.map("Treeview", background=[("selected", "#34495e")])


class SliderRow:
    """Label + slider + spinbox editing the same value."""

    def __init__(self, parent, row, label, unit, lo, hi, command, increment=1.0):
        self._command = command
        self._suspend = False
        self.scale_var = tk.DoubleVar(value=0.0)
        self.text_var = tk.StringVar(value="0.0")
        ttk.Label(parent, text=label, width=9).grid(row=row, column=0, sticky="w", pady=2)
        self.scale = ttk.Scale(parent, from_=lo, to=hi, variable=self.scale_var, command=self._on_scale)
        self.scale.grid(row=row, column=1, sticky="ew", padx=4)
        self.spin = ttk.Spinbox(parent, from_=lo, to=hi, increment=increment, textvariable=self.text_var,
                                width=7, command=self._on_spin)
        self.spin.grid(row=row, column=2)
        self.spin.bind("<Return>", self._on_spin)
        self.spin.bind("<FocusOut>", self._on_spin)
        ttk.Label(parent, text=unit, width=4, style="Muted.TLabel").grid(row=row, column=3, sticky="w", padx=2)
        parent.columnconfigure(1, weight=1)

    def get(self):
        return float(self.scale_var.get())

    def set(self, value):
        self._suspend = True
        self.scale_var.set(value)
        self.text_var.set("%.1f" % value)
        self._suspend = False

    def set_range(self, lo, hi):
        self.scale.configure(from_=lo, to=hi)
        self.spin.configure(from_=lo, to=hi)

    def _on_scale(self, _=None):
        if self._suspend:
            return
        self.text_var.set("%.1f" % self.scale_var.get())
        self._command()

    def _on_spin(self, _=None):
        if self._suspend:
            return
        try:
            value = float(self.text_var.get())
        except ValueError:
            return
        if abs(value - self.scale_var.get()) > 1e-9:
            self.scale_var.set(value)
            self._command()


class LegRigApp:
    def __init__(self, root):
        self.root = root
        self.cfg = self._load_initial_config()
        self.link = LegLink() if LegLink else None

        self.q = (0.0, 0.0, 0.0)
        self.target = np.array(self.cfg.home_foot, dtype=float)
        self.achieved = self.target.copy()
        self.ik_reachable = True
        self.limited = False
        self.armed = False
        self.streaming = False
        self.sim_measured = None
        self.encoder_snapshot = {}
        self.pattern_running = False
        self.pattern_t0 = 0.0
        self.pattern_centre = None
        self.workspace_points = None
        self._dirty = True
        self._last_draw = 0.0
        self._last_tick = time.monotonic()
        self.gamepad = Gamepad()
        self._pad_buttons = frozenset()
        self._pad_text = None

        root.title("Piccolo Leg Rig")
        root.geometry("1500x920")
        root.minsize(1200, 760)
        _setup_style(root)
        self._build_menu()
        self._build_layout()
        self._config_to_widgets()
        self._on_geometry_changed()
        self.go_home()
        self._update_connection_ui()
        if LINK_IMPORT_ERROR:
            self.log("Hardware link unavailable (%s) - simulation only." % LINK_IMPORT_ERROR, "warn")
        else:
            self.log("Ready. Not connected - running in simulation mode.")
        root.bind("<Escape>", lambda _e: self.emergency_stop())
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        self._tick_id = root.after(TICK_MS, self._tick)

    # ------------------------------------------------------------------ config

    def _load_initial_config(self):
        if os.path.exists(CONFIG_PATH):
            try:
                return RigConfig.load(CONFIG_PATH)
            except (OSError, ValueError, TypeError) as exc:
                print("Could not load %s: %s" % (CONFIG_PATH, exc))
        return RigConfig()

    # ------------------------------------------------------------------ layout

    def _build_menu(self):
        menu = tk.Menu(self.root)
        file_menu = tk.Menu(menu, tearoff=False)
        file_menu.add_command(label="Open config...", command=self.open_config)
        file_menu.add_command(label="Save config", command=lambda: self.save_config(CONFIG_PATH))
        file_menu.add_command(label="Save config as...", command=self.save_config_as)
        file_menu.add_command(label="Reset to defaults", command=self.reset_config)
        file_menu.add_separator()
        file_menu.add_command(label="Exit", command=self.on_close)
        menu.add_cascade(label="File", menu=file_menu)
        view_menu = tk.Menu(menu, tearoff=False)
        for name, (elev, azim) in self.VIEWS.items():
            view_menu.add_command(label=name, command=lambda e=elev, a=azim: self.view.set_view(e, a))
        menu.add_cascade(label="View", menu=view_menu)
        self.root.configure(menu=menu)

    VIEWS = {"Iso": (18, -128), "Front": (0, 0), "Side": (0, -90), "Top": (89, -90)}

    def _build_layout(self):
        root = self.root
        root.columnconfigure(1, weight=1)
        root.rowconfigure(0, weight=1)

        left = ttk.Frame(root, style="Root.TFrame", padding=(8, 8, 4, 4))
        left.grid(row=0, column=0, sticky="nsew")
        left.rowconfigure(1, weight=1)
        right = ttk.Frame(root, style="Root.TFrame", padding=(4, 8, 8, 4))
        right.grid(row=0, column=1, sticky="nsew")
        right.columnconfigure(0, weight=1)
        right.rowconfigure(1, weight=1)

        self._build_connection(left)
        notebook = ttk.Notebook(left, width=420)
        notebook.grid(row=1, column=0, sticky="nsew", pady=(8, 0))
        self._build_target_tab(notebook)
        self._build_geometry_tab(notebook)
        self._build_motors_tab(notebook)
        self._build_impedance_tab(notebook)
        self._build_actions(left)
        self._build_log(left)

        self._build_view_toolbar(right)
        self.view = LegView(right)
        self.view.widget.grid(row=1, column=0, sticky="nsew")
        self._build_info(right)
        self._build_joint_table(right)

        self.status_var = tk.StringVar()
        status = tk.Label(root, textvariable=self.status_var, anchor="w", bg="#15181d", fg=MUTED,
                          font=("Segoe UI", 9), padx=8, pady=3)
        status.grid(row=1, column=0, columnspan=2, sticky="ew")

    def _build_connection(self, parent):
        frame = ttk.LabelFrame(parent, text="Connection", padding=8)
        frame.grid(row=0, column=0, sticky="ew")
        frame.columnconfigure(1, weight=1)
        ttk.Label(frame, text="Port").grid(row=0, column=0, sticky="w")
        self.port_var = tk.StringVar(value=self.cfg.port)
        self.port_combo = ttk.Combobox(frame, textvariable=self.port_var, width=14)
        self.port_combo.grid(row=0, column=1, sticky="ew", padx=4)
        ttk.Button(frame, text="\u27f3", width=3, command=self.refresh_ports).grid(row=0, column=2)
        ttk.Label(frame, text="Baud").grid(row=1, column=0, sticky="w", pady=(4, 0))
        self.baud_var = tk.StringVar(value=str(self.cfg.baud))
        ttk.Combobox(frame, textvariable=self.baud_var, width=14,
                     values=("115200", "230400", "460800", "921600")).grid(row=1, column=1, sticky="ew", padx=4,
                                                                          pady=(4, 0))
        self.connect_button = ttk.Button(frame, text="Connect", command=self.toggle_connection)
        self.connect_button.grid(row=1, column=2, pady=(4, 0))
        lamp_row = ttk.Frame(frame)
        lamp_row.grid(row=2, column=0, columnspan=3, sticky="w", pady=(6, 0))
        self.lamp = tk.Canvas(lamp_row, width=14, height=14, bg=PANEL, highlightthickness=0)
        self.lamp_dot = self.lamp.create_oval(2, 2, 12, 12, fill="#777", outline="")
        self.lamp.pack(side="left")
        self.conn_label = ttk.Label(lamp_row, text="", style="Muted.TLabel")
        self.conn_label.pack(side="left", padx=6)
        self.refresh_ports()

    def _build_target_tab(self, notebook):
        tab = ttk.Frame(notebook, padding=8)
        notebook.add(tab, text="Target")
        tab.columnconfigure(0, weight=1)

        foot = ttk.LabelFrame(tab, text="Foot position  (leg frame: x fwd, y left, z up)", padding=6)
        foot.grid(row=0, column=0, sticky="ew")
        self.xyz_rows = [SliderRow(foot, i, axis, "mm", -300, 300, self._on_xyz_slider)
                         for i, axis in enumerate(("X", "Y", "Z"))]
        buttons = ttk.Frame(foot)
        buttons.grid(row=3, column=0, columnspan=4, sticky="ew", pady=(6, 0))
        ttk.Button(buttons, text="Home pose", command=self.go_home).pack(side="left")
        ttk.Button(buttons, text="Straight leg", command=lambda: self.set_joints((0.0, 0.0, 0.0))).pack(
            side="left", padx=4)
        ttk.Button(buttons, text="Foot \u2192 ground", command=self.foot_to_ground).pack(side="left")

        joints = ttk.LabelFrame(tab, text="Joint angles  (IK result / direct FK)", padding=6)
        joints.grid(row=1, column=0, sticky="ew", pady=(8, 0))
        short = ("q1 abd", "q2 hip", "q3 knee")
        self.q_rows = [SliderRow(joints, i, short[i], "\u00b0", -180, 180, self._on_q_slider)
                       for i in range(3)]

        motion = ttk.LabelFrame(tab, text="Motion pattern  (around the current target)", padding=6)
        motion.grid(row=2, column=0, sticky="ew", pady=(8, 0))
        motion.columnconfigure(1, weight=1)
        motion.columnconfigure(3, weight=1)
        ttk.Label(motion, text="Pattern").grid(row=0, column=0, sticky="w")
        self.pattern_var = tk.StringVar(value="Step cycle")
        combo = ttk.Combobox(motion, textvariable=self.pattern_var, values=PATTERNS, state="readonly", width=16)
        combo.grid(row=0, column=1, columnspan=3, sticky="ew", padx=4, pady=2)
        combo.bind("<<ComboboxSelected>>", lambda _e: self._mark_dirty())
        self.amp_var = tk.StringVar(value="80")
        self.lift_var = tk.StringVar(value="40")
        self.period_var = tk.StringVar(value="1.5")
        for i, (label, var, unit, lo, hi, inc) in enumerate((
                ("Amplitude", self.amp_var, "mm", 0, 250, 5), ("Lift", self.lift_var, "mm", 0, 150, 5),
                ("Period", self.period_var, "s", 0.2, 20, 0.1))):
            r, c = 1 + i // 2, (i % 2) * 2
            ttk.Label(motion, text=label).grid(row=r, column=c, sticky="w", pady=2)
            spin = ttk.Spinbox(motion, from_=lo, to=hi, increment=inc, textvariable=var, width=7,
                               command=self._mark_dirty)
            spin.grid(row=r, column=c + 1, sticky="w", padx=4)
            spin.bind("<Return>", lambda _e: self._mark_dirty())
        self.pattern_button = ttk.Button(motion, text="\u25b6  Start pattern", command=self.toggle_pattern)
        self.pattern_button.grid(row=3, column=0, columnspan=4, sticky="ew", pady=(6, 0))

        pad = ttk.LabelFrame(tab, text="Gamepad  (F710, switch on X)", padding=6)
        pad.grid(row=3, column=0, sticky="ew", pady=(8, 0))
        self.pad_enabled_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(pad, text="Enable", variable=self.pad_enabled_var).grid(row=0, column=0, sticky="w")
        ttk.Label(pad, text="Speed").grid(row=0, column=1, sticky="e", padx=(12, 4))
        self.pad_speed_var = tk.StringVar(value="100")
        ttk.Spinbox(pad, from_=5, to=500, increment=5, textvariable=self.pad_speed_var, width=6).grid(
            row=0, column=2, sticky="w")
        ttk.Label(pad, text="mm/s").grid(row=0, column=3, sticky="w", padx=4)
        self.pad_status = ttk.Label(pad, text="", style="Muted.TLabel")
        self.pad_status.grid(row=0, column=4, sticky="w", padx=(12, 0))
        ttk.Label(pad, style="Muted.TLabel",
                  text="L-stick: X/Y   RT: push down   LT: pull up   Y: home   B: stop+disarm").grid(
            row=1, column=0, columnspan=5, sticky="w", pady=(4, 0))

    def _build_geometry_tab(self, notebook):
        tab = ttk.Frame(notebook, padding=8)
        notebook.add(tab, text="Geometry")
        tab.columnconfigure(0, weight=1)
        self.geo_vars = {}

        def fields(frame, items):
            frame.columnconfigure(1, weight=1)
            for row, (key, label, unit, lo, hi, inc) in enumerate(items):
                ttk.Label(frame, text=label).grid(row=row, column=0, sticky="w", pady=2)
                var = tk.StringVar()
                spin = ttk.Spinbox(frame, from_=lo, to=hi, increment=inc, textvariable=var, width=9,
                                   command=self.apply_geometry)
                spin.grid(row=row, column=1, sticky="e", padx=4)
                spin.bind("<Return>", lambda _e: self.apply_geometry())
                ttk.Label(frame, text=unit, style="Muted.TLabel", width=4).grid(row=row, column=2, sticky="w")
                self.geo_vars[key] = var

        links = ttk.LabelFrame(tab, text="Links", padding=6)
        links.grid(row=0, column=0, sticky="ew")
        fields(links, (("hip_offset", "Hip offset (abd \u2192 thigh plane)", "mm", -150, 150, 5),
                       ("thigh", "Thigh length (hip \u2192 knee)", "mm", 40, 500, 5),
                       ("shank", "Shank length (knee \u2192 foot)", "mm", 40, 500, 5)))
        self.knee_backward_var = tk.BooleanVar()
        self.knee_at_hip_var = tk.BooleanVar()
        ttk.Checkbutton(links, text="Knee bends backward (\u2018<\u2019 dog-leg)", variable=self.knee_backward_var,
                        command=self.apply_geometry).grid(row=3, column=0, columnspan=3, sticky="w", pady=(4, 0))
        ttk.Checkbutton(links, text="Knee motor at hip (belt/linkage, coupled)", variable=self.knee_at_hip_var,
                        command=self.apply_geometry).grid(row=4, column=0, columnspan=3, sticky="w")
        ttk.Label(links, text="Hip offset 0 = spherical hip (all hip axes intersect).", style="Muted.TLabel").grid(
            row=5, column=0, columnspan=3, sticky="w", pady=(4, 0))

        motor = ttk.LabelFrame(tab, text="Actuator body / load", padding=6)
        motor.grid(row=1, column=0, sticky="ew", pady=(8, 0))
        fields(motor, (("diameter", "Motor diameter", "mm", 20, 200, 1),
                       ("height", "Motor height", "mm", 20, 200, 1),
                       ("peak_torque_nm", "Peak output torque", "Nm", 0.5, 50, 0.5),
                       ("foot_load_n", "Vertical foot load", "N", 0, 500, 5)))

        display = ttk.LabelFrame(tab, text="Reach", padding=6)
        display.grid(row=2, column=0, sticky="ew", pady=(8, 0))
        self.reach_label = ttk.Label(display, text="", style="Value.TLabel", justify="left")
        self.reach_label.grid(row=0, column=0, sticky="w")

    def _build_motors_tab(self, notebook):
        tab = ttk.Frame(notebook, padding=8)
        notebook.add(tab, text="Motors")
        grid = ttk.LabelFrame(tab, text="Actuator mapping", padding=6)
        grid.grid(row=0, column=0, sticky="ew")
        headers = ("", "Addr", "Dir", "Gear", "Ref \u00b0", "Zero cnt", "Min \u00b0", "Max \u00b0")
        for c, text in enumerate(headers):
            ttk.Label(grid, text=text, style="Muted.TLabel").grid(row=0, column=c, padx=2, sticky="w")
        self.act_vars = []
        widths = (4, 4, 5, 6, 8, 6, 6)
        keys = ("address", "direction", "gear_ratio", "reference_deg", "zero_counts", "min_deg", "max_deg")
        for r, name in enumerate(("Abd", "Hip", "Knee")):
            ttk.Label(grid, text=name).grid(row=r + 1, column=0, sticky="w", pady=2)
            row_vars = {}
            for c, (key, width) in enumerate(zip(keys, widths)):
                var = tk.StringVar()
                if key == "direction":
                    widget = ttk.Combobox(grid, textvariable=var, values=("1", "-1"), width=width, state="readonly")
                else:
                    widget = ttk.Entry(grid, textvariable=var, width=width)
                    widget.bind("<Return>", lambda _e: self.apply_actuators())
                widget.grid(row=r + 1, column=c + 1, padx=2, pady=2)
                row_vars[key] = var
            self.act_vars.append(row_vars)
        ttk.Button(grid, text="Apply", command=self.apply_actuators).grid(row=4, column=6, columnspan=2,
                                                                          sticky="e", pady=(6, 0))

        zero = ttk.LabelFrame(tab, text="Zeroing", padding=6)
        zero.grid(row=1, column=0, sticky="ew", pady=(8, 0))
        zero.columnconfigure(0, weight=1)
        ttk.Label(zero, wraplength=380, justify="left", style="Muted.TLabel", text=(
            "The multi-turn encoder restarts at power-up. Place the leg in the reference pose (each actuator "
            "at its 'Ref \u00b0'), then capture. Limits are joint angles; with a coupled knee the knee "
            "actuator angle is q2 + q3.")).grid(row=0, column=0, columnspan=2, sticky="w")
        ttk.Button(zero, text="Read encoders", command=self.read_encoders).grid(row=1, column=0, sticky="w",
                                                                                pady=(6, 0))
        ttk.Button(zero, text="Capture zero at reference pose", command=self.capture_zero).grid(
            row=1, column=1, sticky="e", pady=(6, 0))

    def _build_impedance_tab(self, notebook):
        tab = ttk.Frame(notebook, padding=8)
        notebook.add(tab, text="Impedance")
        frame = ttk.LabelFrame(tab, text="Joint impedance  \u03c4 = Kp(q* \u2212 q) + Kd(q\u0307* \u2212 q\u0307) + \u03c4ff",
                               padding=6)
        frame.grid(row=0, column=0, sticky="ew")
        frame.columnconfigure(1, weight=1)
        self.ctl_vars = {}
        for row, (key, label, unit, lo, hi, inc) in enumerate((
                ("kp_nm_per_rad", "Stiffness Kp", "Nm/rad", 0, 200, 1),
                ("kd_nm_s_per_rad", "Damping Kd", "Nm\u00b7s/rad", 0, 10, 0.05),
                ("torque_limit_nm", "Torque limit", "Nm", 0, 50, 0.5),
                ("stream_rate_hz", "Stream rate", "Hz", 1, 1000, 10),
                ("watchdog_ms", "Driver watchdog", "ms", 10, 5000, 10))):
            ttk.Label(frame, text=label).grid(row=row, column=0, sticky="w", pady=2)
            var = tk.StringVar()
            spin = ttk.Spinbox(frame, from_=lo, to=hi, increment=inc, textvariable=var, width=9,
                               command=self.apply_control)
            spin.grid(row=row, column=1, sticky="e", padx=4)
            spin.bind("<Return>", lambda _e: self.apply_control())
            ttk.Label(frame, text=unit, style="Muted.TLabel", width=8).grid(row=row, column=2, sticky="w")
            self.ctl_vars[key] = var
        self.stiffness_label = ttk.Label(frame, text="", style="Value.TLabel", justify="left")
        self.stiffness_label.grid(row=5, column=0, columnspan=3, sticky="w", pady=(6, 0))
        note = tk.Label(tab, bg="#3a3320", fg=WARN, justify="left", wraplength=390, padx=8, pady=6,
                        font=("Segoe UI", 9), text=(
                            "Firmware impedance mode is not implemented yet. The rig currently streams "
                            "position targets (control mode 3); Kp/Kd are used for the stiffness preview only."))
        note.grid(row=1, column=0, sticky="ew", pady=(8, 0))

    def _build_actions(self, parent):
        frame = ttk.Frame(parent, style="Root.TFrame")
        frame.grid(row=2, column=0, sticky="ew", pady=(8, 0))
        for c in range(3):
            frame.columnconfigure(c, weight=1, uniform="actions")
        common = dict(font=("Segoe UI Semibold", 10), relief="flat", bd=0, pady=8, cursor="hand2",
                      activeforeground="white")
        self.arm_button = tk.Button(frame, text="ARM", bg="#1f7a46", fg="white", activebackground="#27995a",
                                    command=self.arm, **common)
        self.arm_button.grid(row=0, column=0, sticky="ew", padx=(0, 3))
        self.stream_button = tk.Button(frame, text="\u25b6 STREAM", bg="#1f5f8f", fg="white",
                                       activebackground="#2874ad", command=self.toggle_stream, **common)
        self.stream_button.grid(row=0, column=1, sticky="ew", padx=3)
        tk.Button(frame, text="\u25a0 STOP (Esc)", bg="#b03a2e", fg="white", activebackground="#d04435",
                  command=self.emergency_stop, **common).grid(row=0, column=2, sticky="ew", padx=(3, 0))

    def _build_log(self, parent):
        frame = ttk.LabelFrame(parent, text="Log", padding=4)
        frame.grid(row=3, column=0, sticky="ew", pady=(8, 0))
        frame.columnconfigure(0, weight=1)
        self.log_text = tk.Text(frame, height=7, bg="#181b20", fg=FG, insertbackground=FG, relief="flat",
                                font=("Consolas", 9), state="disabled", wrap="word")
        self.log_text.grid(row=0, column=0, sticky="ew")
        for tag, color in (("info", FG), ("warn", WARN), ("error", BAD), ("ok", GOOD)):
            self.log_text.tag_configure(tag, foreground=color)

    def _build_view_toolbar(self, parent):
        bar = ttk.Frame(parent, style="Root.TFrame")
        bar.grid(row=0, column=0, sticky="ew", pady=(0, 4))
        ttk.Label(bar, text="Leg 3D view", style="Title.TLabel").pack(side="left")
        for name, (elev, azim) in reversed(list(self.VIEWS.items())):
            ttk.Button(bar, text=name, style="Root.TButton", width=6,
                       command=lambda e=elev, a=azim: self.view.set_view(e, a)).pack(side="right", padx=1)
        self.show_ghost_var = tk.BooleanVar(value=True)
        self.show_workspace_var = tk.BooleanVar(value=False)
        self.show_ground_var = tk.BooleanVar(value=True)
        for text, var in (("Measured", self.show_ghost_var), ("Workspace", self.show_workspace_var),
                          ("Ground", self.show_ground_var)):
            ttk.Checkbutton(bar, text=text, variable=var, style="Root.TCheckbutton",
                            command=self._mark_dirty).pack(side="right", padx=6)

    def _build_info(self, parent):
        bar = ttk.Frame(parent, padding=(10, 6))
        bar.grid(row=2, column=0, sticky="ew", pady=(4, 0))
        self.info_vars = {}
        for c, (key, label) in enumerate((("target", "Target"), ("foot", "Foot (FK)"), ("reach", "Reach"),
                                          ("state", "IK"))):
            ttk.Label(bar, text=label, style="Muted.TLabel").grid(row=0, column=2 * c, sticky="w", padx=(0, 4))
            var = tk.StringVar()
            lbl = ttk.Label(bar, textvariable=var, style="Value.TLabel")
            lbl.grid(row=0, column=2 * c + 1, sticky="w", padx=(0, 18))
            self.info_vars[key] = var
            if key == "state":
                self.state_label = lbl

    def _build_joint_table(self, parent):
        columns = ("joint", "addr", "target", "measured", "actuator", "counts", "torque", "load")
        tree = ttk.Treeview(parent, columns=columns, show="headings", height=3, selectmode="none")
        for col, text, width, anchor in (("joint", "Joint", 130, "w"), ("addr", "Addr", 50, "center"),
                                         ("target", "Target \u00b0", 90, "e"),
                                         ("measured", "Measured \u00b0", 100, "e"),
                                         ("actuator", "Actuator \u00b0", 100, "e"),
                                         ("counts", "Encoder cnt (cmd / read)", 190, "e"),
                                         ("torque", "Static \u03c4 [Nm]", 110, "e"),
                                         ("load", "Load", 140, "w")):
            tree.heading(col, text=text)
            tree.column(col, width=width, anchor=anchor, stretch=col == "load")
        tree.tag_configure("ok", foreground=GOOD)
        tree.tag_configure("warn", foreground=WARN)
        tree.tag_configure("bad", foreground=BAD)
        for i, name in enumerate(JOINT_NAMES):
            tree.insert("", "end", iid=str(i), values=(name,))
        tree.grid(row=3, column=0, sticky="ew", pady=(4, 0))
        self.joint_tree = tree

    # -------------------------------------------------------- config <-> widgets

    def _config_to_widgets(self):
        g, m, c = self.cfg.geometry, self.cfg.motor, self.cfg.control
        for key, value in (("hip_offset", g.hip_offset), ("thigh", g.thigh), ("shank", g.shank),
                           ("diameter", m.diameter), ("height", m.height), ("peak_torque_nm", m.peak_torque_nm),
                           ("foot_load_n", c.foot_load_n)):
            self.geo_vars[key].set("%g" % value)
        self.knee_backward_var.set(g.knee_backward)
        self.knee_at_hip_var.set(self.cfg.knee_motor_at_hip)
        for vars_, act in zip(self.act_vars, self.cfg.actuators):
            for key, var in vars_.items():
                value = getattr(act, key)
                var.set(str(value) if isinstance(value, int) else "%g" % value)
        for key, var in self.ctl_vars.items():
            var.set("%g" % getattr(c, key))
        self._update_stiffness_label()

    def apply_geometry(self):
        try:
            values = {key: float(var.get()) for key, var in self.geo_vars.items()}
        except ValueError:
            return
        if values["thigh"] <= 0 or values["shank"] <= 0 or values["diameter"] <= 0 or values["height"] <= 0:
            return
        g, m = self.cfg.geometry, self.cfg.motor
        knee_backward = bool(self.knee_backward_var.get())
        if knee_backward != g.knee_backward:
            # Mirror the knee limits so the configured range follows the bending direction.
            knee = self.cfg.actuators[2]
            knee.min_deg, knee.max_deg = -knee.max_deg, -knee.min_deg
            self.act_vars[2]["min_deg"].set("%g" % knee.min_deg)
            self.act_vars[2]["max_deg"].set("%g" % knee.max_deg)
        g.hip_offset, g.thigh, g.shank, g.knee_backward = (values["hip_offset"], values["thigh"],
                                                           values["shank"], knee_backward)
        m.diameter, m.height, m.peak_torque_nm = values["diameter"], values["height"], values["peak_torque_nm"]
        self.cfg.control.foot_load_n = values["foot_load_n"]
        self.cfg.knee_motor_at_hip = bool(self.knee_at_hip_var.get())
        self._on_geometry_changed()
        self.solve_target(self.target)

    def apply_actuators(self):
        try:
            parsed = []
            for vars_ in self.act_vars:
                parsed.append(dict(address=int(vars_["address"].get()), direction=int(vars_["direction"].get()),
                                   gear_ratio=float(vars_["gear_ratio"].get()),
                                   reference_deg=float(vars_["reference_deg"].get()),
                                   zero_counts=int(float(vars_["zero_counts"].get())),
                                   min_deg=float(vars_["min_deg"].get()), max_deg=float(vars_["max_deg"].get())))
        except ValueError as exc:
            messagebox.showerror("Motors", "Invalid value: %s" % exc)
            return
        for values in parsed:
            if values["min_deg"] >= values["max_deg"] or values["gear_ratio"] <= 0 or values["direction"] not in (1, -1):
                messagebox.showerror("Motors", "Check limits (min < max), gear ratio > 0 and direction \u00b11.")
                return
        for act, values in zip(self.cfg.actuators, parsed):
            for key, value in values.items():
                setattr(act, key, value)
        self._update_joint_slider_ranges()
        self.solve_target(self.target)
        self.log("Actuator mapping applied.")

    def apply_control(self):
        try:
            values = {key: float(var.get()) for key, var in self.ctl_vars.items()}
        except ValueError:
            return
        c = self.cfg.control
        c.kp_nm_per_rad, c.kd_nm_s_per_rad, c.torque_limit_nm = (values["kp_nm_per_rad"], values["kd_nm_s_per_rad"],
                                                                 values["torque_limit_nm"])
        c.stream_rate_hz = max(1.0, values["stream_rate_hz"])
        c.watchdog_ms = int(values["watchdog_ms"])
        self._update_stiffness_label()

    def _update_stiffness_label(self):
        c = self.cfg.control
        deflection = math.degrees(c.torque_limit_nm / c.kp_nm_per_rad) if c.kp_nm_per_rad > 0 else float("inf")
        self.stiffness_label.configure(text="Torque limit reached at %.1f\u00b0 error\n"
                                            "Kp \u00d7 1\u00b0 = %.2f Nm" % (deflection,
                                                                              c.kp_nm_per_rad * math.pi / 180))

    def _on_geometry_changed(self):
        g = self.cfg.geometry
        reach = g.max_reach
        lim_xy = reach + abs(g.hip_offset)
        self.xyz_rows[0].set_range(-lim_xy, lim_xy)
        self.xyz_rows[1].set_range(-lim_xy, lim_xy)
        self.xyz_rows[2].set_range(-lim_xy, 0.5 * lim_xy)
        self._update_joint_slider_ranges()
        self._compute_workspace()
        self.reach_label.configure(text="max reach %.0f mm   min reach %.0f mm\nhome foot (%.0f, %.0f, %.0f) mm" % (
            reach, g.min_reach, *self.cfg.home_foot))
        self._mark_dirty()

    def _update_joint_slider_ranges(self):
        for row, act in zip(self.q_rows, self.cfg.actuators):
            row.set_range(act.min_deg, act.max_deg)

    def _compute_workspace(self, steps=13):
        limits = self.cfg.joint_limits_rad()
        grids = [np.linspace(lo, hi, steps) for lo, hi in limits]
        pts = [forward_kinematics((a, b, c), self.cfg.geometry)["foot"]
               for a in grids[0] for b in grids[1] for c in grids[2]]
        self.workspace_points = np.array(pts)

    # ---------------------------------------------------------------- kinematics

    def _clamp_to_limits(self, q):
        limited = False
        out = []
        for value, (lo, hi) in zip(q, self.cfg.joint_limits_rad()):
            clamped = min(max(value, lo), hi)
            limited |= abs(clamped - value) > 1e-9
            out.append(clamped)
        return tuple(out), limited

    def solve_target(self, target):
        result = inverse_kinematics(target, self.cfg.geometry)
        q, limited = self._clamp_to_limits(result.q)
        self.target = np.array(target, dtype=float)
        self.ik_reachable = result.reachable
        self.limited = limited
        self._set_q(q)
        for row, value in zip(self.xyz_rows, self.target):
            row.set(value)

    def set_joints(self, q):
        q, limited = self._clamp_to_limits(q)
        self.limited = limited
        self.ik_reachable = True
        self._set_q(q)
        self.target = self.achieved.copy()
        for row, value in zip(self.xyz_rows, self.target):
            row.set(value)

    def _set_q(self, q):
        self.q = q
        self.achieved = forward_kinematics(q, self.cfg.geometry)["foot"]
        for row, value in zip(self.q_rows, q):
            row.set(math.degrees(value))
        self._push_targets()
        self._mark_dirty()

    def _on_xyz_slider(self):
        if self.pattern_running:
            self.pattern_centre = np.array([row.get() for row in self.xyz_rows])
            return
        self.solve_target([row.get() for row in self.xyz_rows])

    def _on_q_slider(self):
        self.stop_pattern()
        self.set_joints([math.radians(row.get()) for row in self.q_rows])

    def go_home(self):
        self.stop_pattern()
        self.solve_target(self.cfg.home_foot)

    def foot_to_ground(self):
        self.stop_pattern()
        target = self.target.copy()
        target[2] = self.cfg.home_foot[2]
        self.solve_target(target)

    @property
    def reachable(self):
        return self.ik_reachable and not self.limited

    # ------------------------------------------------------------------ actuators

    def _actuator_angles(self, q):
        return joint_to_actuator_angles(q, self.cfg.knee_motor_at_hip)

    def _command_counts(self, q=None):
        angles = self._actuator_angles(self.q if q is None else q)
        return [(act.address, angle_to_counts(angle, math.radians(act.reference_deg), act.zero_counts,
                                              act.gear_ratio, act.direction))
                for act, angle in zip(self.cfg.actuators, angles)]

    def _counts_to_q(self, counts_by_address):
        angles = [counts_to_angle(counts_by_address[act.address], math.radians(act.reference_deg), act.zero_counts,
                                  act.gear_ratio, act.direction) for act in self.cfg.actuators]
        return actuator_to_joint_angles(angles, self.cfg.knee_motor_at_hip)

    def _addresses(self):
        return [act.address for act in self.cfg.actuators]

    def _hw_connected(self):
        return self.link is not None and self.link.is_connected

    def _push_targets(self):
        if self._hw_connected() and self.streaming:
            self.link.set_targets(self._command_counts())

    def measured_q(self):
        if not self.streaming:
            return None
        if self._hw_connected():
            measured = self.link.measured()
            if all(address in measured for address in self._addresses()):
                return self._counts_to_q(measured)
            return None
        return None if self.sim_measured is None else tuple(self.sim_measured)

    # ---------------------------------------------------------------- connection

    def refresh_ports(self):
        ports = LegLink.list_ports() if LegLink else []
        self.port_combo.configure(values=ports)
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def toggle_connection(self):
        if self.link is None:
            messagebox.showerror("Connection", "Hardware link unavailable: %s" % LINK_IMPORT_ERROR)
            return
        if self.link.is_connected:
            self.emergency_stop()
            self.link.disconnect()
            self.log("Disconnected.")
        else:
            port = self.port_var.get().strip()
            try:
                baud = int(self.baud_var.get())
                self.link.connect(port, baud)
            except (SerialError, ValueError, OSError) as exc:
                messagebox.showerror("Connection", "Could not open %s: %s" % (port, exc))
                return
            self.cfg.port, self.cfg.baud = port, baud
            self.log("Connected to %s @ %d." % (port, baud), "ok")
            for address, latency in self.link.ping_all(self._addresses()).items():
                if latency is None:
                    self.log("  driver %d: no answer" % address, "warn")
                else:
                    self.log("  driver %d: %.1f ms" % (address, latency), "ok")
        self._update_connection_ui()

    def _update_connection_ui(self):
        if self._hw_connected():
            color, text = GOOD, "Connected  %s" % self.cfg.port
            self.connect_button.configure(text="Disconnect")
        else:
            color, text = "#6c7a89", "Simulation (not connected)"
            self.connect_button.configure(text="Connect")
        if self.armed:
            text += "  \u2022  ARMED"
            color = WARN if not self._hw_connected() else BAD
        self.lamp.itemconfigure(self.lamp_dot, fill=color)
        self.conn_label.configure(text=text)
        self.stream_button.configure(text="\u25a0 STOP STREAM" if self.streaming else "\u25b6 STREAM",
                                     bg="#8a6d1f" if self.streaming else "#1f5f8f")
        self.arm_button.configure(text="ARMED" if self.armed else "ARM",
                                  bg="#c0392b" if self.armed else "#1f7a46")

    def arm(self):
        if self.armed:
            return
        if self._hw_connected():
            addresses = self._addresses()
            try:
                encoders = self.link.read_encoders(addresses)
                measured_q = self._counts_to_q(encoders)
                error = max(abs(math.degrees(a - b)) for a, b in zip(measured_q, self.q))
                if error > ARM_MISMATCH_DEG and not messagebox.askyesno(
                        "Arm", "The commanded pose differs from the measured pose by %.0f\u00b0.\n"
                               "The leg will move when streaming starts. Arm anyway?" % error):
                    return
                self.link.set_control_mode(addresses, POSITION_MODE)
                self.link.arm_all(addresses)
            except SerialError as exc:
                messagebox.showerror("Arm", str(exc))
                return
            self.log("Armed drivers %s in position mode." % addresses, "ok")
        else:
            self.log("Armed (simulation).", "ok")
        self.armed = True
        self._update_connection_ui()

    def toggle_stream(self):
        if self.streaming:
            self.stop_stream()
            return
        self.streaming = True
        if self._hw_connected():
            self.link.set_targets(self._command_counts())
            self.link.start_streaming(self.cfg.control.stream_rate_hz, feedback=True)
            self.log("Streaming position targets at %.0f Hz." % self.cfg.control.stream_rate_hz, "ok")
            if not self.armed:
                self.log("Drivers are not armed - targets are sent but motors stay passive.", "warn")
        else:
            self.sim_measured = np.array(self.q, dtype=float)
            self.log("Streaming (simulation): measured leg follows with a %.0f ms lag."
                     % (SIM_TIME_CONSTANT_S * 1000))
        self._update_connection_ui()

    def stop_stream(self):
        if self.link is not None:
            self.link.stop_streaming()
        if self.streaming:
            self.log("Streaming stopped.")
        self.streaming = False
        self.sim_measured = None
        self._update_connection_ui()
        self._mark_dirty()

    def emergency_stop(self):
        self.stop_pattern()
        self.stop_stream()
        if self._hw_connected():
            try:
                self.link.disarm_all(self._addresses())
            except SerialError as exc:
                self.log(str(exc), "error")
        if self.armed:
            self.log("Disarmed.", "warn")
        self.armed = False
        self._update_connection_ui()

    def read_encoders(self):
        if not self._hw_connected():
            self.encoder_snapshot = dict(self._command_counts())
            self.log("Simulation: encoder counts = commanded counts %s" % list(self.encoder_snapshot.values()))
        else:
            try:
                self.encoder_snapshot = self.link.read_encoders(self._addresses())
            except SerialError as exc:
                messagebox.showerror("Encoders", str(exc))
                return
            self.log("Encoders: %s" % ", ".join("%d=%d" % kv for kv in self.encoder_snapshot.items()))
        self._mark_dirty()

    def capture_zero(self):
        if not self._hw_connected():
            messagebox.showinfo("Capture zero", "Connect to the drivers first.")
            return
        if not messagebox.askokcancel("Capture zero", "Is the leg held in the reference pose "
                                                     "(each actuator at its 'Ref \u00b0')?"):
            return
        try:
            counts = self.link.read_encoders(self._addresses())
        except SerialError as exc:
            messagebox.showerror("Capture zero", str(exc))
            return
        for act, vars_ in zip(self.cfg.actuators, self.act_vars):
            act.zero_counts = int(counts[act.address])
            vars_["zero_counts"].set(str(act.zero_counts))
        self.log("Zero captured: %s (File \u2192 Save config to keep it)." % counts, "ok")
        self.solve_target(self.target)

    # ------------------------------------------------------------------- pattern

    def toggle_pattern(self):
        if self.pattern_running:
            self.stop_pattern()
        else:
            self.start_pattern()

    def _pattern_params(self):
        try:
            return (self.pattern_var.get(), max(0.2, float(self.period_var.get())), float(self.amp_var.get()),
                    float(self.lift_var.get()))
        except ValueError:
            return None

    def start_pattern(self):
        params = self._pattern_params()
        if params is None or params[0] == "Manual":
            return
        self.pattern_centre = self.target.copy()
        self.pattern_t0 = time.monotonic()
        self.pattern_running = True
        self.pattern_button.configure(text="\u25a0  Stop pattern")
        self.log("Pattern '%s' started." % params[0])

    def stop_pattern(self):
        if not self.pattern_running:
            return
        self.pattern_running = False
        self.pattern_button.configure(text="\u25b6  Start pattern")
        if self.pattern_centre is not None:
            self.solve_target(self.pattern_centre)

    def _pattern_path(self):
        params = self._pattern_params()
        if params is None:
            return None
        name, period, amplitude, lift = params
        centre = self.pattern_centre if self.pattern_running else self.target
        offsets = pattern_path(name, period, amplitude, lift)
        return [centre + np.array(o) for o in offsets] if offsets else None

    # ---------------------------------------------------------------- main loop

    def _tick(self):
        now = time.monotonic()
        dt = now - self._last_tick
        self._last_tick = now
        self._drain_link_events()
        self._poll_gamepad(min(dt, 0.1))

        if self.pattern_running:
            params = self._pattern_params()
            if params is not None:
                name, period, amplitude, lift = params
                offset = pattern_offset(name, now - self.pattern_t0, period, amplitude, lift)
                target = self.pattern_centre + np.array(offset)
                result = inverse_kinematics(target, self.cfg.geometry)
                q, limited = self._clamp_to_limits(result.q)
                self.target, self.ik_reachable, self.limited = target, result.reachable, limited
                self._set_q(q)

        if self.streaming:
            if self.sim_measured is not None:
                alpha = 1.0 - math.exp(-dt / SIM_TIME_CONSTANT_S)
                self.sim_measured += alpha * (np.array(self.q) - self.sim_measured)
            self._dirty = True
            if self._hw_connected() and not self.link.is_streaming:
                self.stop_stream()

        if self._dirty and now - self._last_draw >= 1.0 / MAX_FPS:
            self._redraw()
            self._last_draw = now
        self._tick_id = self.root.after(TICK_MS, self._tick)

    def _poll_gamepad(self, dt):
        enabled = self.pad_enabled_var.get()
        state = self.gamepad.poll() if enabled else None
        if not enabled:
            text = "Disabled"
        elif not self.gamepad.available:
            text = "XInput not available on this system"
        elif state is None:
            text = "No gamepad connected"
        else:
            text = "Connected"
        if text != self._pad_text:
            self._pad_text = text
            self.pad_status.configure(text=text)

        buttons = state.buttons if state else frozenset()
        pressed = buttons - self._pad_buttons
        self._pad_buttons = buttons
        if "B" in pressed:
            self.emergency_stop()
        if "Y" in pressed:
            self.go_home()

        try:
            speed = max(0.0, float(self.pad_speed_var.get()))
        except ValueError:
            speed = 0.0
        velocity = np.array(gamepad_foot_velocity(state, speed))
        if np.any(velocity):
            self.jog_foot(velocity * dt)

    def jog_foot(self, delta):
        """Move the foot target by delta (mm). Steps that leave the workspace are dropped, but the
        remaining axes still move so the foot slides along the boundary."""
        delta = np.asarray(delta, dtype=float)
        if self.pattern_running:
            self.pattern_centre = self.pattern_centre + delta
            return
        candidates = [delta] + [np.where(np.arange(3) == i, delta, 0.0) for i in range(3) if delta[i]]
        for step in candidates:
            target = self.target + step
            result = inverse_kinematics(target, self.cfg.geometry)
            _q, limited = self._clamp_to_limits(result.q)
            if (result.reachable and not limited) or not self.reachable:
                self.solve_target(target)
                return

    def _drain_link_events(self):
        if self.link is None:
            return
        while not self.link.events.empty():
            level, message = self.link.events.get_nowait()
            self.log(message, level)

    def _mark_dirty(self):
        self._dirty = True

    def _redraw(self):
        self._dirty = False
        measured = self.measured_q() if self.show_ghost_var.get() else None
        self.view.draw(self.cfg, self.q, self.target, self.reachable, measured_q=measured, path=self._pattern_path(),
                       show_ground=self.show_ground_var.get(), show_workspace=self.show_workspace_var.get(),
                       workspace_points=self.workspace_points)
        self._update_info(measured)
        self._update_joint_table()

    def _update_info(self, measured):
        g = self.cfg.geometry
        t, f = self.target, self.achieved
        self.info_vars["target"].set("%7.1f %7.1f %7.1f" % tuple(t))
        self.info_vars["foot"].set("%7.1f %7.1f %7.1f" % tuple(f))
        reach = math.hypot(f[0], math.sqrt(max(0.0, f[1] ** 2 + f[2] ** 2 - g.hip_offset ** 2)))
        self.info_vars["reach"].set("%.0f / %.0f mm" % (reach, g.max_reach))
        if not self.ik_reachable:
            text, color = "OUT OF WORKSPACE", BAD
        elif self.limited:
            text, color = "JOINT LIMIT", WARN
        else:
            text, color = "OK", GOOD
        self.info_vars["state"].set(text)
        self.state_label.configure(foreground=color)
        mode = "pattern" if self.pattern_running else "manual"
        link = "HW" if self._hw_connected() else "SIM"
        self.status_var.set("%s  |  %s  |  %s  |  stream %s  |  thigh %.0f  shank %.0f  hip offset %.0f mm  |  "
                            "knee %s, motor %s" % (link, "ARMED" if self.armed else "disarmed", mode,
                                                   "%.0f Hz" % self.cfg.control.stream_rate_hz if self.streaming
                                                   else "off", g.thigh, g.shank, g.hip_offset,
                                                   "backward" if g.knee_backward else "forward",
                                                   "at hip (coupled)" if self.cfg.knee_motor_at_hip else "at knee"))

    def _update_joint_table(self):
        q = self.q
        load = self.cfg.control.foot_load_n
        tau_joint = static_joint_torques(q, self.cfg.geometry, (0.0, 0.0, -load))
        tau_act = joint_to_actuator_torques(tau_joint, self.cfg.knee_motor_at_hip)
        actuators = self._actuator_angles(q)
        counts = dict(self._command_counts())
        measured = self.measured_q()
        peak = max(self.cfg.motor.peak_torque_nm, 1e-6)
        for i, act in enumerate(self.cfg.actuators):
            ratio = abs(tau_act[i]) / peak
            bar = "\u2588" * int(round(min(ratio, 1.0) * 10))
            bar = bar.ljust(10, "\u2591") + " %3.0f%%" % (ratio * 100)
            tag = "ok" if ratio < 0.6 else "warn" if ratio < 0.9 else "bad"
            measured_text = "%.1f" % math.degrees(measured[i]) if measured is not None else "\u2014"
            count_text = str(counts[act.address])
            if act.address in self.encoder_snapshot and not self.streaming:
                count_text = "%d / %d" % (counts[act.address], self.encoder_snapshot[act.address])
            self.joint_tree.item(str(i), tags=(tag,), values=(
                JOINT_NAMES[i], act.address, "%.1f" % math.degrees(q[i]), measured_text,
                "%.1f" % math.degrees(actuators[i]), count_text, "%+.2f" % tau_act[i], bar))

    # ------------------------------------------------------------------- misc

    def log(self, message, level="info"):
        stamp = time.strftime("%H:%M:%S")
        self.log_text.configure(state="normal")
        self.log_text.insert("end", "%s  %s\n" % (stamp, message), level)
        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    def open_config(self):
        path = filedialog.askopenfilename(initialdir=HERE, filetypes=(("JSON", "*.json"), ("All", "*.*")))
        if not path:
            return
        try:
            self.cfg = RigConfig.load(path)
        except (OSError, ValueError, TypeError) as exc:
            messagebox.showerror("Open config", str(exc))
            return
        self._reload_config("Loaded %s" % path)

    def save_config(self, path):
        self.cfg.port = self.port_var.get().strip()
        try:
            self.cfg.save(path)
        except OSError as exc:
            messagebox.showerror("Save config", str(exc))
            return
        self.log("Saved %s" % path, "ok")

    def save_config_as(self):
        path = filedialog.asksaveasfilename(initialdir=HERE, defaultextension=".json",
                                            filetypes=(("JSON", "*.json"),))
        if path:
            self.save_config(path)

    def reset_config(self):
        if messagebox.askokcancel("Reset", "Reset geometry, actuator mapping and control settings to defaults?"):
            self.cfg = RigConfig()
            self._reload_config("Configuration reset to defaults.")

    def _reload_config(self, message):
        self.emergency_stop()
        self._config_to_widgets()
        self._on_geometry_changed()
        self.go_home()
        self.log(message)

    def on_close(self):
        self.root.after_cancel(self._tick_id)
        try:
            self.emergency_stop()
            if self.link is not None:
                self.link.disconnect()
        finally:
            self.root.destroy()


def main():
    try:
        from ctypes import windll
        windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass
    root = tk.Tk()
    LegRigApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
