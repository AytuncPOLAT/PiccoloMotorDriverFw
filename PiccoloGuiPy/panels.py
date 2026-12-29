"""GUI panels for the Piccolo driver tool (ports of PiccoloGui/src/*_panel.cpp)."""

from collections import deque
import json
import math
import os
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, ttk

from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

import protocol as p
from serial_manager import SerialError
from torque_sensor import grams_to_torque_nm, parse_grams, scale_motor_torque
from widgets import CollapsiblePanel, ScrollableFrame

AMBER = "#ffbf00"
MANUAL_PORT_OPTION = "<manual>"


def _parse_int(text: str):
    try:
        return int(str(text).strip(), 0)
    except ValueError:
        return None


# ---------------------------------------------------------------------------
# Connection
# ---------------------------------------------------------------------------

class ConnectionPanel(CollapsiblePanel):
    def __init__(self, parent, ctx, **kwargs):
        super().__init__(parent, "Serial Connection", **kwargs)
        self.ctx = ctx
        body = self.body

        self.baud_var = tk.StringVar(value="115200")
        self.port_var = tk.StringVar()
        self.manual_port_var = tk.StringVar(value="COM3" if sys.platform.startswith("win") else "/dev/ttyACM0")
        self.address_var = tk.StringVar(value="1")
        self._last_address = 1

        ttk.Button(body, text="Refresh Ports", command=self.refresh_ports).grid(row=0, column=0, sticky="w", pady=2)
        ttk.Label(body, text="Baud").grid(row=0, column=1, sticky="e", padx=(8, 2))
        ttk.Entry(body, textvariable=self.baud_var, width=10).grid(row=0, column=2, sticky="w")

        ttk.Label(body, text="Detected Ports").grid(row=1, column=0, sticky="w")
        self.port_combo = ttk.Combobox(body, textvariable=self.port_var, state="readonly", width=24)
        self.port_combo.grid(row=1, column=1, columnspan=2, sticky="we", pady=2)

        ttk.Label(body, text="Manual Port").grid(row=2, column=0, sticky="w")
        ttk.Entry(body, textvariable=self.manual_port_var, width=26).grid(row=2, column=1, columnspan=2,
                                                                           sticky="we", pady=2)

        ttk.Label(body, text="Device Address").grid(row=3, column=0, sticky="w")
        ttk.Spinbox(body, from_=0, to=255, textvariable=self.address_var, width=8).grid(row=3, column=1,
                                                                                       sticky="w", pady=2)

        buttons = ttk.Frame(body)
        buttons.grid(row=4, column=0, columnspan=3, sticky="we", pady=(4, 0))
        ttk.Button(buttons, text="Ping", command=self.ping).pack(side="left")
        self.connect_button = ttk.Button(buttons, text="Connect", command=self.toggle_connection)
        self.connect_button.pack(side="left", padx=4)
        self.status_label = ttk.Label(buttons, text="Status: Disconnected")
        self.status_label.pack(side="left", padx=8)
        body.columnconfigure(2, weight=1)

        # Status is mirrored into the header so it is visible while minimized.
        self.header_status = ttk.Label(self.header_extra, text="Disconnected", foreground="#b00000")
        self.header_status.pack(side="right")

        self.refresh_ports(log=False)

    def device_address(self) -> int:
        value = _parse_int(self.address_var.get())
        if value is None:
            return self._last_address
        value = max(0, min(255, value))
        self._last_address = value
        return value

    def refresh_ports(self, log: bool = True):
        try:
            ports = self.ctx.serial.list_ports()
        except Exception as exc:
            ports = []
            self.ctx.log("Port enumeration failed: %s" % exc)
        self.port_combo.configure(values=ports + [MANUAL_PORT_OPTION])
        if self.port_var.get() not in ports:
            self.port_var.set(ports[0] if ports else MANUAL_PORT_OPTION)
        if log:
            self.ctx.log("Found %d COM ports." % len(ports) if ports else "No COM ports found.")

    def _target_port(self) -> str:
        selected = self.port_var.get()
        if selected and selected != MANUAL_PORT_OPTION:
            return selected
        return self.manual_port_var.get().strip()

    def toggle_connection(self):
        serial = self.ctx.serial
        if serial.is_connected:
            port_name = serial.connected_port
            self.ctx.worker.submit(serial.disconnect,
                                   lambda _r: (self.ctx.log("Disconnected from " + port_name),
                                               self.update_status()))
            return

        port = self._target_port()
        baud = _parse_int(self.baud_var.get()) or 115200
        baud = max(1200, baud)
        self.baud_var.set(str(baud))
        if not port:
            self.ctx.log("No port selected.")
            return
        self.connect_button.configure(state="disabled")

        def done(_result):
            self.ctx.log("Connected to %s @ %d" % (port, baud))
            self.update_status()

        def failed(exc):
            self.ctx.log("Connect failed: %s" % exc)
            self.update_status()

        self.ctx.worker.submit(lambda: serial.connect(port, baud, detect_bridge=True), done, failed)

    def ping(self):
        if not self.ctx.serial.is_connected:
            self.ctx.log("Ping failed: not connected.")
            return
        address = self.device_address()
        self.ctx.log("Ping TX: cmd=0 address=%d" % address)
        self.ctx.worker.submit(
            lambda: self.ctx.serial.ping(address),
            lambda latency: self.ctx.log("Ping OK: device %d (latency: %.0f ms)" % (address, latency)),
            lambda exc: self.ctx.log("Ping failed: %s" % exc))

    def update_status(self):
        connected = self.ctx.serial.is_connected
        self.connect_button.configure(text="Disconnect" if connected else "Connect", state="normal")
        text = "Connected" if connected else "Disconnected"
        self.status_label.configure(text="Status: " + text)
        port = (" (%s)" % self.ctx.serial.connected_port) if connected else ""
        self.header_status.configure(text=text + port, foreground="#007000" if connected else "#b00000")


# ---------------------------------------------------------------------------
# Jog
# ---------------------------------------------------------------------------

class JogPanel(CollapsiblePanel):
    MODES = (("Torque", p.Cmd.MOTION_TORQUE_COMMAND),
             ("Speed", p.Cmd.MOTION_SPEED_COMMAND),
             ("Position", p.Cmd.MOTION_POS_COMMAND))

    def __init__(self, parent, ctx, gamepad=None, **kwargs):
        super().__init__(parent, "Jog Control", **kwargs)
        self.ctx = ctx
        self.notebook = ttk.Notebook(self.body)
        self.notebook.pack(fill="both", expand=True)
        body = ttk.Frame(self.notebook, padding=4)
        self.notebook.add(body, text="Jog")
        self.impedance = ImpedancePanel(self.notebook, ctx, gamepad=gamepad)
        self.notebook.add(self.impedance, text="Impedance")
        self.mode_var = tk.IntVar(value=0)
        self.current = [0.0, 0.0, 0.0]

        modes = ttk.Frame(body)
        modes.pack(fill="x")
        for index, (name, _cmd) in enumerate(self.MODES):
            ttk.Radiobutton(modes, text=name, value=index, variable=self.mode_var,
                            command=self._update_label).pack(side="left", padx=(0, 8))

        inc = ttk.Frame(body)
        inc.pack(fill="x", pady=4)
        ttk.Label(inc, text="Increment").pack(side="left")
        ttk.Scale(inc, from_=1.0, to=1000.0, variable=ctx.jog_increment, orient="horizontal",
                  command=lambda _v: self._update_increment_label()).pack(side="left", fill="x", expand=True,
                                                                          padx=4)
        self.increment_label = ttk.Label(inc, width=7)
        self.increment_label.pack(side="left")

        self.value_label = ttk.Label(body, foreground="#00a000", font=("TkDefaultFont", 10, "bold"))
        self.value_label.pack(anchor="w", pady=(0, 4))

        buttons = ttk.Frame(body)
        buttons.pack()
        for text, factor in (("-100x", -100), ("-10x", -10), ("-1x", -1), ("ZERO", None),
                             ("+1x", 1), ("+10x", 10), ("+100x", 100)):
            ttk.Button(buttons, text=text, width=6, command=lambda f=factor: self.jog(f)).pack(side="left", padx=1,
                                                                                            ipady=8)
        self._update_increment_label()
        self._update_label()

    def _update_increment_label(self):
        self.increment_label.configure(text="%.1f" % self.ctx.jog_increment.get())

    def _update_label(self):
        mode = self.mode_var.get()
        self.value_label.configure(text="Current %s: %.0f" % (self.MODES[mode][0], self.current[mode]))

    def jog(self, factor):
        mode = self.mode_var.get()
        if factor is None:
            self.current[mode] = 0.0
        else:
            self.current[mode] += self.ctx.jog_increment.get() * factor
        self._update_label()

        name, command = self.MODES[mode]
        value = int(self.current[mode])
        address = self.ctx.device_address()
        self.ctx.worker.submit(
            lambda: self.ctx.serial.send_command(address, command, value),
            lambda _r: self.ctx.log("TX > Jog: Mode=%s Value=%d" % (name, value)),
            lambda exc: self.ctx.log("Jog send failed: %s" % exc))


# ---------------------------------------------------------------------------
# Impedance (gamepad)
# ---------------------------------------------------------------------------

ENCODER_COUNTS_PER_REV = 16384
IMPEDANCE_STREAM_INTERVAL_S = 0.02
IMPEDANCE_GAIN_WRITE_INTERVAL_S = 0.2
IMPEDANCE_GAIN_RAMP_TIME_S = 2.0
# The streamer stops sending when the UI has not refreshed the setpoint for this long,
# so a hung GUI still trips the firmware watchdog instead of holding a stale target.
IMPEDANCE_SETPOINT_MAX_AGE_S = 0.5
IMPEDANCE_STATUS_TEXT = {0: "Inactive", 1: "Active", 2: "Watchdog: damping", 3: "Watchdog: disarmed"}


def counts_per_joint_rad(gear_ratio: float) -> float:
    return ENCODER_COUNTS_PER_REV * gear_ratio / (2.0 * math.pi)


def impedance_setpoint(lx, ly, home_counts, position_range_rad, torque_range_nm, gear_ratio):
    """Left stick X -> target position around home [counts]; Y -> feedforward torque [mNm]."""
    target = home_counts + int(round(lx * position_range_rad * counts_per_joint_rad(gear_ratio)))
    torque = int(round(ly * torque_range_nm * 1000.0))
    return target, torque


def ramp_gain(value, stick, maximum, dt, ramp_time_s=IMPEDANCE_GAIN_RAMP_TIME_S):
    """Full stick deflection sweeps the gain over its whole range in `ramp_time_s`."""
    return max(0.0, min(maximum, value + stick * maximum * dt / ramp_time_s))


class ImpedanceStreamer:
    """Sends impedance setpoints on a dedicated thread at a fixed period.

    The Tk loop stalls during redraws (a matplotlib plot draw takes ~150-300 ms), so
    streaming from the GUI tick caused periodic pauses. The UI thread only publishes
    the latest setpoint and gain writes; results are collected with `drain()`.
    """

    def __init__(self, serial, period_s=IMPEDANCE_STREAM_INTERVAL_S,
                 max_setpoint_age_s=IMPEDANCE_SETPOINT_MAX_AGE_S, threaded=True):
        self._serial = serial
        self._period_s = period_s
        self._max_setpoint_age_s = max_setpoint_age_s
        self._threaded = threaded
        self._lock = threading.Lock()
        self._results = queue.Queue()
        self._stop_event = None
        self._address = 0
        self._setpoint = (0, 0)
        self._setpoint_time = 0.0
        self._writes = []
        self._compact = None

    @property
    def running(self) -> bool:
        return self._stop_event is not None

    def start(self, address: int, target: int, torque: int = 0):
        self.stop()
        with self._lock:
            self._address = address
            self._setpoint = (target, torque)
            self._setpoint_time = time.monotonic()
            self._writes = []
        # Each run owns its stop event, so a quick stop/start never revives the old thread.
        self._stop_event = threading.Event()
        if self._threaded:
            threading.Thread(target=self._run, args=(self._stop_event,), name="impedance-stream",
                             daemon=True).start()

    def stop(self):
        if self._stop_event is not None:
            self._stop_event.set()
            self._stop_event = None

    def set_setpoint(self, target: int, torque: int):
        with self._lock:
            self._setpoint = (target, torque)
            self._setpoint_time = time.monotonic()

    def queue_writes(self, writes):
        with self._lock:
            self._writes.extend(writes)

    def configure_compact(self, settings=None):
        """settings: (Kp Nm/rad, Kd Nm*s/rad, firmware gearbox ratio), or None for legacy."""
        with self._lock:
            self._compact = settings

    def drain(self):
        """Return (kind, payload) tuples produced since the last call; kind is "values" or "error"."""
        items = []
        while True:
            try:
                items.append(self._results.get_nowait())
            except queue.Empty:
                return items

    def cycle(self):
        with self._lock:
            if time.monotonic() - self._setpoint_time > self._max_setpoint_age_s:
                return
            address = self._address
            target, torque = self._setpoint
            writes, self._writes = self._writes, []
            compact = self._compact
        serial = self._serial
        try:
            for prop, value in writes:
                serial.write_property(address, prop, value)
            # One round trip: position + torque out, controller state back.
            if compact is None:
                values = serial.impedance_update(address, target, torque)
            else:
                kp, kd, gear_ratio = compact
                values = serial.compact_impedance_update(address, target, torque, kp, kd, gear_ratio)
            self._results.put(("values", values))
        except Exception as exc:  # reported to the UI; streaming continues
            self._results.put(("error", exc))

    def _run(self, stop_event):
        deadline = time.monotonic()
        while not stop_event.is_set():
            self.cycle()
            deadline += self._period_s
            delay = deadline - time.monotonic()
            if delay > 0:
                stop_event.wait(delay)
            else:
                deadline = time.monotonic()  # overran (e.g. a read timeout): resync instead of bursting


class ImpedancePanel(ttk.Frame):
    """Joint impedance (control mode 7) driven by an XInput gamepad.

    Left stick X: position around the home point, left stick Y: feedforward torque,
    right stick Y / X: raise or lower Kp / Kd, A: start, B: stop (disarm), X: hold here.
    """

    SLIDERS = (
        ("kp", "Kp (N\u00b7m/rad)", 0.0, 50.0, 5.0, "%.2f"),
        ("kd", "Kd (N\u00b7m\u00b7s/rad)", 0.0, 2.0, 0.1, "%.3f"),
        ("torque_limit", "Torque limit (N\u00b7m)", 0.0, 10.0, 1.0, "%.2f"),
        ("position_range", "Stick position range (rad)", 0.0, math.pi, 0.5, "%.2f"),
        ("torque_range", "Stick torque range (N\u00b7m)", 0.0, 5.0, 0.5, "%.2f"),
    )

    def __init__(self, parent, ctx, gamepad=None, streamer=None):
        super().__init__(parent, padding=4)
        self.ctx = ctx
        if gamepad is None:
            from gamepad import Gamepad
            gamepad = Gamepad()
        self.gamepad = gamepad
        self.streamer = streamer or ImpedanceStreamer(ctx.serial)

        self.streaming = False
        self.home = 0
        self.measured = {}
        self._busy = False
        self._gains_dirty = False
        self._last_gain_write = 0.0
        self._last_tick = None
        self._prev_buttons = frozenset()
        self._stick = (0.0, 0.0)

        self.vars = {}
        self._value_labels = {}
        self.gear_var = tk.DoubleVar(value=16.0)
        self.watchdog_var = tk.IntVar(value=200)
        self.compact_var = tk.BooleanVar(value=False)

        buttons = ttk.Frame(self)
        buttons.pack(fill="x")
        ttk.Button(buttons, text="Start (A)", command=self.start).pack(side="left")
        ttk.Button(buttons, text="Stop (B)", command=self.stop).pack(side="left", padx=4)
        ttk.Button(buttons, text="Hold here (X)", command=self.hold_here).pack(side="left")
        self.state_label = ttk.Label(buttons, text="Stopped", foreground="#b00000",
                                     font=("TkDefaultFont", 9, "bold"))
        self.state_label.pack(side="left", padx=8)

        gains = ttk.Frame(self)
        gains.pack(fill="x", pady=(4, 0))
        for row, (key, label, low, high, default, fmt) in enumerate(self.SLIDERS):
            var = tk.DoubleVar(value=default)
            self.vars[key] = var
            ttk.Label(gains, text=label).grid(row=row, column=0, sticky="w")
            ttk.Scale(gains, from_=low, to=high, variable=var, orient="horizontal",
                      command=lambda _v, k=key: self._on_slider(k)).grid(row=row, column=1, sticky="we", padx=4)
            value_label = ttk.Label(gains, width=7, text=fmt % default)
            value_label.grid(row=row, column=2, sticky="e")
            self._value_labels[key] = (value_label, fmt)
        gains.columnconfigure(1, weight=1)

        extra = ttk.Frame(self)
        extra.pack(fill="x", pady=2)
        ttk.Label(extra, text="Gear ratio").pack(side="left")
        self.gear_spin = ttk.Spinbox(extra, from_=1, to=200, increment=1, textvariable=self.gear_var, width=5)
        self.gear_spin.pack(side="left", padx=(2, 10))
        ttk.Label(extra, text="Watchdog (ms)").pack(side="left")
        ttk.Spinbox(extra, from_=0, to=10000, increment=50, textvariable=self.watchdog_var, width=6,
                    command=self._mark_gains_dirty).pack(side="left", padx=2)
        self.protocol_toggle = ttk.Checkbutton(self, text="Compact CAN via PiccoloZero bridge (one centered turn)",
                                               variable=self.compact_var)
        self.protocol_toggle.pack(anchor="w")
        ttk.Label(self, text="Compact: gear ratio must match motor firmware; targets outside +/-180 deg are rejected.",
                  foreground="#555").pack(anchor="w")

        view = ttk.Frame(self)
        view.pack(fill="x", pady=(2, 0))
        self.dial = tk.Canvas(view, width=150, height=150, background="white", highlightthickness=1,
                              highlightbackground="#aaa")
        self.dial.pack(side="left")
        info = ttk.Frame(view)
        info.pack(side="left", fill="y", padx=(8, 0))
        self.readout_label = ttk.Label(info, justify="left", font=("TkFixedFont", 9))
        self.readout_label.pack(anchor="w")
        pad = ttk.Frame(view)
        pad.pack(side="left", fill="y", padx=(12, 0))
        self.pad_label = ttk.Label(pad)
        self.pad_label.pack(anchor="w")
        self.sticks = tk.Canvas(pad, width=150, height=64, highlightthickness=0)
        self.sticks.pack(anchor="w", pady=(4, 0))
        ttk.Label(pad, foreground="#555", justify="left",
                  text="L-stick X: position around home\nL-stick Y: feedforward torque\n"
                       "R-stick Y / X: Kp / Kd up-down\nA start   B stop (disarm)   X hold here"
                  ).pack(anchor="w", pady=(4, 0))
        self._redraw()

    # -- parameters ---------------------------------------------------------

    def _value(self, key) -> float:
        try:
            return float(self.vars[key].get())
        except (tk.TclError, ValueError):
            return 0.0

    def _gear_ratio(self) -> float:
        try:
            return max(1.0, float(self.gear_var.get()))
        except (tk.TclError, ValueError):
            return 1.0

    def _watchdog_ms(self) -> int:
        try:
            return max(0, min(10000, int(self.watchdog_var.get())))
        except (tk.TclError, ValueError):
            return 200

    def _on_slider(self, key):
        label, fmt = self._value_labels[key]
        label.configure(text=fmt % self._value(key))
        if key in ("kp", "kd", "torque_limit"):
            self._mark_gains_dirty()

    def _mark_gains_dirty(self):
        self._gains_dirty = True

    def _gain_writes(self):
        return [(p.Prop.IMPEDANCE_KP, int(round(self._value("kp") * 1e3))),
                (p.Prop.IMPEDANCE_KD, int(round(self._value("kd") * 1e6))),
                (p.Prop.IMPEDANCE_TORQUE_LIMIT, int(round(self._value("torque_limit") * 1e3))),
                (p.Prop.IMPEDANCE_WATCHDOG_MS, self._watchdog_ms())]

    def _sync_arm_indicator(self, address: int, armed: bool):
        panel = getattr(self.ctx, "telemetry_panel", None)
        if panel is not None:
            panel.set_confirmed_armed(address, armed)

    # -- actions ------------------------------------------------------------

    def start(self):
        serial = self.ctx.serial
        if not serial.is_connected:
            self.ctx.log("Impedance start failed: not connected.")
            return
        if self.streaming or self._busy:
            return
        address = self.ctx.device_address()
        writes = self._gain_writes()
        compact = self.compact_var.get()
        settings = (self._value("kp"), self._value("kd"), self._gear_ratio()) if compact else None
        self._busy = True
        self._gains_dirty = False

        def job():
            if compact:
                serial.check_compact_bridge()
            for prop, value in writes:
                serial.write_property(address, prop, value)
            serial.write_property(address, p.Prop.DEV_CONTROL_MODE, int(p.ControllerType.IMPEDANCE))
            home = serial.read_property(address, p.Prop.MULTI_TURN_ENCODER)
            if compact:
                p.build_compact_command(home, 0.0, settings[0], settings[1], 0.0, settings[2])
            serial.set_armed(address, True)
            return home

        def done(home):
            self._busy = False
            self.home = home
            self.measured = {p.Prop.MULTI_TURN_ENCODER: home}
            self.streaming = True
            self.streamer.configure_compact(settings)
            self.streamer.start(address, home)
            self._sync_arm_indicator(address, True)
            self.ctx.log("TX > Impedance started (mode 7, armed), home = %d" % home)
            self._redraw()

        def failed(exc):
            self._busy = False
            self.ctx.log("Impedance start failed: %s" % exc)

        self.ctx.worker.submit(job, done, failed)

    def stop(self):
        was_streaming = self.streaming
        self.streaming = False
        self.streamer.stop()
        self._redraw()
        if not self.ctx.serial.is_connected:
            return
        address = self.ctx.device_address()

        def done(_r):
            self._sync_arm_indicator(address, False)
            if was_streaming:
                self.ctx.log("TX > Impedance stopped (disarmed)")

        self.ctx.worker.submit(lambda: self.ctx.serial.set_armed(address, False), done,
                               lambda exc: self.ctx.log("Impedance stop failed: %s" % exc))

    def hold_here(self):
        if not self.streaming:
            return
        address = self.ctx.device_address()

        def done(position):
            self.home = position
            self.ctx.log("Impedance home set to %d" % position)

        self.ctx.worker.submit(lambda: self.ctx.serial.read_property(address, p.Prop.MULTI_TURN_ENCODER), done,
                               lambda exc: self.ctx.log("Hold here failed: %s" % exc))

    # -- periodic -----------------------------------------------------------

    def tick(self, now: float):
        """Called every GUI tick, whether or not the tab is visible, so streaming never stalls."""
        dt = 0.0 if self._last_tick is None else max(0.0, min(0.1, now - self._last_tick))
        self._last_tick = now

        state = self.gamepad.poll()
        if state is not None:
            self._handle_gamepad(state, dt)
        else:
            self._prev_buttons = frozenset()
            self._stick = (0.0, 0.0)

        if not self.ctx.serial.is_connected:
            if self.streaming:
                self.streaming = False
                self.streamer.stop()
                self.ctx.log("Impedance streaming stopped: disconnected.")
        elif self.streaming:
            self._update_stream(now)
        elif not self._busy and self._gains_dirty and now - self._last_gain_write >= IMPEDANCE_GAIN_WRITE_INTERVAL_S:
            self._last_gain_write = now
            self._write_gains()
        self._redraw(state)

    def _handle_gamepad(self, state, dt):
        pressed = state.buttons - self._prev_buttons
        self._prev_buttons = state.buttons
        if "B" in pressed:
            self.stop()
        elif "A" in pressed:
            self.start()
        elif "X" in pressed:
            self.hold_here()
        self._stick = (state.lx, state.ly)

        for key, stick in (("kp", state.ry), ("kd", state.rx)):
            if stick:
                maximum = next(s[3] for s in self.SLIDERS if s[0] == key)
                self.vars[key].set(ramp_gain(self._value(key), stick, maximum, dt))
                self._on_slider(key)

    def _update_stream(self, now: float):
        """Publish the latest setpoint to the streamer thread and apply its read-back results."""
        target, torque = impedance_setpoint(self._stick[0], self._stick[1], self.home,
                                            self._value("position_range"), self._value("torque_range"),
                                            self._gear_ratio())
        if self.compact_var.get():
            self.streamer.configure_compact((self._value("kp"), self._value("kd"), self._gear_ratio()))
        self.streamer.set_setpoint(target, torque)
        if self._gains_dirty and now - self._last_gain_write >= IMPEDANCE_GAIN_WRITE_INTERVAL_S:
            self._last_gain_write = now
            self._gains_dirty = False
            writes = self._gain_writes()
            if self.compact_var.get():
                writes = [(prop, value) for prop, value in writes
                          if prop not in (p.Prop.IMPEDANCE_KP, p.Prop.IMPEDANCE_KD)]
            self.streamer.queue_writes(writes)

        for kind, payload in self.streamer.drain():
            if kind == "error":
                self.ctx.log("Impedance stream failed: %s" % payload)
                if self.compact_var.get():
                    self.stop()
                    break
                continue
            self.measured = payload
            if payload.get(p.Prop.IMPEDANCE_STATUS) == 3 and self.streaming:
                self.streaming = False
                self.streamer.stop()
                self._sync_arm_indicator(self.ctx.device_address(), False)
                self.ctx.log("Impedance watchdog disarmed the driver.")
                break

    def shutdown(self):
        self.streamer.stop()

    def _write_gains(self):
        serial = self.ctx.serial
        address = self.ctx.device_address()
        writes = self._gain_writes()
        self._gains_dirty = False
        self._busy = True

        def job():
            for prop, value in writes:
                serial.write_property(address, prop, value)

        def finished(_r=None):
            self._busy = False

        def failed(exc):
            finished()
            self.ctx.log("Impedance gain write failed: %s" % exc)

        self.ctx.worker.submit(job, finished, failed)

    # -- drawing ------------------------------------------------------------

    def _redraw(self, state=None):
        locked = self.streaming or self._busy
        self.protocol_toggle.configure(state="disabled" if locked else "normal")
        self.gear_spin.configure(state="disabled" if locked else "normal")
        if self.streaming:
            self.state_label.configure(text="Streaming", foreground="#007000")
        else:
            self.state_label.configure(text="Stopped", foreground="#b00000")

        counts_per_rad = counts_per_joint_rad(self._gear_ratio())
        target_rad = self._stick[0] * self._value("position_range")
        measured = self.measured
        encoder = measured.get(p.Prop.MULTI_TURN_ENCODER)
        actual_rad = None if encoder is None else (encoder - self.home) / counts_per_rad

        def show(prop, scale, fmt):
            value = measured.get(prop)
            return "--" if value is None else fmt % (p.to_int32(value) * scale)

        status = measured.get(p.Prop.IMPEDANCE_STATUS)
        self.readout_label.configure(text=(
            "Target  : %+.3f rad\n" % target_rad +
            "Actual  : %s rad\n" % ("--" if actual_rad is None else "%+.3f" % actual_rad) +
            "Torque  : %s N\u00b7m\n" % show(p.Prop.IMPEDANCE_JOINT_TORQUE, 1e-3, "%+.3f") +
            "Velocity: %s rad/s\n" % show(p.Prop.IMPEDANCE_JOINT_VELOCITY, 1e-3, "%+.3f") +
            "Feedfwd : %+.2f N\u00b7m\n" % (self._stick[1] * self._value("torque_range")) +
            "Status  : %s" % IMPEDANCE_STATUS_TEXT.get(status, "--")))

        if not self.gamepad.available:
            pad_text = "Gamepad: XInput not available"
        elif state is None:
            pad_text = "Gamepad: not found (set F710 switch to X)"
        else:
            pad_text = "Gamepad: connected"
        self.pad_label.configure(text=pad_text)

        self._draw_dial(target_rad, actual_rad)
        self._draw_sticks(state)

    def _draw_dial(self, target_rad, actual_rad):
        c = self.dial
        c.delete("all")
        cx, cy, r = 75, 75, 62
        span = self._value("position_range")
        if span > 0:
            # Angles are drawn from "down" (hanging leg), positive counter-clockwise.
            start = -90 - math.degrees(span)
            c.create_arc(cx - r, cy - r, cx + r, cy + r, start=start, extent=2 * math.degrees(span),
                         style="pieslice", fill="#eef4ff", outline="#c8d6f0")
        c.create_oval(cx - r, cy - r, cx + r, cy + r, outline="#999")

        def needle(angle, color, width):
            x = cx + r * math.sin(angle)
            y = cy + r * math.cos(angle)
            c.create_line(cx, cy, x, y, fill=color, width=width, capstyle="round")

        needle(target_rad, "#999999", 2)
        if actual_rad is not None:
            needle(actual_rad, "#1060d0", 4)
        c.create_oval(cx - 4, cy - 4, cx + 4, cy + 4, fill="#333")
        c.create_text(4, 4, anchor="nw", text="target", fill="#888", font=("TkDefaultFont", 7))
        c.create_text(4, 14, anchor="nw", text="actual", fill="#1060d0", font=("TkDefaultFont", 7))

    def _draw_sticks(self, state):
        c = self.sticks
        c.delete("all")
        size = 56
        for index, (label, x, y) in enumerate((("L", state.lx if state else 0.0, state.ly if state else 0.0),
                                                ("R", state.rx if state else 0.0, state.ry if state else 0.0))):
            left = 4 + index * (size + 20)
            c.create_rectangle(left, 4, left + size, 4 + size, outline="#999")
            c.create_text(left + size + 8, 10, text=label, fill="#666")
            px = left + size / 2 + x * size / 2
            py = 4 + size / 2 - y * size / 2
            c.create_oval(px - 4, py - 4, px + 4, py + 4, fill="#d04010" if state else "#ccc", outline="")


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

class _ConfigRow:
    def __init__(self, panel, parent, item: p.ConfigItem, row: int):
        self.panel = panel
        self.item = item
        self.options = p.gate_options(item.prop) if p.is_gate_driver_setting(item.prop) else []

        ttk.Label(parent, text=item.label).grid(row=row, column=0, sticky="w", padx=(4, 8), pady=1)
        if self.options:
            self.var = tk.StringVar()
            self.widget = ttk.Combobox(parent, textvariable=self.var, state="readonly", width=16,
                                       values=[label for _v, label in self.options])
            self.widget.bind("<<ComboboxSelected>>", lambda _e: self.commit())
        elif item.prop in p.BOOLEAN_PROPERTIES:
            self.var = tk.IntVar()
            self.widget = ttk.Checkbutton(parent, variable=self.var, command=self.commit)
        elif item.prop in p.DISPLAY_ONLY_PROPERTIES:
            self.var = tk.StringVar()
            self.widget = ttk.Label(parent, textvariable=self.var, width=18)
        else:
            self.var = tk.StringVar()
            self.widget = ttk.Entry(parent, textvariable=self.var, width=18)
        self.widget.grid(row=row, column=1, sticky="w", pady=1)

        ttk.Button(parent, text="R", width=3, command=lambda: panel.read_item(self)).grid(row=row, column=2, padx=1)
        write = ttk.Button(parent, text="W", width=3, command=lambda: panel.write_item(self))
        write.grid(row=row, column=3, padx=1)
        if not p.is_writable(item.prop):
            write.state(["disabled"])
        self.refresh()

    def refresh(self):
        value = self.item.value
        if self.options:
            labels = [label for v, label in self.options if v == value]
            self.var.set(labels[0] if labels else "Unknown (%d)" % value)
        elif self.item.prop in p.BOOLEAN_PROPERTIES:
            self.var.set(1 if value else 0)
        else:
            self.var.set(str(value))

    def commit(self) -> bool:
        """Copy the widget value into the item. Returns False if the entry is invalid."""
        if self.options:
            for value, label in self.options:
                if label == self.var.get():
                    self.item.value = value
            return True
        if self.item.prop in p.BOOLEAN_PROPERTIES:
            self.item.value = 1 if self.var.get() else 0
            return True
        if self.item.prop in p.DISPLAY_ONLY_PROPERTIES:
            return True
        value = _parse_int(self.var.get())
        if value is None or not -0x80000000 <= value <= 0xFFFFFFFF:
            return False
        self.item.value = p.to_int32(value)
        return True


class ConfigurationPanel(CollapsiblePanel):
    def __init__(self, parent, ctx, **kwargs):
        super().__init__(parent, "Configuration (SystemData PROPERTY)", **kwargs)
        self.ctx = ctx
        self.items = p.build_config_items()
        self.rows = []
        self.config_path = os.path.join(os.getcwd(), "config.json")

        toolbar = ttk.Frame(self.body)
        toolbar.pack(fill="x", pady=(0, 4))
        ttk.Button(toolbar, text="Read All", command=self.read_all).pack(side="left")
        ttk.Button(toolbar, text="Store", command=self.store).pack(side="left", padx=4)
        ttk.Button(toolbar, text="Save Configuration", command=self.save).pack(side="left")
        ttk.Button(toolbar, text="Load Configuration", command=self.load).pack(side="left", padx=4)
        ttk.Separator(self.body, orient="horizontal").pack(fill="x")

        scroll = ScrollableFrame(self.body)
        scroll.pack(fill="both", expand=True)
        for category in p.Category:
            items = [i for i in self.items if i.category == category]
            if not items:
                continue
            section = CollapsiblePanel(scroll.inner, p.CATEGORY_LABELS[category])
            section.pack_panel(fill="x", pady=2, padx=2)
            grid = section.body
            row = 0
            if category == p.Category.GATE_DRIVER:
                for text in ("DRV8353S only. W applies immediately; Store saves to flash. Changing drive "
                             "strength or gain while driving can disturb motor control.",
                             "Status: 0=OK, 1=unsupported, 2=invalid value, 3=SPI/readback failure."):
                    ttk.Label(grid, text=text, wraplength=480, foreground="#555").grid(
                        row=row, column=0, columnspan=4, sticky="w", padx=4)
                    row += 1
            for item in items:
                self.rows.append(_ConfigRow(self, grid, item, row))
                row += 1

    def _row_for(self, prop):
        return next(r for r in self.rows if r.item.prop == prop)

    def _require_connection(self, action: str, label: str = "") -> bool:
        if self.ctx.serial.is_connected:
            return True
        self.ctx.log("%s failed%s: not connected." % (action, (" for " + label) if label else ""))
        return False

    def read_item(self, row: _ConfigRow):
        item = row.item
        if not self._require_connection("Read", item.label):
            return
        address = self.ctx.device_address()

        def done(value):
            item.value = value
            row.refresh()
            self.ctx.log("Read %s = %d" % (item.label, value))

        self.ctx.worker.submit(lambda: self.ctx.serial.read_property(address, item.prop), done,
                               lambda exc: self.ctx.log("Read failed for %s: %s" % (item.label, exc)))

    def write_item(self, row: _ConfigRow):
        item = row.item
        if not self._require_connection("Write", item.label):
            return
        if not p.is_writable(item.prop):
            self.ctx.log("Write skipped for %s: property is read-only." % item.label)
            return
        if not row.commit():
            self.ctx.log("Write failed for %s: invalid value '%s'." % (item.label, row.var.get()))
            return
        address, prop, value, label = self.ctx.device_address(), item.prop, item.value, item.label
        serial = self.ctx.serial

        def job():
            gate = p.is_gate_driver_setting(prop)
            if gate:
                try:
                    driver_type = serial.read_property(address, p.Prop.GATE_DRIVER_TYPE)
                except SerialError as exc:
                    raise SerialError("Gate driver detection failed: %s" % exc) from exc
                if driver_type != p.GATE_DRIVER_8353:
                    raise SerialError("Gate configuration requires DRV8353S firmware with gate "
                                      "configuration support.")
            serial.write_property(address, prop, value)
            if gate:
                try:
                    status = serial.read_property(address, p.Prop.GATE_CONFIG_STATUS)
                    readback = serial.read_property(address, prop)
                except SerialError as exc:
                    raise SerialError("Gate configuration verification failed: %s" % exc) from exc
                if status != p.GateConfigStatus.OK or readback != value:
                    reason = p.GATE_STATUS_REASONS.get(status, "value mismatch")
                    raise SerialError("Write failed for %s: %s" % (label, reason))
                return status
            return None

        def done(status):
            if status is not None:
                status_item = self._row_for(p.Prop.GATE_CONFIG_STATUS)
                status_item.item.value = status
                status_item.refresh()
            self.ctx.log("Wrote %s = %d" % (label, value))

        def failed(exc):
            message = str(exc)
            self.ctx.log(message if message.startswith(("Gate", "Write failed")) else
                         "Write failed for %s: %s" % (label, message))

        self.ctx.worker.submit(job, done, failed)

    def read_all(self):
        if not self._require_connection("Read all"):
            return
        address = self.ctx.device_address()
        props = [(i.prop, i.label) for i in self.items]
        serial = self.ctx.serial

        def job():
            values = {}
            for prop, label in props:
                try:
                    values[prop] = serial.read_property(address, prop)
                except SerialError as exc:
                    self.ctx.log("Read failed for %s: %s" % (label, exc))
            return values

        def done(values):
            for row in self.rows:
                if row.item.prop in values:
                    row.item.value = values[row.item.prop]
                    row.refresh()
            self.ctx.log("Read all completed: %d/%d fields updated." % (len(values), len(self.items)))

        self.ctx.worker.submit(job, done, lambda exc: self.ctx.log("Read all failed: %s" % exc))

    def store(self):
        if not self._require_connection("Store"):
            return
        address = self.ctx.device_address()
        self.ctx.worker.submit(lambda: self.ctx.serial.store_to_flash(address),
                               lambda _r: self.ctx.log("Store command sent successfully."),
                               lambda exc: self.ctx.log("Store failed: %s" % exc))

    def _commit_all(self) -> bool:
        ok = True
        for row in self.rows:
            if not row.commit():
                self.ctx.log("Invalid value for %s: '%s'" % (row.item.label, row.var.get()))
                ok = False
        return ok

    def save(self):
        if not self._commit_all():
            self.ctx.log("Save aborted: fix invalid values first.")
            return
        path = filedialog.asksaveasfilename(
            parent=self, title="Save Configuration", defaultextension=".json",
            initialdir=os.path.dirname(self.config_path), initialfile=os.path.basename(self.config_path),
            filetypes=[("JSON", "*.json"), ("All files", "*.*")])
        if not path:
            return
        try:
            with open(path, "w", encoding="utf-8") as handle:
                json.dump(p.config_to_json_dict(self.items), handle, indent=2)
                handle.write("\n")
        except OSError as exc:
            self.ctx.log("Failed to open file for saving: %s (%s)" % (path, exc))
            return
        self.config_path = path
        self.ctx.log("Configuration saved to " + path)

    def load(self):
        path = filedialog.askopenfilename(
            parent=self, title="Load Configuration", initialdir=os.path.dirname(self.config_path),
            initialfile=os.path.basename(self.config_path),
            filetypes=[("JSON", "*.json"), ("All files", "*.*")])
        if not path:
            return
        try:
            with open(path, "r", encoding="utf-8") as handle:
                data = json.load(handle)
        except (OSError, ValueError) as exc:
            self.ctx.log("Failed to load configuration from %s: %s" % (path, exc))
            return
        count = p.apply_config_json_dict(self.items, data)
        for row in self.rows:
            row.refresh()
        self.config_path = path
        self.ctx.log("Configuration loaded from %s: %d values loaded." % (path, count))


# ---------------------------------------------------------------------------
# Plots
# ---------------------------------------------------------------------------

class PlotPanel(ttk.Frame):
    WINDOWS = (5, 10, 30, 60)
    SERIES = (("Multi-Turn Encoder", "Encoder (counts)", "multi_turn_encoder"),
              ("Speed", "Speed", "speed"),
              ("Torque", "Torque", "torque"))

    def __init__(self, parent, ctx):
        super().__init__(parent)
        self.ctx = ctx
        self.window_var = tk.IntVar(value=10)
        self._drawn_version = -1

        top = ttk.Frame(self)
        top.pack(fill="x")
        ttk.Label(top, text="Time window:").pack(side="left")
        for seconds in self.WINDOWS:
            ttk.Radiobutton(top, text="%ds" % seconds, value=seconds, variable=self.window_var,
                            command=lambda: ctx.telemetry.set_time_window(self.window_var.get())
                            ).pack(side="left", padx=2)
        ctx.telemetry.set_time_window(self.window_var.get())

        self.figure = Figure(figsize=(6, 6), dpi=100, constrained_layout=True)
        self.axes = self.figure.subplots(3, 1, sharex=True)
        self.lines = []
        for ax, (title, ylabel, _key) in zip(self.axes, self.SERIES):
            ax.set_title(title, fontsize=9)
            ax.set_ylabel(ylabel, fontsize=8)
            ax.grid(True, alpha=0.3)
            ax.tick_params(labelsize=8)
            (line,) = ax.plot([], [], color=AMBER, linewidth=1.2)
            self.lines.append(line)
        self.axes[-1].set_xlabel("Time (s)", fontsize=8)
        self.waiting_text = self.axes[0].text(0.5, 0.5, "Waiting for telemetry data...", ha="center",
                                              va="center", transform=self.axes[0].transAxes, color="#888")
        self.canvas = FigureCanvasTkAgg(self.figure, master=self)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)

    def refresh(self):
        telemetry = self.ctx.telemetry
        if telemetry.version == self._drawn_version:
            return
        self._drawn_version = telemetry.version
        t = list(telemetry.t)
        self.waiting_text.set_visible(not t)
        for ax, line, (_title, _ylabel, key) in zip(self.axes, self.lines, self.SERIES):
            line.set_data(t, list(telemetry.channels[key]))
            if t:
                ax.relim()
                ax.autoscale_view()
        if t:
            right = t[-1]
            self.axes[0].set_xlim(max(t[0], right - telemetry.time_window_s), right if right > t[0] else t[0] + 1)
        self.canvas.draw_idle()


# ---------------------------------------------------------------------------
# Cartesian (2-link planar arm)
# ---------------------------------------------------------------------------

class CartesianPanel(ttk.Frame):
    def __init__(self, parent, ctx):
        super().__init__(parent)
        self.ctx = ctx
        self.link1 = tk.DoubleVar(value=100.0)
        self.link2 = tk.DoubleVar(value=100.0)
        self.elbow_positive = tk.BooleanVar(value=True)
        self.x = tk.DoubleVar(value=0.0)
        self.y = tk.DoubleVar(value=0.0)
        self.z = tk.DoubleVar(value=0.0)
        self._grabbed = False
        self._grab_offset = (0.0, 0.0)
        self._prev_angles = None
        self._view = None

        form = ttk.Frame(self)
        form.pack(fill="x")
        for column, (text, var) in enumerate((("Link 1 length", self.link1), ("Link 2 length", self.link2))):
            ttk.Label(form, text=text).grid(row=0, column=column * 2, sticky="w", padx=(12 * column, 0))
            spin = ttk.Spinbox(form, from_=1, to=10000, increment=1, textvariable=var, width=8,
                               command=self.update_view)
            spin.grid(row=0, column=column * 2 + 1, sticky="w")
            spin.bind("<Return>", lambda _e: self.update_view())
            spin.bind("<FocusOut>", lambda _e: self.update_view())
        ttk.Checkbutton(form, text="Elbow positive", variable=self.elbow_positive,
                        command=self.update_view).grid(row=0, column=4, padx=(12, 0))

        self.sliders = {}
        for row, (name, var) in enumerate((("X", self.x), ("Y", self.y), ("Z", self.z)), start=1):
            ttk.Label(form, text=name).grid(row=row, column=0, sticky="w")
            scale = ttk.Scale(form, variable=var, orient="horizontal", command=lambda _v: self.update_view())
            scale.grid(row=row, column=1, columnspan=4, sticky="we")
            value_label = ttk.Label(form, width=7)
            value_label.grid(row=row, column=5)
            self.sliders[name] = (scale, value_label, var)
        self.sliders["Z"][0].configure(from_=-1000.0, to=1000.0)
        form.columnconfigure(4, weight=1)

        self.canvas = tk.Canvas(self, background="#1e2228", highlightthickness=1, highlightbackground="#444")
        self.canvas.pack(fill="both", expand=True, pady=(4, 0))
        self.canvas.bind("<Configure>", lambda _e: self.update_view())
        self.canvas.bind("<ButtonPress-1>", self._on_press)
        self.canvas.bind("<B1-Motion>", self._on_drag)
        self.canvas.bind("<ButtonRelease-1>", lambda _e: setattr(self, "_grabbed", False))

    def _lengths(self):
        try:
            l1 = max(1.0, float(self.link1.get()))
            l2 = max(1.0, float(self.link2.get()))
        except (tk.TclError, ValueError):
            l1, l2 = 100.0, 100.0
        return l1, l2

    @staticmethod
    def clamp_target(x, y, l1, l2):
        reach, min_reach = l1 + l2, abs(l1 - l2)
        dist = math.hypot(x, y)
        if dist > reach:
            return x * reach / dist, y * reach / dist
        if 1e-6 < dist < min_reach:
            return x * min_reach / dist, y * min_reach / dist
        if dist <= 1e-6:
            return min_reach, 0.0
        return x, y

    @staticmethod
    def inverse_kinematics(x, y, l1, l2, elbow_positive=True):
        dist = math.hypot(x, y)
        cos2 = max(-1.0, min(1.0, (dist * dist - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)))
        angle2 = math.acos(cos2)
        if not elbow_positive:
            angle2 = -angle2
        k1 = l1 + l2 * cos2
        k2 = l2 * math.sin(angle2)
        angle1 = math.atan2(y, x) - math.atan2(k2, k1)
        return angle1, angle2

    def update_view(self):
        l1, l2 = self._lengths()
        reach = l1 + l2
        for name in ("X", "Y"):
            self.sliders[name][0].configure(from_=-reach, to=reach)
        x, y = self.clamp_target(self.x.get(), self.y.get(), l1, l2)
        self.x.set(x)
        self.y.set(y)
        for _name, (_scale, label, var) in self.sliders.items():
            label.configure(text="%.0f" % var.get())

        angle1, angle2 = self.inverse_kinematics(x, y, l1, l2, self.elbow_positive.get())
        self._draw(x, y, l1, l2, angle1, angle2)
        # The first computed pose is only a baseline: commands are sent on user changes, never on display.
        if self._prev_angles is None:
            self._prev_angles = (angle1, angle2)
        else:
            self._send_if_changed(angle1, angle2)

    def _draw(self, x, y, l1, l2, angle1, angle2):
        c = self.canvas
        width, height = max(150, c.winfo_width()), max(150, c.winfo_height())
        reach = l1 + l2
        display_range = max(reach * 1.15, 100.0)
        scale = min((width - 20) / (display_range * 2), (height - 20) / (display_range * 2))
        cx, cy = width / 2, height / 2
        self._view = (cx, cy, scale)

        def to_screen(wx, wy):
            return cx + wx * scale, cy - wy * scale

        c.delete("all")
        c.create_line(cx - display_range * scale, cy, cx + display_range * scale, cy, fill="#808080", width=2)
        c.create_line(cx, cy - display_range * scale, cx, cy + display_range * scale, fill="#808080", width=2)
        r = reach * scale
        c.create_oval(cx - r, cy - r, cx + r, cy + r, outline="#555")
        j1 = to_screen(l1 * math.cos(angle1), l1 * math.sin(angle1))
        eff = to_screen(x, y)
        c.create_line(cx, cy, *j1, fill="#e63333", width=4)
        c.create_line(*j1, *eff, fill="#33b333", width=4)
        for (px, py), radius, color in (((cx, cy), 6, "#808080"), (j1, 6, "#e63333"), (eff, 8, "#3373e6")):
            c.create_oval(px - radius, py - radius, px + radius, py + radius, fill=color, outline="")
        c.create_text(8, height - 12, anchor="w", fill="white",
                      text="\u03b81=%.1f\u00b0  \u03b82=%.1f\u00b0  dist=%.0f"
                           % (math.degrees(angle1), math.degrees(angle2), math.hypot(x, y)))
        self._effector_screen = eff

    def _on_press(self, event):
        ex, ey = getattr(self, "_effector_screen", (None, None))
        if ex is not None and (event.x - ex) ** 2 + (event.y - ey) ** 2 <= 100:
            self._grabbed = True
            self._grab_offset = (ex - event.x, ey - event.y)

    def _on_drag(self, event):
        if not self._grabbed or self._view is None:
            return
        cx, cy, scale = self._view
        sx, sy = event.x + self._grab_offset[0], event.y + self._grab_offset[1]
        self.x.set((sx - cx) / scale)
        self.y.set((cy - sy) / scale)
        self.update_view()

    def _send_if_changed(self, angle1, angle2):
        prev1, prev2 = self._prev_angles
        if angle1 == prev1 and angle2 == prev2:
            return
        increment = self.ctx.jog_increment.get()
        commands = []
        if angle1 != prev1:
            commands.append((2, int(-angle1 * increment * 2 * 180.0 / math.pi)))
        if angle2 != prev2:
            commands.append((3, int((angle2 + angle1) * increment * 2 * 180.0 / math.pi)))
        self._prev_angles = (angle1, angle2)
        self.ctx.send_cartesian(commands)


# ---------------------------------------------------------------------------
# Cogging
# ---------------------------------------------------------------------------

class CoggingPanel(ttk.Frame):
    CHUNKS_PER_JOB = 4

    def __init__(self, parent, ctx):
        super().__init__(parent)
        self.ctx = ctx
        self.status = 0
        self.progress = 0
        self.error = 0
        self.next_map_index = 0
        self.next_poll_time = 0.0
        self.download_started = False
        self.download_failed = False
        self.map_loaded = False
        self.torque_map = []
        self._busy = False

        ttk.Label(self, text="Calibration moves one mechanical revolution forward in 15 seconds, then returns in "
                             "15 seconds.", wraplength=520).pack(anchor="w")
        self.start_button = ttk.Button(self, text="Start Calibration", command=self.start)
        self.start_button.pack(anchor="w", pady=4)
        self.status_label = ttk.Label(self)
        self.status_label.pack(anchor="w")
        self.progressbar = ttk.Progressbar(self, maximum=p.COGGING_MAP_SIZE * 2)
        self.progressbar.pack(fill="x", pady=2)
        self.samples_label = ttk.Label(self)
        self.samples_label.pack(anchor="w")
        self.error_label = ttk.Label(self, foreground="#b00000")
        self.error_label.pack(anchor="w")

        self.figure = Figure(figsize=(6, 3), dpi=100, constrained_layout=True)
        self.ax = self.figure.add_subplot(111)
        self.ax.set_title("Cogging Compensation", fontsize=9)
        self.ax.set_xlabel("12-bit encoder index", fontsize=8)
        self.ax.set_ylabel("Torque compensation", fontsize=8)
        self.ax.grid(True, alpha=0.3)
        (self.map_line,) = self.ax.plot([], [], linewidth=1.0)
        self.canvas = FigureCanvasTkAgg(self.figure, master=self)
        self.canvas.get_tk_widget().pack(fill="both", expand=True, pady=(4, 0))
        self._update_labels()

    def start(self):
        address = self.ctx.device_address()

        def done(_r):
            self.status = p.CoggingStatus.RUNNING
            self.progress = 0
            self.error = p.CoggingError.NONE
            self.next_map_index = 0
            self.download_started = self.download_failed = self.map_loaded = False
            self.torque_map = []
            self.next_poll_time = 0.0
            self.map_line.set_data([], [])
            self.canvas.draw_idle()
            self.ctx.log("TX > Cogging calibration started (control mode 6)")
            self._update_labels()

        self.ctx.worker.submit(
            lambda: self.ctx.serial.write_property(address, p.Prop.DEV_CONTROL_MODE,
                                                   p.ControllerType.COGGING_CALIBRATION),
            done, lambda exc: self.ctx.log("Cogging calibration start failed: %s" % exc))

    def tick(self, now: float):
        """Called periodically while the Cogging tab is visible."""
        serial = self.ctx.serial
        self._update_labels()
        if not serial.is_connected or self._busy:
            return
        address = self.ctx.device_address()

        if self.download_started and not self.download_failed and not self.map_loaded:
            self._busy = True
            first = self.next_map_index

            def job():
                chunks = []
                index = first
                for _ in range(self.CHUNKS_PER_JOB):
                    if index >= p.COGGING_MAP_SIZE:
                        break
                    samples = serial.read_cogging_chunk(address, index)
                    chunks.append(samples)
                    index += len(samples)
                return chunks

            self.ctx.worker.submit(job, self._on_chunks, self._on_chunk_error)
            return

        if now < self.next_poll_time:
            return
        self.next_poll_time = now + 0.25
        self._busy = True

        def poll():
            values = {}
            for prop in (p.Prop.COGGING_CALIBRATION_STATUS, p.Prop.COGGING_CALIBRATION_PROGRESS,
                         p.Prop.COGGING_CALIBRATION_ERROR):
                try:
                    values[prop] = serial.read_property(address, prop)
                except SerialError:
                    pass
            return values

        self.ctx.worker.submit(poll, self._on_status, lambda _exc: setattr(self, "_busy", False))

    def _on_status(self, values):
        self._busy = False
        self.status = values.get(p.Prop.COGGING_CALIBRATION_STATUS, self.status)
        self.progress = values.get(p.Prop.COGGING_CALIBRATION_PROGRESS, self.progress)
        self.error = values.get(p.Prop.COGGING_CALIBRATION_ERROR, self.error)
        if self.status == p.CoggingStatus.COMPLETE and not self.download_started and not self.download_failed:
            self.torque_map = [0.0] * p.COGGING_MAP_SIZE
            self.next_map_index = 0
            self.download_started = True
            self.map_loaded = False
        self._update_labels()

    def _on_chunks(self, chunks):
        self._busy = False
        for samples in chunks:
            for value in samples:
                self.torque_map[self.next_map_index] = float(value)
                self.next_map_index += 1
        if self.next_map_index >= p.COGGING_MAP_SIZE:
            self.map_loaded = True
            self.ctx.log("RX < Cogging map download complete (%d samples)" % p.COGGING_MAP_SIZE)
            self.map_line.set_data(range(len(self.torque_map)), self.torque_map)
            self.ax.relim()
            self.ax.autoscale_view()
            self.canvas.draw_idle()
        self._update_labels()

    def _on_chunk_error(self, exc):
        self._busy = False
        self.download_failed = True
        self.ctx.log("Cogging map download failed: %s" % exc)
        self._update_labels()

    def _update_labels(self):
        status_text = {p.CoggingStatus.RUNNING: "Collecting",
                       p.CoggingStatus.COMPLETE: "Complete" if self.map_loaded else "Reading map",
                       p.CoggingStatus.FAILED: "Failed"}.get(self.status, "Idle")
        self.status_label.configure(text="Status: " + status_text)
        total = p.COGGING_MAP_SIZE * 2
        self.progressbar.configure(value=max(0, min(total, self.progress)))
        self.samples_label.configure(text="Directional samples: %d / %d" % (self.progress, total))
        if self.error == p.CoggingError.INTERRUPTED:
            self.error_label.configure(text="Calibration stopped before all encoder bins were sampled.")
        elif self.error == p.CoggingError.TRAVEL_LIMIT:
            self.error_label.configure(text="Calibration failed: one direction did not visit every encoder bin.")
        else:
            self.error_label.configure(text="")
        can_start = self.ctx.serial.is_connected and self.status != p.CoggingStatus.RUNNING
        self.start_button.state(["!disabled"] if can_start else ["disabled"])


# ---------------------------------------------------------------------------
# External torque sensor
# ---------------------------------------------------------------------------

class TorqueCalibrationPanel(ttk.Frame):
    PLOT_REFRESH_INTERVAL_S = 0.1
    PLOT_WINDOW_S = 60.0
    PLOT_CAPACITY = 6000

    def __init__(self, parent, ctx):
        super().__init__(parent, padding=8)
        self.ctx = ctx
        self._poll_busy = False
        self._connection_busy = False
        self._grams = None
        self.plot_enabled_var = tk.BooleanVar(value=False)
        self._last_plot_refresh = 0.0
        self._plot_start = time.monotonic()
        self._external_times = deque(maxlen=self.PLOT_CAPACITY)
        self._external_grams = deque(maxlen=self.PLOT_CAPACITY)
        self._motor_times = deque(maxlen=self.PLOT_CAPACITY)
        self._motor_raw = deque(maxlen=self.PLOT_CAPACITY)
        self._plot_dirty = True

        connection = ttk.LabelFrame(self, text="Torque sensor connection", padding=8)
        connection.pack(fill="x")

        ttk.Button(connection, text="Refresh Ports", command=self.refresh_ports).grid(
            row=0, column=0, sticky="w", pady=2)
        ttk.Label(connection, text="Baud").grid(row=0, column=1, sticky="e", padx=(8, 2))
        self.baud_var = tk.StringVar(value="115200")
        ttk.Entry(connection, textvariable=self.baud_var, width=10).grid(row=0, column=2, sticky="w")

        ttk.Label(connection, text="Detected Port").grid(row=1, column=0, sticky="w")
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(connection, textvariable=self.port_var, state="readonly", width=24)
        self.port_combo.grid(row=1, column=1, columnspan=2, sticky="we", pady=2)

        ttk.Label(connection, text="Manual Port").grid(row=2, column=0, sticky="w")
        self.manual_port_var = tk.StringVar(
            value="COM3" if sys.platform.startswith("win") else "/dev/ttyACM0")
        ttk.Entry(connection, textvariable=self.manual_port_var, width=26).grid(
            row=2, column=1, columnspan=2, sticky="we", pady=2)

        actions = ttk.Frame(connection)
        actions.grid(row=3, column=0, columnspan=3, sticky="we", pady=(4, 0))
        self.connect_button = ttk.Button(actions, text="Connect", command=self.toggle_connection)
        self.connect_button.pack(side="left")
        self.status_label = ttk.Label(actions, text="Disconnected")
        self.status_label.pack(side="left", padx=8)
        connection.columnconfigure(2, weight=1)

        reading = ttk.LabelFrame(self, text="Live reading", padding=8)
        reading.pack(fill="x", pady=(12, 0))
        ttk.Checkbutton(reading, text="Enable", variable=self.plot_enabled_var,
                        command=self._on_plot_enabled_changed).grid(
            row=0, column=3, rowspan=2, sticky="w", padx=(16, 0))
        ttk.Label(reading, text="Arm length").grid(row=0, column=0, sticky="w")
        self.arm_length_var = tk.StringVar(value="10")
        ttk.Entry(reading, textvariable=self.arm_length_var, width=10).grid(
            row=0, column=1, sticky="w", padx=(8, 2))
        ttk.Label(reading, text="cm").grid(row=0, column=2, sticky="w")

        ttk.Label(reading, text="Sensor reading").grid(row=1, column=0, sticky="w", pady=(8, 0))
        self.grams_label = ttk.Label(reading, text="-- g", font=("TkFixedFont", 12))
        self.grams_label.grid(row=1, column=1, columnspan=2, sticky="w", pady=(8, 0))
        ttk.Label(reading, text="Calculated torque").grid(row=2, column=0, sticky="w")
        self.torque_label = ttk.Label(reading, text="-- N·m", font=("TkFixedFont", 12, "bold"))
        self.torque_label.grid(row=2, column=1, columnspan=2, sticky="w")
        ttk.Label(reading, text="1 kg at 10 cm is approximately 0.981 N·m.").grid(
            row=3, column=0, columnspan=3, sticky="w", pady=(8, 0))

        ttk.Label(reading, text="Motor torque multiplier").grid(row=4, column=0, sticky="w", pady=(8, 0))
        self.motor_scale_var = tk.StringVar(value="1.0")
        ttk.Entry(reading, textvariable=self.motor_scale_var, width=10).grid(
            row=4, column=1, sticky="w", padx=(8, 2), pady=(8, 0))
        ttk.Label(reading, text="Driver value × multiplier = N·m").grid(
            row=4, column=2, sticky="w", pady=(8, 0))

        plot_frame = ttk.Frame(self)
        plot_frame.pack(fill="both", expand=True, pady=(12, 0))
        self.figure = Figure(figsize=(7, 4), dpi=100)
        self.axes = self.figure.subplots()
        self.axes.set_xlabel("Time (s)")
        self.axes.set_ylabel("Torque (N·m)")
        self.axes.grid(True, alpha=0.3)
        (self.external_line,) = self.axes.plot([], [], color=AMBER, linewidth=1.3, label="External sensor")
        (self.motor_line,) = self.axes.plot([], [], color="#2878b5", linewidth=1.3, label="Motor driver × scale")
        self.axes.legend(loc="upper left")
        self.waiting_text = self.axes.text(
            0.5, 0.5, "Waiting for torque readings...", ha="center", va="center",
            transform=self.axes.transAxes, color="#888")
        self.figure.subplots_adjust(left=0.12, right=0.98, top=0.96, bottom=0.14)
        self.canvas = FigureCanvasTkAgg(self.figure, master=plot_frame)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)

        self.arm_length_var.trace_add("write", self._on_calibration_changed)
        self.motor_scale_var.trace_add("write", self._on_calibration_changed)

        self.refresh_ports()

    def refresh_ports(self):
        ports = self.ctx.torque_sensor_serial.list_ports()
        self.port_combo.configure(values=ports + [MANUAL_PORT_OPTION])
        if self.port_var.get() not in ports:
            self.port_var.set(ports[0] if ports else MANUAL_PORT_OPTION)

    def _target_port(self) -> str:
        selected = self.port_var.get()
        if selected and selected != MANUAL_PORT_OPTION:
            return selected
        return self.manual_port_var.get().strip()

    def toggle_connection(self):
        if self._connection_busy:
            return
        serial = self.ctx.torque_sensor_serial
        self._connection_busy = True
        self.connect_button.configure(state="disabled")
        if serial.is_connected:
            self.ctx.worker.submit(serial.disconnect, self._on_disconnected, self._on_connection_error)
            return

        port = self._target_port()
        baud = _parse_int(self.baud_var.get())
        if not port or baud is None or baud <= 0:
            self._connection_busy = False
            self.connect_button.configure(state="normal")
            self.status_label.configure(text="Enter a port and valid baud rate")
            self.ctx.log("Torque sensor connect failed: enter a port and valid baud rate.")
            return
        self.ctx.worker.submit(
            lambda: serial.connect(port, baud),
            lambda _result: self._on_connected(port, baud),
            self._on_connection_error)

    def _on_connected(self, port: str, baud: int):
        self._connection_busy = False
        self._grams = None
        self._update_reading()
        self.connect_button.configure(text="Disconnect", state="normal")
        self.status_label.configure(text="Connected to %s @ %d" % (port, baud))
        self.ctx.log("Torque sensor connected to %s @ %d." % (port, baud))

    def _on_disconnected(self, _result):
        self._connection_busy = False
        self.connect_button.configure(text="Connect", state="normal")
        self.status_label.configure(text="Disconnected")
        self.ctx.log("Torque sensor disconnected.")

    def _on_connection_error(self, exc):
        self._connection_busy = False
        connected = self.ctx.torque_sensor_serial.is_connected
        self.connect_button.configure(text="Disconnect" if connected else "Connect", state="normal")
        self.status_label.configure(text="Connected" if connected else "Disconnected")
        self.ctx.log("Torque sensor connection failed: %s" % exc)

    def tick(self):
        now = time.monotonic()
        serial = self.ctx.torque_sensor_serial
        if serial.is_connected and not self._poll_busy and not self._connection_busy:
            self._poll_busy = True
            self.ctx.worker.submit(serial.poll_lines, self._on_sensor_lines, self._on_poll_error)

        if (self._plot_dirty and self.winfo_ismapped()
                and now - self._last_plot_refresh >= self.PLOT_REFRESH_INTERVAL_S):
            self._last_plot_refresh = now
            self._refresh_plot()

    def _on_sensor_lines(self, lines):
        self._poll_busy = False
        for line in lines:
            grams = parse_grams(line)
            if grams is not None:
                self._grams = grams
                if self.plot_enabled_var.get():
                    self._external_times.append(time.monotonic() - self._plot_start)
                    self._external_grams.append(grams)
                    self._plot_dirty = True
                self._update_reading()

    def _on_poll_error(self, exc):
        self._poll_busy = False
        self._connection_busy = True
        self.status_label.configure(text="Read error; disconnecting")
        self.ctx.log("Torque sensor read failed: %s" % exc)
        self.ctx.worker.submit(
            self.ctx.torque_sensor_serial.disconnect,
            self._on_read_error_disconnected,
            self._on_connection_error)

    def _on_read_error_disconnected(self, _result):
        self._connection_busy = False
        self.connect_button.configure(text="Connect", state="normal")
        self.status_label.configure(text="Disconnected after read error")

    def on_motor_torque(self, raw_torque):
        if self.plot_enabled_var.get():
            self._motor_times.append(time.monotonic() - self._plot_start)
            self._motor_raw.append(float(raw_torque))
            self._plot_dirty = True

    def _on_calibration_changed(self, *_args):
        self._update_reading()
        self._plot_dirty = True

    def _on_plot_enabled_changed(self):
        enabled = self.plot_enabled_var.get()
        if enabled:
            self._plot_start = time.monotonic()
            self._external_times.clear()
            self._external_grams.clear()
            self._motor_times.clear()
            self._motor_raw.clear()
        self._plot_dirty = True

    def _update_reading(self, *_args):
        if self._grams is None:
            self.grams_label.configure(text="-- g")
            self.torque_label.configure(text="-- N·m")
            return
        self.grams_label.configure(text="%.2f g" % self._grams)
        try:
            arm_length_cm = float(self.arm_length_var.get())
        except ValueError:
            arm_length_cm = float("nan")
        if not math.isfinite(arm_length_cm) or arm_length_cm <= 0:
            self.torque_label.configure(text="Enter a positive arm length")
            return
        torque = grams_to_torque_nm(self._grams, arm_length_cm)
        self.torque_label.configure(text="%.3f N·m" % torque)

    def _refresh_plot(self):
        self._plot_dirty = False
        try:
            arm_length_cm = float(self.arm_length_var.get())
        except ValueError:
            arm_length_cm = float("nan")
        try:
            motor_scale = float(self.motor_scale_var.get())
        except ValueError:
            motor_scale = float("nan")

        valid_arm_length = math.isfinite(arm_length_cm) and arm_length_cm > 0
        valid_motor_scale = math.isfinite(motor_scale)
        external_times = list(self._external_times) if valid_arm_length else []
        external_torque = ([grams_to_torque_nm(grams, arm_length_cm) for grams in self._external_grams]
                           if valid_arm_length else [])
        motor_times = list(self._motor_times) if valid_motor_scale else []
        motor_torque = ([scale_motor_torque(value, motor_scale) for value in self._motor_raw]
                        if valid_motor_scale else [])
        self.external_line.set_data(external_times, external_torque)
        self.motor_line.set_data(motor_times, motor_torque)

        has_data = bool(external_torque or motor_torque)
        self.waiting_text.set_visible(not has_data)
        if has_data:
            times = []
            if external_torque:
                times.append(external_times[-1])
            if motor_torque:
                times.append(motor_times[-1])
            right = max(times)
            self.axes.set_xlim(max(0.0, right - self.PLOT_WINDOW_S), max(1.0, right))
            self.axes.relim()
            self.axes.autoscale_view(scalex=False)
        else:
            self.axes.set_xlim(0.0, self.PLOT_WINDOW_S)
        self.canvas.draw_idle()


# ---------------------------------------------------------------------------
# Telemetry
# ---------------------------------------------------------------------------

class TelemetryPanel(CollapsiblePanel):
    RATES = (1, 10, 50)

    def __init__(self, parent, ctx, **kwargs):
        super().__init__(parent, "Telemetry / Driver Status", **kwargs)
        self.ctx = ctx
        self.auto_refresh = False
        self.armed = None
        self._armed_address = None
        self._arm_pending = False
        self.driver_status = None
        self.rate_var = tk.IntVar(value=10)

        controls = ttk.Frame(self.body)
        controls.pack(fill="x")
        self.auto_button = ttk.Button(controls, command=self.toggle_auto_refresh)
        self.auto_button.pack(side="left")
        self.logging_button = ttk.Button(controls, command=self.toggle_logging)
        self.logging_button.pack(side="left", padx=4)
        ttk.Label(controls, text="Refresh rate:").pack(side="left", padx=(12, 2))
        for rate in self.RATES:
            ttk.Radiobutton(controls, text="%dHz" % rate, value=rate, variable=self.rate_var).pack(side="left")
        self.values_label = ttk.Label(self.body, font=("TkFixedFont", 10))
        self.values_label.pack(anchor="w", pady=(4, 0))
        self.encoder_label = ttk.Label(self.body, font=("TkFixedFont", 10))
        self.encoder_label.pack(anchor="w")

        # Keep the arm control reachable when telemetry is minimized.
        self.header_arm = tk.Canvas(self.header_extra, width=88, height=88, highlightthickness=0,
                                    borderwidth=0, takefocus=True,
                                    bg=ttk.Style(self).lookup("TFrame", "background"))
        self.header_arm.pack(side="right", padx=4, pady=2)
        self._arm_circle = self.header_arm.create_oval(
            4, 4, 84, 84, width=3, outline="#555", tags=("arm",))
        self._arm_text = self.header_arm.create_text(
            44, 44, fill="white", font=("TkDefaultFont", 12, "bold"), tags=("arm",))
        self.header_arm.tag_bind("arm", "<Button-1>", self._activate_arm)
        self.header_arm.tag_bind("arm", "<Enter>", lambda _e: self.header_arm.configure(cursor="hand2"))
        self.header_arm.tag_bind("arm", "<Leave>", lambda _e: self.header_arm.configure(cursor=""))
        self.header_arm.bind("<KeyRelease-space>", self._activate_arm)
        self.header_arm.bind("<KeyRelease-Return>", self._activate_arm)
        self.header_arm.bind("<FocusIn>", lambda _e: self.header_arm.itemconfigure(
            self._arm_circle, outline="#2878b5"))
        self.header_arm.bind("<FocusOut>", lambda _e: self.header_arm.itemconfigure(
            self._arm_circle, outline="#555"))
        self._update_buttons()
        self.refresh()

    def _activate_arm(self, _event):
        self.header_arm.focus_set()
        self.toggle_arm()
        return "break"

    @property
    def refresh_interval(self) -> float:
        return 1.0 / max(1, self.rate_var.get())

    def toggle_auto_refresh(self):
        self.auto_refresh = not self.auto_refresh
        self._update_buttons()

    def toggle_logging(self):
        self.ctx.logging_enabled = not self.ctx.logging_enabled
        self._update_buttons()

    def toggle_arm(self):
        if not self.ctx.serial.is_connected:
            self.ctx.log("Arm/Disarm failed: not connected.")
            return
        if self._arm_pending:
            return
        address = self.ctx.device_address()
        arming = self.armed is False and address == self._armed_address
        self._arm_pending = True

        def done(_r):
            self._arm_pending = False
            self.set_confirmed_armed(address, arming)
            self.ctx.log("Driver %d confirmed %s." % (address, "armed" if arming else "disarmed"))

        def failed(exc):
            self._arm_pending = False
            self.set_confirmed_armed(address, None)
            self.ctx.log("Arm/Disarm failed: %s" % exc)

        self.ctx.worker.submit(lambda: self.ctx.serial.set_armed(address, arming), done, failed)

    def set_confirmed_armed(self, address, armed):
        if self.ctx.serial.is_connected and address == self.ctx.device_address():
            self._armed_address = address
            self.armed = armed
            self._update_buttons()

    def set_driver_status(self, status):
        self.driver_status = status
        self.armed = None if status is None else status.is_armed
        self._armed_address = None if status is None else self.ctx.device_address()
        self._update_buttons()
        self.refresh()

    def _update_buttons(self):
        self.auto_button.configure(text="Auto-Refresh: %s" % ("ON" if self.auto_refresh else "OFF"))
        self.logging_button.configure(text="Logging: %s" % ("ON" if self.ctx.logging_enabled else "OFF"))
        colors = {True: ("#008000", "#1a9a1a"), False: ("#800000", "#9a1a1a"), None: ("#555", "#777")}
        color, active = colors[self.armed]
        self.header_arm.itemconfigure(self._arm_circle, fill=color, activefill=active)
        self.header_arm.itemconfigure(self._arm_text, text="Arm" if self.armed is False else "Disarm")

    def refresh(self):
        t = self.ctx.telemetry

        def fmt(name, pattern):
            return (pattern % t.last(name)) if t.has(name) else "--"

        status = self.driver_status
        voltage = "%.2f" % status.bus_voltage if status is not None else "--"
        current = "%.2f" % status.motor_current if status is not None else "--"
        temperature = "--"
        if status is not None and status.motor_temperature != p.MOTOR_TEMPERATURE_UNAVAILABLE:
            temperature = "%d" % status.motor_temperature
        error = str(status.error_code) if status is not None else "--"
        arm_state = {True: "Armed", False: "Disarmed", None: "Unknown"}[self.armed]
        self.values_label.configure(
            text="Bus Voltage: %s V   Motor Current: %s A   Motor Temp: %s \u00b0C   "
                 "Error Code: %s   Driver: %s\nPWM: %s %%   Driver Temp: %s \u00b0C"
                 % (voltage, current, temperature, error, arm_state,
                    fmt("pwm_percent", "%.1f"), fmt("driver_temp", "%.1f")))
        self.encoder_label.configure(
            text="Encoder (multi-turn): %s   Speed: %s   Torque: %s"
                 % (fmt("multi_turn_encoder", "%d"), fmt("speed", "%d"), fmt("torque", "%d")))


# ---------------------------------------------------------------------------
# Log
# ---------------------------------------------------------------------------

class LogPanel(CollapsiblePanel):
    MAX_LINES = 2000

    def __init__(self, parent, ctx, **kwargs):
        super().__init__(parent, "Communication Log", **kwargs)
        self.auto_scroll = tk.BooleanVar(value=True)
        ttk.Checkbutton(self.header_extra, text="Auto-scroll", variable=self.auto_scroll).pack(side="left")
        ttk.Button(self.header_extra, text="Clear", command=self.clear).pack(side="left", padx=4)

        frame = ttk.Frame(self.body)
        frame.pack(fill="both", expand=True)
        self.text = tk.Text(frame, height=8, wrap="none", state="disabled", font=("TkFixedFont", 9))
        yscroll = ttk.Scrollbar(frame, orient="vertical", command=self.text.yview)
        xscroll = ttk.Scrollbar(frame, orient="horizontal", command=self.text.xview)
        self.text.configure(yscrollcommand=yscroll.set, xscrollcommand=xscroll.set)
        self.text.grid(row=0, column=0, sticky="nsew")
        yscroll.grid(row=0, column=1, sticky="ns")
        xscroll.grid(row=1, column=0, sticky="ew")
        frame.rowconfigure(0, weight=1)
        frame.columnconfigure(0, weight=1)

    def append(self, lines):
        if not lines:
            return
        self.text.configure(state="normal")
        self.text.insert("end", "".join(line + "\n" for line in lines))
        excess = int(self.text.index("end-1c").split(".")[0]) - 1 - self.MAX_LINES
        if excess > 0:
            self.text.delete("1.0", "%d.0" % (excess + 1))
        self.text.configure(state="disabled")
        if self.auto_scroll.get():
            self.text.see("end")

    def clear(self):
        self.text.configure(state="normal")
        self.text.delete("1.0", "end")
        self.text.configure(state="disabled")
