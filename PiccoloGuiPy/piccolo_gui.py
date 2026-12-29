"""Piccolo servo driver configurator - Python/Tk port of PiccoloGui.

Run:  py -3 piccolo_gui.py      (Windows)
      python3 piccolo_gui.py    (Linux)
"""

import queue
import sys
import time
import tkinter as tk
from tkinter import ttk

import protocol as p
from panels import (CartesianPanel, CoggingPanel, ConfigurationPanel, ConnectionPanel, JogPanel, LogPanel,
                    PlotPanel, TelemetryPanel, TorqueCalibrationPanel)
from serial_manager import SerialError, SerialManager
from telemetry import TelemetryBuffer
from widgets import CollapsiblePanel, SerialWorker

TICK_MS = 20
LINE_POLL_INTERVAL_S = 0.02
UI_REFRESH_INTERVAL_S = 0.1
SLOW_REFRESH_INTERVAL_S = 1.0


class PiccoloApp:
    def __init__(self, root: tk.Tk, serial_manager=None):
        self.root = root
        self.root.title("Servo Driver Configurator")
        self.root.geometry("1600x900")
        self.root.minsize(900, 600)
        self.root.protocol("WM_DELETE_WINDOW", self.close)

        self.serial = serial_manager or SerialManager()
        self.torque_sensor_serial = SerialManager()
        self.worker = SerialWorker()
        self.telemetry = TelemetryBuffer()
        self.jog_increment = tk.DoubleVar(value=100.0)
        self.logging_enabled = True
        self._log_queue = queue.Queue()
        self._start_time = time.monotonic()
        self._closing = False

        self._poll_busy = False
        self._slow_busy = False
        self._fast_busy = False
        self._last_line_poll = 0.0
        self._last_slow = 0.0
        self._last_fast = 0.0
        self._last_ui_refresh = 0.0
        self._status_address = None
        self._last_encoder = 0.0
        self._last_speed = 0.0
        self._last_torque = 0.0
        self._cartesian_pending = {}
        self._cartesian_busy = False
        self._was_connected = False

        self._build_layout()
        self.root.after(TICK_MS, self._tick)

    # -- context API used by panels ------------------------------------------------

    def log(self, message: str):
        """Thread-safe; may be called from the serial worker."""
        if self.logging_enabled:
            self._log_queue.put("[%s] %s" % (time.strftime("%H:%M:%S"), message))

    def device_address(self) -> int:
        return self.connection.device_address()

    def send_cartesian(self, commands):
        """Queue position commands for the cartesian arm; only the newest value per device is sent."""
        for device, value in commands:
            self._cartesian_pending[device] = value
        self._flush_cartesian()

    def _flush_cartesian(self):
        if self._cartesian_busy or not self._cartesian_pending or not self.serial.is_connected:
            return
        batch, self._cartesian_pending = self._cartesian_pending, {}
        self._cartesian_busy = True

        def job():
            for device, value in batch.items():
                try:
                    self.serial.send_command(device, p.Cmd.MOTION_POS_COMMAND, value)
                except SerialError as exc:
                    self.log("Cartesian link%d send failed: %s" % (device - 1, exc))

        def done(_r):
            self._cartesian_busy = False
            self._flush_cartesian()

        self.worker.submit(job, done, lambda _e: done(None))

    # -- layout --------------------------------------------------------------------

    def _build_layout(self):
        style = ttk.Style(self.root)
        if sys.platform.startswith("win") and "vista" in style.theme_names():
            style.theme_use("vista")

        outer = ttk.Frame(self.root, padding=4)
        outer.pack(fill="both", expand=True)

        bottom = ttk.Frame(outer)
        bottom.pack(side="bottom", fill="x")

        top = ttk.PanedWindow(outer, orient="horizontal")
        top.pack(side="top", fill="both", expand=True)

        left = ttk.Frame(top, width=600)
        left.pack_propagate(False)
        right = ttk.Frame(top)
        top.add(left, weight=0)
        top.add(right, weight=1)

        self.connection = ConnectionPanel(left, self)
        self.connection.pack_panel(fill="x", pady=(0, 4))
        self.jog = JogPanel(left, self)
        self.jog.pack_panel(fill="x", pady=(0, 4))
        self.configuration = ConfigurationPanel(left, self)
        self.configuration.pack_panel(fill="both", expand=True)

        self.visualization = CollapsiblePanel(right, "Plots / Cartesian / Cogging / Torque Calibration")
        self.visualization.pack_panel(fill="both", expand=True, padx=(4, 0))
        self.notebook = ttk.Notebook(self.visualization.body)
        self.notebook.pack(fill="both", expand=True)
        self.plots = PlotPanel(self.notebook, self)
        self.cartesian = CartesianPanel(self.notebook, self)
        self.cogging = CoggingPanel(self.notebook, self)
        self.torque_calibration = TorqueCalibrationPanel(self.notebook, self)
        self.notebook.add(self.plots, text="Plots")
        self.notebook.add(self.cartesian, text="Cartesian")
        self.notebook.add(self.cogging, text="Cogging")
        self.notebook.add(self.torque_calibration, text="Torque calibration")

        self.telemetry_panel = TelemetryPanel(bottom, self)
        self.telemetry_panel.pack_panel(fill="x", pady=(4, 0))
        self.log_panel = LogPanel(bottom, self)
        self.log_panel.pack_panel(fill="x", pady=(4, 0))

        self.panels = {
            "connection": self.connection, "jog": self.jog, "configuration": self.configuration,
            "visualization": self.visualization, "telemetry": self.telemetry_panel, "log": self.log_panel,
        }

    def _active_tab(self):
        if self.visualization.collapsed:
            return None
        try:
            return self.notebook.nametowidget(self.notebook.select())
        except (KeyError, tk.TclError):
            return None

    # -- periodic work -------------------------------------------------------------

    def _tick(self):
        if self._closing:
            return
        try:
            self._tick_once()
        finally:
            self.root.after(TICK_MS, self._tick)

    def _tick_once(self):
        now = time.monotonic()
        self.worker.process_results()
        self._drain_logs()
        self.torque_calibration.tick()
        self.jog.impedance.tick(now)

        connected = self.serial.is_connected
        if connected != self._was_connected:
            self._was_connected = connected
            self.connection.update_status()

        address = self.device_address() if connected else None
        if address != self._status_address:
            self._status_address = address
            self._last_slow = 0.0
            self.telemetry_panel.set_driver_status(None)

        if connected:
            if not self._poll_busy and now - self._last_line_poll >= LINE_POLL_INTERVAL_S:
                self._last_line_poll = now
                self._poll_busy = True
                self.worker.submit(self.serial.poll_lines, self._on_lines, self._on_poll_error)
            # The impedance stream already returns joint state every cycle; extra requests only delay it.
            if not self.jog.impedance.streaming:
                self._poll_driver_status(now, address)
                if self.telemetry_panel.auto_refresh:
                    self._auto_refresh(now)

        if now - self._last_ui_refresh >= UI_REFRESH_INTERVAL_S:
            self._last_ui_refresh = now
            self.telemetry_panel.refresh()
            tab = self._active_tab()
            if tab is self.plots:
                self.plots.refresh()
            elif tab is self.cogging:
                self.cogging.tick(now)

    def _drain_logs(self):
        lines = []
        while True:
            try:
                lines.append(self._log_queue.get_nowait())
            except queue.Empty:
                break
        self.log_panel.append(lines)

    def _elapsed(self) -> float:
        return time.monotonic() - self._start_time

    def _on_lines(self, lines):
        self._poll_busy = False
        for line in lines:
            self.log("RX < " + line)
            values = p.parse_telemetry_csv(line)
            if values is None:
                continue
            encoder, speed, torque, bus, pwm, drv_temp, mot_temp = values
            self._last_torque = float(torque)
            self.telemetry.push(self._elapsed(), speed=speed, position=0.0, bus_voltage=bus,
                                pwm_percent=pwm, driver_temp=drv_temp, motor_temp=mot_temp,
                                multi_turn_encoder=encoder, torque=torque)

    def _on_poll_error(self, exc):
        self._poll_busy = False
        self.log("SERIAL ERROR: %s - disconnecting." % exc)
        self.worker.submit(self.serial.disconnect)

    def _poll_driver_status(self, now: float, address: int):
        if not self._slow_busy and now - self._last_slow >= SLOW_REFRESH_INTERVAL_S:
            self._last_slow = now
            self._slow_busy = True
            self.worker.submit(lambda: self.serial.read_driver_status(address),
                               lambda status: self._on_slow(address, status),
                               lambda exc: self._on_slow_error(address, exc))

    def _auto_refresh(self, now: float):
        address = self.device_address()
        serial = self.serial

        if not self._fast_busy and now - self._last_fast >= self.telemetry_panel.refresh_interval:
            self._last_fast = now
            self._fast_busy = True

            def job():
                values, first_error = {}, None
                for prop in (p.Prop.MULTI_TURN_ENCODER, p.Prop.MOTION_SPEED, p.Prop.MOTION_TORQUE):
                    try:
                        values[prop] = serial.read_property(address, prop)
                    except SerialError as exc:
                        first_error = first_error or exc
                return values, first_error

            self.worker.submit(job, self._on_fast, self._on_fast_error)

    def _push_with_last(self, **status_values):
        self.telemetry.push(self._elapsed(), speed=self._last_speed, position=self._last_encoder,
                            multi_turn_encoder=self._last_encoder, torque=self._last_torque, **status_values)

    def _on_slow(self, address, status):
        self._slow_busy = False
        if not self.serial.is_connected or address != self.device_address():
            return
        self.telemetry_panel.set_driver_status(status)
        temperature = status.motor_temperature
        self._push_with_last(bus_voltage=status.bus_voltage, current=status.motor_current,
                             motor_temp=float("nan") if temperature == p.MOTOR_TEMPERATURE_UNAVAILABLE
                             else temperature)

    def _on_slow_error(self, address, exc):
        self._slow_busy = False
        if self.serial.is_connected and address == self.device_address():
            self.telemetry_panel.set_driver_status(None)
            self.log("Driver status refresh error: %s" % exc)

    def _on_fast(self, result):
        self._fast_busy = False
        values, error = result
        if not values:
            if error is not None:
                self.log("Fast telemetry refresh error: %s" % error)
            return
        self._last_encoder = float(values.get(p.Prop.MULTI_TURN_ENCODER, self._last_encoder))
        self._last_speed = float(values.get(p.Prop.MOTION_SPEED, self._last_speed))
        if p.Prop.MOTION_TORQUE in values:
            self._last_torque = float(values[p.Prop.MOTION_TORQUE])
            self.torque_calibration.on_motor_torque(self._last_torque)
        self._push_with_last()
        self.log("TX > Fast telemetry refresh: Encoder = %d, Speed = %d, Torque = %d"
                 % (self._last_encoder, self._last_speed, self._last_torque))

    def _on_fast_error(self, exc):
        self._fast_busy = False
        self.log("Fast telemetry refresh error: %s" % exc)

    def close(self):
        self._closing = True
        try:
            self.jog.impedance.shutdown()
            if self.jog.impedance.streaming and self.serial.is_connected:
                address = self.device_address()
                self.worker.submit(lambda: self.serial.disarm(address))
            self.worker.submit(self.serial.disconnect)
            self.worker.stop()
        finally:
            self.serial.disconnect()
            self.torque_sensor_serial.disconnect()
            self.root.destroy()


def main():
    root = tk.Tk()
    PiccoloApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
