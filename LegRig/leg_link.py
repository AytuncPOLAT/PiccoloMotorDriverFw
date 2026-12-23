"""Hardware link to the three Piccolo drivers of the leg.

The PC is connected (USB-CDC) to one driver; frames for other addresses are bridged by the
firmware onto the CAN bus, so all three actuators are reached through a single port.
"""

import os
import queue
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "PiccoloGuiPy"))

import protocol as p  # noqa: E402
from serial_manager import SerialError, SerialManager  # noqa: E402

FEEDBACK_TIMEOUT_S = 0.05


class LegLink:
    def __init__(self, serial_manager=None):
        self.serial = serial_manager or SerialManager()
        self.events = queue.Queue()          # (level, message) for the UI log
        self._lock = threading.Lock()
        self._targets = None                 # list of (address, counts)
        self._addresses = []
        self._measured = {}                  # address -> counts
        self._rate_hz = 50.0
        self._feedback_enabled = True
        self._thread = None
        self._stop = threading.Event()

    # -- connection ------------------------------------------------------------

    @staticmethod
    def list_ports():
        return SerialManager.list_ports()

    @property
    def is_connected(self):
        return self.serial.is_connected

    @property
    def is_streaming(self):
        return self._thread is not None and self._thread.is_alive()

    def connect(self, port, baud):
        self.serial.connect(port, baud)

    def disconnect(self):
        self.stop_streaming()
        self.serial.disconnect()

    # -- one-shot commands -----------------------------------------------------

    def ping_all(self, addresses):
        results = {}
        for address in addresses:
            try:
                results[address] = self.serial.ping(address, timeout_s=0.2)
            except SerialError:
                results[address] = None
        return results

    def set_control_mode(self, addresses, mode):
        for address in addresses:
            self.serial.write_property(address, p.Prop.DEV_CONTROL_MODE, int(mode))

    def arm_all(self, addresses):
        for address in addresses:
            self.serial.arm(address)

    def disarm_all(self, addresses):
        errors = []
        for address in addresses:
            try:
                self.serial.disarm(address)
            except SerialError as exc:
                errors.append("%d: %s" % (address, exc))
        if errors:
            raise SerialError("Disarm failed for " + ", ".join(errors))

    def read_encoders(self, addresses, timeout_s=0.2):
        return {address: self.serial.read_property(address, p.Prop.MULTI_TURN_ENCODER, timeout_s=timeout_s)
                for address in addresses}

    # -- streaming -------------------------------------------------------------

    def set_targets(self, targets):
        with self._lock:
            self._targets = list(targets)
            self._addresses = [address for address, _ in targets]

    def measured(self):
        with self._lock:
            return dict(self._measured)

    def start_streaming(self, rate_hz, feedback=True):
        if self.is_streaming:
            return
        self._rate_hz = max(1.0, float(rate_hz))
        self._feedback_enabled = feedback
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="leg-stream", daemon=True)
        self._thread.start()

    def stop_streaming(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        self._thread = None

    def _run(self):
        period = 1.0 / self._rate_hz
        next_time = time.monotonic()
        feedback_index = 0
        while not self._stop.is_set():
            with self._lock:
                targets = list(self._targets or [])
                addresses = list(self._addresses)
            try:
                for address, counts in targets:
                    self.serial.send_command(address, p.Cmd.MOTION_POS_COMMAND, counts)
                # Feedback is round-robin (one actuator per cycle) to keep the command rate up.
                if self._feedback_enabled and addresses:
                    address = addresses[feedback_index % len(addresses)]
                    feedback_index += 1
                    try:
                        value = self.serial.read_property(address, p.Prop.MULTI_TURN_ENCODER,
                                                          timeout_s=FEEDBACK_TIMEOUT_S)
                        with self._lock:
                            self._measured[address] = value
                    except SerialError:
                        pass
            except SerialError as exc:
                self.events.put(("error", "Streaming stopped: %s" % exc))
                break
            next_time += period
            delay = next_time - time.monotonic()
            if delay > 0:
                self._stop.wait(delay)
            else:
                next_time = time.monotonic()
