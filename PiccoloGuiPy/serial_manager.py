"""Serial transport for the Piccolo driver, using pyserial (port of serial_manager.cpp)."""

import struct
import threading
import time

import serial
from serial.tools import list_ports

import protocol as p

RESPONSE_TIMEOUT_S = 0.5


class SerialError(Exception):
    pass


class SerialManager:
    """All methods raise SerialError on failure. Methods are serialized by an internal lock."""

    def __init__(self, port_factory=None):
        self._port_factory = port_factory or self._open_pyserial
        self._port = None
        self._port_name = ""
        self._pending_text = bytearray()
        self._lock = threading.RLock()

    @staticmethod
    def _open_pyserial(port_name, baud_rate):
        return serial.Serial(port=port_name, baudrate=baud_rate, bytesize=serial.EIGHTBITS,
                             parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
                             timeout=0, write_timeout=0.5)

    @staticmethod
    def list_ports():
        return sorted(info.device for info in list_ports.comports())

    @property
    def is_connected(self) -> bool:
        return self._port is not None

    @property
    def connected_port(self) -> str:
        return self._port_name

    def connect(self, port_name: str, baud_rate: int):
        with self._lock:
            self.disconnect()
            try:
                port = self._port_factory(port_name, baud_rate)
            except (serial.SerialException, OSError, ValueError) as exc:
                raise SerialError("Unable to open %s: %s" % (port_name, exc)) from exc
            try:
                port.reset_input_buffer()
                port.reset_output_buffer()
            except (serial.SerialException, OSError):
                pass
            self._port = port
            self._port_name = port_name

    def disconnect(self):
        with self._lock:
            if self._port is not None:
                try:
                    self._port.close()
                except (serial.SerialException, OSError):
                    pass
            self._port = None
            self._port_name = ""
            self._pending_text.clear()

    def _require_port(self):
        if self._port is None:
            raise SerialError("No serial connection.")
        return self._port

    def _write(self, data: bytes):
        port = self._require_port()
        try:
            written = port.write(data)
            port.flush()
        except (serial.SerialException, OSError) as exc:
            raise SerialError("Write failed: %s" % exc) from exc
        if written is not None and written != len(data):
            raise SerialError("Write failed.")

    def _read_available(self) -> bytes:
        port = self._require_port()
        try:
            waiting = port.in_waiting
            return port.read(waiting) if waiting else b""
        except (serial.SerialException, OSError) as exc:
            raise SerialError("Read failed: %s" % exc) from exc

    def _transact_frame(self, tx: bytes, predicate, timeout_s, what: str):
        self._write(tx)
        rx = bytearray()
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rx += self._read_available()
            frame = p.find_frame(bytes(rx), predicate)
            if frame is not None:
                return frame
            time.sleep(0.001)
        raise SerialError("%s timeout." % what)

    def write_line(self, line: str):
        with self._lock:
            self._write((line + "\r\n").encode())

    def poll_lines(self):
        """Read all pending bytes and return complete text lines (CSV telemetry, debug prints)."""
        with self._lock:
            if self._port is None:
                return []
            self._pending_text += self._read_available()
            lines = []
            while True:
                idx = self._pending_text.find(b"\n")
                if idx < 0:
                    break
                raw = bytes(self._pending_text[:idx]).rstrip(b"\r")
                del self._pending_text[:idx + 1]
                lines.append(raw.decode("utf-8", errors="replace"))
            return lines

    def ping(self, device_address: int, timeout_s: float = RESPONSE_TIMEOUT_S) -> float:
        """Returns round-trip latency in milliseconds."""
        with self._lock:
            start = time.monotonic()
            self._transact_frame(
                p.build_frame(device_address, p.Cmd.PING),
                lambda f: f.command == p.Cmd.PING_RESPONSE and f.message_id == device_address,
                timeout_s, "Ping")
            return (time.monotonic() - start) * 1000.0

    def read_property(self, device_address: int, prop: int, index=None,
                      timeout_s: float = RESPONSE_TIMEOUT_S) -> int:
        """Read a property. When `index` is given it is sent as the uint32 payload."""
        payload = struct.pack("<I", index) if index is not None else bytes([int(prop) & 0xFF])
        with self._lock:
            frame = self._transact_frame(
                p.build_frame(device_address, p.Cmd.READ_FROM_DEVICE, int(prop), payload),
                lambda f: (f.command == p.Cmd.READ_FROM_DEVICE and f.message_id == device_address
                           and f.register_address == int(prop)),
                timeout_s, "Property read")
            return frame.value

    def _read_realtime(self, device_address: int, prop: p.Prop) -> int:
        return self._transact_frame(
            p.build_frame(device_address, p.Cmd.READ_REALTIME, int(prop)),
            lambda f: (f.command == p.Cmd.READ_REALTIME and f.message_id == device_address
                       and f.register_address == prop),
            RESPONSE_TIMEOUT_S, "Driver status (%s)" % prop.name).value

    def _read_armed(self, device_address: int) -> bool:
        value = self._read_realtime(device_address, p.Prop.IS_ARMED)
        if value not in (0, 1):
            raise SerialError("Invalid IsArmed value: %d." % value)
        return bool(value)

    def read_driver_status(self, device_address: int) -> p.DriverStatus:
        with self._lock:
            return p.DriverStatus(
                bus_voltage=self._read_realtime(device_address, p.Prop.DC_BUS_VOLTAGE) / 1000.0,
                motor_current=self._read_realtime(device_address, p.Prop.MOTOR_CURRENT) / 1000.0,
                motor_temperature=self._read_realtime(device_address, p.Prop.MOTOR_TEMPERATURE),
                error_code=self._read_realtime(device_address, p.Prop.ERROR_CODE),
                is_armed=self._read_armed(device_address),
            )

    def set_armed(self, device_address: int, armed: bool):
        with self._lock:
            if armed:
                # Do not arm firmware that cannot report its actual state.
                self._read_armed(device_address)
                self.arm(device_address)
            else:
                self.disarm(device_address)
            if self._read_armed(device_address) != armed:
                raise SerialError("Driver did not %s." % ("arm" if armed else "disarm"))

    def read_cogging_chunk(self, device_address: int, first_index: int, timeout_s: float = 0.5):
        if not 0 <= first_index < p.COGGING_MAP_SIZE:
            raise SerialError("Cogging map chunk index is out of range.")
        expected = min(p.COGGING_MAP_CHUNK_SAMPLES, p.COGGING_MAP_SIZE - first_index)
        with self._lock:
            self._write(p.build_frame(device_address, p.Cmd.READ_FROM_DEVICE, int(p.Prop.COGGING_MAP_CHUNK),
                                      struct.pack("<I", first_index)))
            rx = bytearray()
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                rx += self._read_available()
                samples = p.find_cogging_chunk(bytes(rx), device_address, first_index, expected)
                if samples is not None:
                    return samples
                time.sleep(0.001)
            if len(rx) >= p.COGGING_CHUNK_FRAME_SIZE:
                raise SerialError("Invalid cogging map chunk response.")
            raise SerialError("Cogging map chunk timeout.")

    def write_property(self, device_address: int, prop: int, value: int):
        with self._lock:
            self._write(p.build_value_frame(device_address, p.Cmd.WRITE_TO_DEVICE, int(prop), value))

    def send_command(self, device_address: int, command: int, value: int = 0, register_address: int = 0):
        with self._lock:
            self._write(p.build_value_frame(device_address, command, register_address, value))

    def store_to_flash(self, device_address: int):
        self.send_command(device_address, p.Cmd.WRITE_TO_DEVICE_FLASH)

    def arm(self, device_address: int):
        self.send_command(device_address, p.Cmd.DRIVER_ARM)

    def disarm(self, device_address: int):
        self.send_command(device_address, p.Cmd.DRIVER_DISARM)
