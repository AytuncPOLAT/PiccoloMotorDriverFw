"""Serial transport for the Piccolo driver, using pyserial (port of serial_manager.cpp)."""

import struct
import threading
import time
from collections import deque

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
        self._bridge_sequence = 0
        self._compact_bridge_ready = False
        self._compact_status = {}
        self._raw_bridge = False
        self._raw_input = bytearray()
        self._can_frames: deque[p.CanFrame] = deque()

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

    def connect(self, port_name: str, baud_rate: int, *, detect_bridge: bool = False):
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
            if detect_bridge:
                try:
                    self.discover_bridge()
                except (SerialError, ValueError):
                    self.disconnect()
                    raise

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
            self._compact_bridge_ready = False
            self._compact_status.clear()
            self._raw_bridge = False
            self._raw_input.clear()
            self._can_frames.clear()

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
        self._discard_motor_replies()
        self._write_motor(tx)
        rx = bytearray()
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rx += self._read_motor_available()
            self._check_bridge_error(bytes(rx))
            frame = p.find_frame(bytes(rx), predicate)
            if frame is not None:
                return frame
            time.sleep(0.001)
        raise SerialError("%s timeout." % what)

    @staticmethod
    def _check_bridge_error(buffer: bytes, sequence=None):
        error = p.find_bridge_frame(buffer, lambda f: f.kind == p.BRIDGE_ERROR
                                    and (sequence is None or f.sequence in (0, sequence)))
        if error is not None:
            raise SerialError("Bridge: %s. Correct the fault and reconnect; older firmware may require a reset." %
                              p.CAN_ERROR_NAMES.get(error.data[0], "error %d" % error.data[0]))

    def _bridge_transact(self, kind, node, payload, timeout_s):
        self._bridge_sequence = self._bridge_sequence % 65535 + 1
        sequence = self._bridge_sequence
        self._write(p.build_bridge_frame(kind, node, sequence, payload))
        rx = bytearray()
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rx += self._read_available()
            self._check_bridge_error(bytes(rx), sequence)
            frame = p.find_bridge_frame(bytes(rx), lambda f: f.sequence == sequence and f.node == node
                                        and f.kind == (0 if kind == 0 else 2))
            if frame is not None:
                return frame
            time.sleep(0.001)
        self._compact_bridge_ready = False
        raise SerialError("Compact bridge timeout. Use the PiccoloZero bridge-only firmware; "
                          "disconnect and reconnect before retrying after a transport fault.")

    def check_compact_bridge(self):
        """Probe before arming: motor firmware does not understand the bridge USB envelope."""
        with self._lock:
            if self._compact_bridge_ready:
                return
            reply = self._bridge_transact(0, 0, b"", RESPONSE_TIMEOUT_S)
            if reply.data[0] not in (1, 2) or reply.data[1] != 0:
                raise SerialError("Bridge protocol unsupported or faulted (version %d, error %d)." %
                                  (reply.data[0], reply.data[1]))
            if reply.data[0] == 2:
                self._activate_raw_bridge()
            self._compact_bridge_ready = True

    def discover_bridge(self) -> bool:
        """Driver-port discovery only; a nonresponding port is a direct motor USB connection."""
        with self._lock:
            self._bridge_sequence = self._bridge_sequence % 65535 + 1
            sequence = self._bridge_sequence
            self._write(p.build_bridge_frame(0, 0, sequence))
            rx = bytearray()
            deadline = time.monotonic() + 0.15
            while time.monotonic() < deadline:
                rx += self._read_available()
                self._check_bridge_error(bytes(rx), sequence)
                reply = p.find_bridge_frame(bytes(rx), lambda f: f.kind == 0 and f.sequence == sequence)
                if reply is not None:
                    if reply.data[1]:
                        raise SerialError("Bridge: %s. Correct the fault and reconnect." %
                                          p.CAN_ERROR_NAMES.get(reply.data[1], reply.data[1]))
                    if reply.data[0] == 2:
                        self._activate_raw_bridge()
                    elif reply.data[0] != 1:
                        raise SerialError("Unsupported bridge protocol version %d." % reply.data[0])
                    self._compact_bridge_ready = True
                    return True
                time.sleep(0.001)
            self._pending_text += rx
            return False

    def use_raw_can(self):
        """Select generic raw CAN without opening a motor-policy channel on the external bus."""
        with self._lock:
            reply = self._bridge_transact(0, 0, b"", RESPONSE_TIMEOUT_S)
            if reply.data[0] != 2 or reply.data[1]:
                raise SerialError("Raw CAN requires a healthy version 2 USB-CAN bridge.")
            self._activate_raw_bridge(motor_defaults=False)

    def _activate_raw_bridge(self, *, motor_defaults=True):
        self._raw_bridge = True
        capabilities = self._raw_transact(0)
        if (len(capabilities.data) < 16 or capabilities.data[0] != 2 or capabilities.data[1]
                or capabilities.data[2] < 64 or capabilities.data[3] < 2
                or capabilities.data[4] & 0x1F != 0x1F
                or struct.unpack_from("<H", capabilities.data, 6)[0] < 70):
            raise SerialError("Unsupported or faulted raw CAN bridge capabilities.")
        self.close_can()
        if not motor_defaults:
            return
        self.configure_can()
        # GUI routing policy belongs here, not in the generic bridge.
        self.set_can_filter(0, p.BRIDGE_NODE_ID, 0x7FF)
        self.set_can_filter(1, 0x200, 0x700)
        self.set_can_filter(0, 0, 0, extended=True, enabled=False)
        self.open_can()

    def _pump_raw(self):
        self._raw_input += self._read_available()
        try:
            packets = p.pop_raw_packets(self._raw_input)
            for packet in packets:
                if packet.kind == 0x21:
                    if len(self._can_frames) >= 256:
                        raise SerialError("Host CAN receive queue overflow; stop streaming and reconnect.")
                    self._can_frames.append(p.decode_can_payload(packet.data))
                elif packet.kind == p.BRIDGE_ERROR:
                    if len(packet.data) != 1:
                        raise SerialError("Invalid bridge error packet.")
                    code = packet.data[0]
                    message = p.CAN_ERROR_NAMES.get(code, p.BRIDGE_REQUEST_ERRORS.get(code, "error %d" % code))
                    raise SerialError("Bridge: %s.%s" %
                                      (message, " Correct the fault and reconnect." if code >= 8 else ""))
            return packets
        except ValueError as exc:
            raise SerialError(str(exc)) from exc

    def _raw_transact(self, kind, payload=b"", timeout_s=RESPONSE_TIMEOUT_S):
        if not self._raw_bridge:
            raise SerialError("Raw CAN requires a version 2 USB-CAN bridge.")
        self._bridge_sequence = self._bridge_sequence % 65535 + 1
        sequence = self._bridge_sequence
        self._write(p.build_raw_packet(kind, sequence, payload))
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            for packet in self._pump_raw():
                if packet.sequence == sequence and packet.kind == (0x22 if kind == 0x20 else kind):
                    return packet
            time.sleep(0.0001)
        raise SerialError("Raw CAN bridge operation 0x%02X timeout; CAN transmission may be uncertain." % kind)

    def configure_can(self, nominal_rate=1000000, data_rate=2000000, *, fd=False, listen_only=False,
                      loopback=False):
        """Configure a closed channel; resets filters to accept all. Call open_can afterwards."""
        with self._lock:
            self._raw_transact(0x10, struct.pack("<IIB", nominal_rate, data_rate,
                                               int(fd) | (int(listen_only) << 1) | (int(loopback) << 2)))
            self._compact_bridge_ready = False
            self._compact_status.clear()

    def set_can_filter(self, index, identifier, mask, *, extended=False, enabled=True):
        with self._lock:
            self._raw_transact(0x11, struct.pack("<BBII", index, int(extended) | (int(enabled) << 1),
                                               identifier, mask))

    def open_can(self):
        with self._lock:
            self._raw_transact(0x12)

    def close_can(self):
        with self._lock:
            self._raw_transact(0x13)
            self._can_frames.clear()
            self._compact_bridge_ready = False
            self._compact_status.clear()

    def can_status(self) -> bytes:
        with self._lock:
            return self._raw_transact(0x14).data

    def send_can(self, identifier, data=b"", *, flags=0, length=None, timeout_s=RESPONSE_TIMEOUT_S):
        """Send an arbitrary CAN frame; completion means transmitted, not a motor acknowledgement."""
        try:
            payload = p.build_can_payload(identifier, data, flags, length)
        except ValueError as exc:
            raise SerialError(str(exc)) from exc
        with self._lock:
            self._raw_transact(0x20, payload, timeout_s)

    def receive_can(self, predicate=None, timeout_s=RESPONSE_TIMEOUT_S) -> p.CanFrame:
        with self._lock:
            if not self._raw_bridge:
                raise SerialError("Raw CAN requires a version 2 USB-CAN bridge.")
            deadline = time.monotonic() + timeout_s
            while True:
                self._pump_raw()
                for frame in self._can_frames:
                    if predicate is None or predicate(frame):
                        self._can_frames.remove(frame)
                        return frame
                if time.monotonic() >= deadline:
                    raise SerialError("CAN response timeout.")
                time.sleep(0.0001)

    def _read_motor_available(self) -> bytes:
        if not self._raw_bridge:
            return self._read_available()
        self._pump_raw()
        result = bytearray()
        for frame in list(self._can_frames):
            if frame.identifier == p.BRIDGE_NODE_ID and frame.flags == 0 and frame.length == 8:
                self._can_frames.remove(frame)
                if frame.data[3] == 2:
                    body = bytes([frame.data[0]]) + frame.data
                    result += body + struct.pack("<H", p.crc16(body))
        return bytes(result)

    def _discard_motor_replies(self):
        if self._raw_bridge:
            self._read_motor_available()

    def _write_motor(self, data: bytes):
        if not self._raw_bridge:
            self._write(data)
            return
        if len(data) % p.SERIAL_FRAME_SIZE:
            raise SerialError("Invalid host motor frame length.")
        for offset in range(0, len(data), p.SERIAL_FRAME_SIZE):
            frame = p.parse_frame(data[offset:offset + p.SERIAL_FRAME_SIZE])
            if frame is None or frame.message_id == p.BRIDGE_NODE_ID:
                raise SerialError("Invalid motor frame or reserved source address 254.")
            payload = bytes([p.BRIDGE_NODE_ID, frame.register_address, frame.command, 1]) + frame.data
            self.send_can(frame.message_id, payload)

    def compact_impedance_update(self, device_address: int, target: int, torque: int,
                                 kp: float, kd: float, gear_ratio: float,
                                 timeout_s: float = RESPONSE_TIMEOUT_S) -> dict:
        if not 0 <= device_address <= 255 or device_address == p.BRIDGE_NODE_ID:
            raise SerialError("Compact motor address must be 0..255, excluding bridge address 254.")
        try:
            payload = p.build_compact_command(target, 0.0, kp, kd, torque / 1000.0, gear_ratio)
        except ValueError as exc:
            raise SerialError(str(exc)) from exc
        with self._lock:
            self.check_compact_bridge()
            if self._raw_bridge:
                match = lambda f: (f.identifier == 0x200 + device_address and f.flags == 0
                                   and f.length == 6 and f.data[0] == device_address)
                self._pump_raw()
                self._can_frames = deque(f for f in self._can_frames if not match(f))
                self.send_can(0x100 + device_address, payload, timeout_s=timeout_s)
                feedback = self.receive_can(match, timeout_s).data
            else:
                feedback = self._bridge_transact(1, device_address, payload, timeout_s).data[:6]
            try:
                values = p.decode_compact_feedback(feedback, device_address, gear_ratio)
            except ValueError as exc:
                raise SerialError(str(exc)) from exc
            # Status is not in the six-byte CAN feedback; poll the real register, never invent "active".
            now = time.monotonic()
            previous = self._compact_status.get(device_address)
            if previous is None or now - previous[0] >= 0.2:
                status = self.read_property(device_address, p.Prop.IMPEDANCE_STATUS, timeout_s=timeout_s)
                error = self._read_realtime(device_address, p.Prop.ERROR_CODE)
                if error:
                    raise SerialError("Driver %d system error %d (%s)." %
                                      (device_address, error, p.CAN_ERROR_NAMES.get(error, "motor fault")))
                self._compact_status[device_address] = (now, status)
            values[p.Prop.IMPEDANCE_STATUS] = self._compact_status[device_address][1]
            return values

    def write_line(self, line: str):
        with self._lock:
            if self._raw_bridge:
                raise SerialError("Text commands are unavailable through the raw CAN bridge.")
            self._write((line + "\r\n").encode())

    def poll_lines(self):
        """Read all pending bytes and return complete text lines (CSV telemetry, debug prints)."""
        with self._lock:
            if self._port is None:
                return []
            if self._raw_bridge:
                self._pump_raw()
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
        if self._raw_bridge:
            raise SerialError("Bulk cogging chunks require a direct motor USB connection.")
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
                self._check_bridge_error(bytes(rx))
                samples = p.find_cogging_chunk(bytes(rx), device_address, first_index, expected)
                if samples is not None:
                    return samples
                time.sleep(0.001)
            if len(rx) >= p.COGGING_CHUNK_FRAME_SIZE:
                raise SerialError("Invalid cogging map chunk response.")
            raise SerialError("Cogging map chunk timeout.")

    def write_property(self, device_address: int, prop: int, value: int):
        with self._lock:
            self._write_motor(p.build_value_frame(device_address, p.Cmd.WRITE_TO_DEVICE, int(prop), value))

    def send_command(self, device_address: int, command: int, value: int = 0, register_address: int = 0):
        with self._lock:
            self._write_motor(p.build_value_frame(device_address, command, register_address, value))

    def impedance_update(self, device_address: int, target: int, torque: int,
                         timeout_s: float = RESPONSE_TIMEOUT_S) -> dict:
        """Send position target + feedforward torque in one write; return {Prop: value} for IMPEDANCE_STATE_PROPS."""
        tx = (p.build_value_frame(device_address, p.Cmd.MOTION_POS_COMMAND, 0, target)
              + p.build_value_frame(device_address, p.Cmd.IMPEDANCE_COMMAND, 0, torque))
        wanted = {int(prop) for prop in p.IMPEDANCE_STATE_PROPS}
        with self._lock:
            self._discard_motor_replies()
            self._write_motor(tx)
            rx = bytearray()
            values = {}
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                rx += self._read_motor_available()
                self._check_bridge_error(bytes(rx))
                for frame in p.find_frames(bytes(rx), lambda f: (f.command == p.Cmd.IMPEDANCE_COMMAND
                                                                 and f.message_id == device_address
                                                                 and f.register_address in wanted)):
                    values[p.Prop(frame.register_address)] = frame.value
                if len(values) == len(wanted):
                    return values
                time.sleep(0.001)
            raise SerialError("Impedance update timeout.")

    def store_to_flash(self, device_address: int):
        self.send_command(device_address, p.Cmd.WRITE_TO_DEVICE_FLASH)

    def arm(self, device_address: int):
        self.send_command(device_address, p.Cmd.DRIVER_ARM)

    def disarm(self, device_address: int):
        self.send_command(device_address, p.Cmd.DRIVER_DISARM)
