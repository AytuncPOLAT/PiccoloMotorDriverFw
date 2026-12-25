"""Piccolo serial protocol definitions, mirrored from AppLayer/Common/SystemData.hpp."""

import struct
from dataclasses import dataclass
from enum import IntEnum

FLASH_MAGIC_NUM = 0xBEEFBEEF
MOTOR_POLES = 7
COGGING_MAP_SIZE = 4096
COGGING_MAP_CHUNK_SAMPLES = 64
COGGING_MAP_CHUNK_MARKER = 0xC7
HOST_SOURCE_ID = 1


class Cmd(IntEnum):
    PING = 0
    PING_RESPONSE = 1
    READ_FROM_DEVICE = 2
    WRITE_TO_DEVICE = 3
    WRITE_TO_DEVICE_FLASH = 4
    READ_REALTIME = 5
    DRIVER_ARM = 6
    DRIVER_DISARM = 7
    POSITION_HOME = 8
    CURR_1 = 9
    CURR_2 = 10
    MOTION_POS_COMMAND = 11
    MOTION_SPEED_COMMAND = 12
    MOTION_TORQUE_COMMAND = 13


class Prop(IntEnum):
    FLASH_MAGIC = 0
    SERIAL_NO = 1
    FW_VERSION = 2
    DEV_ADDRESS = 3
    DEV_CONTROL_MODE = 4
    PID_DQ_KP = 5
    PID_DQ_KI = 6
    PID_DQ_KD = 7
    PID_DQ_MAX_INTEGRAL_WU = 8
    PID_DQ_SAT = 9
    PID_SPD_KP = 10
    PID_SPD_KI = 11
    PID_SPD_KD = 12
    PID_SPD_MAX_INTEGRAL_WU = 13
    PID_SPD_SAT = 14
    PID_POS_KP = 15
    PID_POS_KI = 16
    PID_POS_KD = 17
    PID_POS_MAX_INTEGRAL_WU = 18
    PID_POS_SAT = 19
    MOTOR_ENCODER_OFFSET = 20
    MOTOR_POLES = 21
    DC_BUS_VOLTAGE = 22
    MULTI_TURN_ENCODER = 23
    CURRENT_AMPLIFIER_GAIN = 24
    POSITION_HOME_MIN = 25
    POSITION_HOME_MAX = 26
    COGGING_CALIBRATION_STATUS = 27
    COGGING_CALIBRATION_PROGRESS = 28
    COGGING_MAP_SAMPLE = 29
    COGGING_CALIBRATION_ERROR = 30
    COGGING_CALIBRATION_FAILED_SAMPLE = 31
    COGGING_CALIBRATION_POSITION_ERROR = 32
    INVERSE_TORQUE = 33
    GATE_HS_SOURCE = 34
    GATE_HS_SINK = 35
    GATE_LS_SOURCE = 36
    GATE_LS_SINK = 37
    GATE_DRIVE_TIME = 38
    GATE_DRIVER_TYPE = 39
    GATE_CONFIG_STATUS = 40
    MOTION_SPEED = 42
    MOTION_TORQUE = 43
    MOTION_SPEED_SETPOINT = 44
    COGGING_MAP_MEAN = 45
    COGGING_MAP_CHUNK = 46
    ANTI_COGGING_TORQUE_PERCENTAGE = 47
    IMPEDANCE_KP = 48
    IMPEDANCE_KD = 49
    IMPEDANCE_TORQUE_LIMIT = 50
    IMPEDANCE_TORQUE_CONSTANT = 51
    IMPEDANCE_GEAR_EFFICIENCY = 52
    IMPEDANCE_WATCHDOG_MS = 53
    IMPEDANCE_JOINT_VELOCITY = 54
    IMPEDANCE_JOINT_TORQUE = 55
    IMPEDANCE_STATUS = 56
    MOTOR_CURRENT = 57
    MOTOR_TEMPERATURE = 58
    ERROR_CODE = 59
    IS_ARMED = 60


@dataclass(frozen=True)
class DriverStatus:
    bus_voltage: float
    motor_current: float
    motor_temperature: int
    error_code: int
    is_armed: bool


class ControllerType(IntEnum):
    ELEC_ANGLE = 0
    TORQUE = 1
    SPEED = 2
    POSITION = 3
    COGGING_CALIBRATION = 6
    IMPEDANCE = 7


class CoggingStatus(IntEnum):
    IDLE = 0
    RUNNING = 1
    COMPLETE = 2
    FAILED = 3


class CoggingError(IntEnum):
    NONE = 0
    TRAVEL_LIMIT = 1
    POSITION_TIMEOUT = 2
    ZERO_SPEED_COMMAND = 3
    INTERRUPTED = 4


class GateConfigStatus(IntEnum):
    OK = 0
    UNSUPPORTED = 1
    INVALID_VALUE = 2
    SPI_ERROR = 3


# CRC16, CCITT polynomial 0x1021, init 0, non-reflected - matches Common::Crc16.
def _build_crc_table():
    table = []
    for i in range(256):
        crc = i << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
        table.append(crc & 0xFFFF)
    return tuple(table)


_CRC_TABLE = _build_crc_table()


def crc16(data: bytes, checksum: int = 0) -> int:
    for byte in data:
        checksum = (_CRC_TABLE[((checksum >> 8) ^ byte) & 0xFF] ^ (checksum << 8)) & 0xFFFF
    return checksum


_CAN_FRAME = struct.Struct("<BBBBB4s")
SERIAL_FRAME_SIZE = _CAN_FRAME.size + 2  # 11 bytes
_CHUNK_HEADER = struct.Struct("<BBBBHH")
COGGING_CHUNK_FRAME_SIZE = _CHUNK_HEADER.size + COGGING_MAP_CHUNK_SAMPLES * 4 + 2  # 266 bytes


def to_int32(value: int) -> int:
    value = int(value) & 0xFFFFFFFF
    return value - 0x100000000 if value & 0x80000000 else value


@dataclass
class SerialFrame:
    message_id: int
    register_address: int
    command: int
    data: bytes = b"\x00\x00\x00\x00"
    source_id: int = HOST_SOURCE_ID
    flags: int = 0

    @property
    def value(self) -> int:
        return struct.unpack("<i", self.data)[0]


def build_frame(device_address: int, command: int, register_address: int = 0,
                payload: bytes = b"", flags: int = 0) -> bytes:
    data = bytes(payload[:4]).ljust(4, b"\x00")
    body = _CAN_FRAME.pack(device_address & 0xFF, HOST_SOURCE_ID, register_address & 0xFF,
                           int(command) & 0xFF, flags & 0xFF, data)
    return body + struct.pack("<H", crc16(body))


def build_value_frame(device_address: int, command: int, register_address: int, value: int) -> bytes:
    return build_frame(device_address, command, register_address, struct.pack("<i", to_int32(value)))


def parse_frame(raw: bytes):
    """Return a SerialFrame if `raw` is an 11-byte frame with a valid CRC, else None."""
    if len(raw) != SERIAL_FRAME_SIZE:
        return None
    body = raw[:-2]
    (checksum,) = struct.unpack("<H", raw[-2:])
    if crc16(body) != checksum:
        return None
    msg_id, src, reg, cmd, flags, data = _CAN_FRAME.unpack(body)
    return SerialFrame(msg_id, reg, cmd, data, src, flags)


def find_frame(buffer: bytes, predicate):
    """Scan `buffer` for the first CRC-valid frame satisfying `predicate`."""
    for offset in range(0, len(buffer) - SERIAL_FRAME_SIZE + 1):
        frame = parse_frame(buffer[offset:offset + SERIAL_FRAME_SIZE])
        if frame is not None and predicate(frame):
            return frame
    return None


def build_cogging_chunk(device_address: int, first_index: int, samples) -> bytes:
    """Build a device-side cogging chunk response (used by tests and simulation)."""
    padded = list(samples) + [0] * (COGGING_MAP_CHUNK_SAMPLES - len(samples))
    body = _CHUNK_HEADER.pack(COGGING_MAP_CHUNK_MARKER, device_address, int(Prop.COGGING_MAP_CHUNK),
                              int(Cmd.READ_FROM_DEVICE), first_index, len(samples))
    body += struct.pack("<%di" % COGGING_MAP_CHUNK_SAMPLES, *padded)
    return body + struct.pack("<H", crc16(body))


def find_cogging_chunk(buffer: bytes, device_address: int, first_index: int, expected_count: int):
    """Return the sample list of a matching, CRC-valid cogging chunk in `buffer`, or None."""
    start = 0
    while True:
        offset = buffer.find(bytes([COGGING_MAP_CHUNK_MARKER]), start)
        if offset < 0 or offset + COGGING_CHUNK_FRAME_SIZE > len(buffer):
            return None
        raw = buffer[offset:offset + COGGING_CHUNK_FRAME_SIZE]
        (checksum,) = struct.unpack("<H", raw[-2:])
        if crc16(raw[:-2]) == checksum:
            _, msg_id, reg, cmd, first, count = _CHUNK_HEADER.unpack_from(raw)
            if (msg_id == device_address and reg == Prop.COGGING_MAP_CHUNK and cmd == Cmd.READ_FROM_DEVICE
                    and first == first_index and count == expected_count):
                samples = struct.unpack_from("<%di" % COGGING_MAP_CHUNK_SAMPLES, raw, _CHUNK_HEADER.size)
                return list(samples[:count])
        start = offset + 1


# Configuration metadata, mirrors PiccoloGui/src/app_models.hpp.
class Category(IntEnum):
    DEVICE = 0
    PID = 1
    MOTOR_PARAMETERS = 2
    GATE_DRIVER = 3


CATEGORY_LABELS = {
    Category.DEVICE: "Device",
    Category.PID: "PID Controllers",
    Category.MOTOR_PARAMETERS: "Motor Parameters",
    Category.GATE_DRIVER: "Gate Driver (DRV8353S)",
}

PROPERTY_LABELS = {
    Prop.FLASH_MAGIC: "Flash Magic",
    Prop.SERIAL_NO: "Serial Number",
    Prop.FW_VERSION: "Firmware Version",
    Prop.DEV_ADDRESS: "Device Address",
    Prop.DEV_CONTROL_MODE: "Control Mode",
    Prop.PID_DQ_KP: "PID DQ Kp",
    Prop.PID_DQ_KI: "PID DQ Ki",
    Prop.PID_DQ_KD: "PID DQ Kd",
    Prop.PID_DQ_MAX_INTEGRAL_WU: "PID DQ Max Integral WU",
    Prop.PID_DQ_SAT: "PID DQ Saturation",
    Prop.PID_SPD_KP: "PID Speed Kp",
    Prop.PID_SPD_KI: "PID Speed Ki",
    Prop.PID_SPD_KD: "PID Speed Kd",
    Prop.PID_SPD_MAX_INTEGRAL_WU: "PID Speed Max Integral WU",
    Prop.PID_SPD_SAT: "PID Speed Saturation",
    Prop.PID_POS_KP: "PID Position Kp",
    Prop.PID_POS_KI: "PID Position Ki",
    Prop.PID_POS_KD: "PID Position Kd",
    Prop.PID_POS_MAX_INTEGRAL_WU: "PID Position Max Integral WU",
    Prop.PID_POS_SAT: "PID Position Saturation",
    Prop.MOTOR_ENCODER_OFFSET: "Motor Encoder Offset",
    Prop.MOTOR_POLES: "Motor Poles",
    Prop.DC_BUS_VOLTAGE: "DC Bus Voltage",
    Prop.MULTI_TURN_ENCODER: "Multi Turn Encoder",
    Prop.CURRENT_AMPLIFIER_GAIN: "CSA Gain (V/V)",
    Prop.GATE_HS_SOURCE: "High-side Source",
    Prop.GATE_HS_SINK: "High-side Sink",
    Prop.GATE_LS_SOURCE: "Low-side Source",
    Prop.GATE_LS_SINK: "Low-side Sink",
    Prop.GATE_DRIVE_TIME: "Gate Drive Time",
    Prop.GATE_DRIVER_TYPE: "Gate Driver IC",
    Prop.GATE_CONFIG_STATUS: "Gate Configuration Status",
    Prop.POSITION_HOME_MIN: "Position Home Min",
    Prop.POSITION_HOME_MAX: "Position Home Max",
    Prop.ANTI_COGGING_TORQUE_PERCENTAGE: "AntiCoggingTorquePercentage",
    Prop.INVERSE_TORQUE: "Inverse Torque",
    Prop.IMPEDANCE_KP: "Impedance Kp (mNm/rad)",
    Prop.IMPEDANCE_KD: "Impedance Kd (uNm*s/rad)",
    Prop.IMPEDANCE_TORQUE_LIMIT: "Impedance Torque Limit (mNm)",
    Prop.IMPEDANCE_TORQUE_CONSTANT: "Motor Kt (uNm/A)",
    Prop.IMPEDANCE_GEAR_EFFICIENCY: "Gear Efficiency (permille)",
    Prop.IMPEDANCE_WATCHDOG_MS: "Impedance Watchdog (ms)",
    Prop.IMPEDANCE_JOINT_VELOCITY: "Joint Velocity (mrad/s)",
    Prop.IMPEDANCE_JOINT_TORQUE: "Joint Torque (mNm)",
    Prop.IMPEDANCE_STATUS: "Impedance Status",
}

READ_ONLY_PROPERTIES = {Prop.FLASH_MAGIC, Prop.DC_BUS_VOLTAGE, Prop.GATE_DRIVER_TYPE, Prop.GATE_CONFIG_STATUS}
BOOLEAN_PROPERTIES = {Prop.INVERSE_TORQUE}
DISPLAY_ONLY_PROPERTIES = {Prop.GATE_DRIVER_TYPE, Prop.GATE_CONFIG_STATUS}
GATE_DRIVER_8353 = 8353

GATE_SOURCE_MA = (50, 100, 150, 300, 350, 400, 450, 550, 600, 650, 700, 850, 900, 950, 1000)
GATE_SINK_MA = (100, 200, 300, 600, 700, 800, 900, 1100, 1200, 1300, 1400, 1700, 1800, 1900, 2000)
CSA_GAINS = (5, 10, 20, 40)
GATE_DRIVE_TIMES_NS = (500, 1000, 2000, 4000)

GATE_STATUS_REASONS = {
    GateConfigStatus.UNSUPPORTED: "unsupported driver",
    GateConfigStatus.INVALID_VALUE: "invalid value",
    GateConfigStatus.SPI_ERROR: "SPI/readback failure",
}


def is_gate_driver_setting(prop: Prop) -> bool:
    return prop == Prop.CURRENT_AMPLIFIER_GAIN or Prop.GATE_HS_SOURCE <= prop <= Prop.GATE_DRIVE_TIME


def is_writable(prop: Prop) -> bool:
    return prop not in READ_ONLY_PROPERTIES


def gate_options(prop: Prop):
    """Return [(device_value, label), ...] for a gate-driver dropdown."""
    if prop in (Prop.GATE_HS_SOURCE, Prop.GATE_LS_SOURCE):
        return [(i + 1, "%d mA" % ma) for i, ma in enumerate(GATE_SOURCE_MA)]
    if prop in (Prop.GATE_HS_SINK, Prop.GATE_LS_SINK):
        return [(i + 1, "%d mA" % ma) for i, ma in enumerate(GATE_SINK_MA)]
    if prop == Prop.CURRENT_AMPLIFIER_GAIN:
        return [(gain, "%d V/V" % gain) for gain in CSA_GAINS]
    if prop == Prop.GATE_DRIVE_TIME:
        return [(i, "%d ns" % ns) for i, ns in enumerate(GATE_DRIVE_TIMES_NS)]
    return []


def property_category(prop: Prop) -> Category:
    if is_gate_driver_setting(prop) or prop in DISPLAY_ONLY_PROPERTIES:
        return Category.GATE_DRIVER
    if prop <= 4:
        return Category.DEVICE
    if prop <= 19:
        return Category.PID
    return Category.MOTOR_PARAMETERS


def default_value(prop: Prop) -> int:
    defaults = {
        Prop.FLASH_MAGIC: to_int32(FLASH_MAGIC_NUM),
        Prop.DEV_ADDRESS: 1,
        Prop.MOTOR_POLES: MOTOR_POLES,
        Prop.POSITION_HOME_MIN: -1000000,
        Prop.POSITION_HOME_MAX: 1000000,
        Prop.CURRENT_AMPLIFIER_GAIN: 20,
        Prop.GATE_HS_SOURCE: 1,
        Prop.GATE_HS_SINK: 1,
        Prop.GATE_LS_SOURCE: 1,
        Prop.GATE_LS_SINK: 1,
        Prop.GATE_DRIVE_TIME: 3,
        Prop.IMPEDANCE_KP: 5000,
        Prop.IMPEDANCE_KD: 100000,
        Prop.IMPEDANCE_TORQUE_LIMIT: 1000,
        Prop.IMPEDANCE_TORQUE_CONSTANT: 80000,
        Prop.IMPEDANCE_GEAR_EFFICIENCY: 900,
        Prop.IMPEDANCE_WATCHDOG_MS: 200,
    }
    return defaults.get(prop, 0)


@dataclass
class ConfigItem:
    prop: Prop
    category: Category
    label: str
    value: int


def build_config_items():
    props = [Prop(v) for v in range(Prop.FLASH_MAGIC, Prop.POSITION_HOME_MAX + 1)]
    props += [Prop.INVERSE_TORQUE, Prop.ANTI_COGGING_TORQUE_PERCENTAGE]
    props += [Prop(v) for v in range(Prop.GATE_HS_SOURCE, Prop.GATE_CONFIG_STATUS + 1)]
    props += [Prop(v) for v in range(Prop.IMPEDANCE_KP, Prop.IMPEDANCE_WATCHDOG_MS + 1)]
    return [ConfigItem(p, property_category(p), PROPERTY_LABELS.get(p, "Unknown"), default_value(p))
            for p in props]


def config_to_json_dict(items):
    return {"configuration": [{"property_id": int(i.prop), "label": i.label, "value": int(i.value)}
                              for i in items]}


def apply_config_json_dict(items, data) -> int:
    """Apply values from a saved configuration dict; returns the number of values loaded."""
    loaded = {}
    for entry in data.get("configuration", []):
        try:
            loaded[int(entry["property_id"])] = to_int32(int(entry["value"]))
        except (KeyError, TypeError, ValueError):
            continue
    count = 0
    for item in items:
        if int(item.prop) in loaded:
            item.value = loaded[int(item.prop)]
            count += 1
    return count


def parse_telemetry_csv(line: str):
    """Parse 'encoder,speed,torque,busV,pwm%,driverTemp,motorTemp' into 7 floats, or None."""
    parts = line.split(",")
    if len(parts) < 7:
        return None
    try:
        return tuple(float(p) for p in parts[:7])
    except ValueError:
        return None
