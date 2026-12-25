"""Gamepad input via Windows XInput (Logitech F710 with its switch set to "X").

No third-party dependency: XInput is loaded with ctypes. On other platforms, or
when no pad is connected, `poll()` returns None.
"""

import ctypes
import sys
import time
from dataclasses import dataclass, field

STICK_DEADZONE = 0.12
TRIGGER_DEADZONE = 0.05
RESCAN_INTERVAL_S = 1.0

BUTTONS = {
    "DPAD_UP": 0x0001, "DPAD_DOWN": 0x0002, "DPAD_LEFT": 0x0004, "DPAD_RIGHT": 0x0008,
    "START": 0x0010, "BACK": 0x0020, "LS": 0x0040, "RS": 0x0080,
    "LB": 0x0100, "RB": 0x0200, "A": 0x1000, "B": 0x2000, "X": 0x4000, "Y": 0x8000,
}


def normalize_axis(raw: int, deadzone: float = STICK_DEADZONE) -> float:
    """Map a signed 16-bit stick value to [-1, 1] with a rescaled center deadzone."""
    value = max(-1.0, min(1.0, raw / (32767.0 if raw >= 0 else 32768.0)))
    magnitude = abs(value)
    if magnitude <= deadzone:
        return 0.0
    scaled = (magnitude - deadzone) / (1.0 - deadzone)
    return scaled if value > 0 else -scaled


def normalize_trigger(raw: int, deadzone: float = TRIGGER_DEADZONE) -> float:
    value = raw / 255.0
    return 0.0 if value <= deadzone else (value - deadzone) / (1.0 - deadzone)


@dataclass
class GamepadState:
    lx: float = 0.0
    ly: float = 0.0
    rx: float = 0.0
    ry: float = 0.0
    lt: float = 0.0
    rt: float = 0.0
    buttons: frozenset = field(default_factory=frozenset)

    def pressed(self, name: str) -> bool:
        return name in self.buttons


class _XInputGamepad(ctypes.Structure):
    _fields_ = [("wButtons", ctypes.c_ushort), ("bLeftTrigger", ctypes.c_ubyte),
                ("bRightTrigger", ctypes.c_ubyte), ("sThumbLX", ctypes.c_short),
                ("sThumbLY", ctypes.c_short), ("sThumbRX", ctypes.c_short), ("sThumbRY", ctypes.c_short)]


class _XInputState(ctypes.Structure):
    _fields_ = [("dwPacketNumber", ctypes.c_uint), ("Gamepad", _XInputGamepad)]


def state_from_raw(pad) -> GamepadState:
    return GamepadState(
        lx=normalize_axis(pad.sThumbLX), ly=normalize_axis(pad.sThumbLY),
        rx=normalize_axis(pad.sThumbRX), ry=normalize_axis(pad.sThumbRY),
        lt=normalize_trigger(pad.bLeftTrigger), rt=normalize_trigger(pad.bRightTrigger),
        buttons=frozenset(name for name, mask in BUTTONS.items() if pad.wButtons & mask))


class Gamepad:
    def __init__(self):
        self._get_state = self._load_xinput()
        self._slot = None
        self._next_scan = 0.0

    @staticmethod
    def _load_xinput():
        if not sys.platform.startswith("win"):
            return None
        for name in ("xinput1_4", "xinput1_3", "xinput9_1_0"):
            try:
                function = getattr(ctypes.windll, name).XInputGetState
            except (OSError, AttributeError):
                continue
            function.argtypes = [ctypes.c_uint, ctypes.POINTER(_XInputState)]
            function.restype = ctypes.c_uint
            return function
        return None

    @property
    def available(self) -> bool:
        return self._get_state is not None

    @property
    def connected(self) -> bool:
        return self._slot is not None

    def _read(self, slot):
        state = _XInputState()
        if self._get_state(slot, ctypes.byref(state)) != 0:
            return None
        return state_from_raw(state.Gamepad)

    def poll(self):
        """Return the current GamepadState, or None when no pad is connected."""
        if self._get_state is None:
            return None
        if self._slot is not None:
            state = self._read(self._slot)
            if state is not None:
                return state
            self._slot = None
        # Querying empty slots is slow, so rescan only occasionally.
        now = time.monotonic()
        if now < self._next_scan:
            return None
        self._next_scan = now + RESCAN_INTERVAL_S
        for slot in range(4):
            state = self._read(slot)
            if state is not None:
                self._slot = slot
                return state
        return None
