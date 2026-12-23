"""Rolling telemetry buffer (port of TelemetryBuffer in app_models.hpp)."""

from collections import deque

CHANNELS = ("speed", "current", "position", "bus_voltage", "pwm_percent",
            "driver_temp", "motor_temp", "multi_turn_encoder", "torque")


class TelemetryBuffer:
    def __init__(self, time_window_s: float = 10.0, capacity: int = 6000):
        self.time_window_s = time_window_s
        self.capacity = capacity
        self.t = deque()
        self.channels = {name: deque() for name in CHANNELS}
        self.version = 0

    def __len__(self):
        return len(self.t)

    def last(self, name: str, default: float = 0.0) -> float:
        series = self.channels[name]
        return series[-1] if series else default

    def has(self, name: str) -> bool:
        return bool(self.channels[name])

    def push(self, t: float, **values):
        self.t.append(t)
        for name in CHANNELS:
            self.channels[name].append(float(values.get(name, self.last(name))))
        self.trim()
        self.version += 1

    def set_time_window(self, seconds: float):
        self.time_window_s = seconds
        self.trim()
        self.version += 1

    def _pop_front(self):
        self.t.popleft()
        for series in self.channels.values():
            series.popleft()

    def trim(self):
        while self.t and (self.t[-1] - self.t[0]) > self.time_window_s:
            self._pop_front()
        while len(self.t) > self.capacity:
            self._pop_front()
