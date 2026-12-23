"""Leg rig configuration: geometry, actuator mapping and control settings (JSON persistent)."""

import json
import math
from dataclasses import asdict, dataclass, field

from leg_kinematics import LegGeometry

JOINT_NAMES = ("Hip abduction", "Hip flexion", "Knee")


@dataclass
class ActuatorConfig:
    address: int
    direction: int = 1            # +1 / -1, motor sign relative to the joint axis
    gear_ratio: float = 16.0
    reference_deg: float = 0.0    # actuator angle when the encoder reads zero_counts
    zero_counts: int = 0
    min_deg: float = -90.0
    max_deg: float = 90.0


@dataclass
class MotorBody:
    diameter: float = 71.0
    height: float = 60.0
    peak_torque_nm: float = 3.5   # at the gearbox output


@dataclass
class ControlSettings:
    stream_rate_hz: float = 50.0
    kp_nm_per_rad: float = 15.0
    kd_nm_s_per_rad: float = 0.4
    torque_limit_nm: float = 3.0
    watchdog_ms: int = 200
    foot_load_n: float = 25.0     # vertical load used for the static torque estimate


def _default_actuators():
    return [
        ActuatorConfig(address=1, min_deg=-35.0, max_deg=35.0),
        ActuatorConfig(address=2, min_deg=-90.0, max_deg=90.0),
        ActuatorConfig(address=3, min_deg=-160.0, max_deg=-10.0),
    ]


@dataclass
class RigConfig:
    geometry: LegGeometry = field(default_factory=LegGeometry)
    knee_motor_at_hip: bool = True    # belt/linkage drive -> knee actuator measures q2 + q3
    motor: MotorBody = field(default_factory=MotorBody)
    actuators: list = field(default_factory=_default_actuators)
    control: ControlSettings = field(default_factory=ControlSettings)
    port: str = ""
    baud: int = 115200

    @property
    def home_foot(self):
        """A comfortable standing pose: 75 % of the full reach, directly under the hip."""
        g = self.geometry
        return (0.0, g.hip_offset, -0.75 * g.max_reach)

    def joint_limits_rad(self):
        """Joint-space limits (q1, q2, q3); the knee limit is always the relative knee angle."""
        return [(math.radians(a.min_deg), math.radians(a.max_deg)) for a in self.actuators]

    def to_dict(self):
        return asdict(self)

    @classmethod
    def from_dict(cls, data):
        cfg = cls()
        cfg.geometry = LegGeometry(**{**asdict(cfg.geometry), **data.get("geometry", {})})
        cfg.motor = MotorBody(**{**asdict(cfg.motor), **data.get("motor", {})})
        cfg.control = ControlSettings(**{**asdict(cfg.control), **data.get("control", {})})
        loaded = data.get("actuators", [])
        cfg.actuators = [ActuatorConfig(**{**asdict(default), **(loaded[i] if i < len(loaded) else {})})
                         for i, default in enumerate(cfg.actuators)]
        cfg.knee_motor_at_hip = bool(data.get("knee_motor_at_hip", cfg.knee_motor_at_hip))
        cfg.port = str(data.get("port", cfg.port))
        cfg.baud = int(data.get("baud", cfg.baud))
        return cfg

    def save(self, path):
        with open(path, "w", encoding="utf-8") as fh:
            json.dump(self.to_dict(), fh, indent=2)

    @classmethod
    def load(cls, path):
        with open(path, "r", encoding="utf-8") as fh:
            return cls.from_dict(json.load(fh))
