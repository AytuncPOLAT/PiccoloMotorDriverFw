"""Parsing and torque conversion helpers for the external torque sensor."""

import math
from typing import Optional


def parse_grams(line: str) -> Optional[float]:
    fields = line.split(",")
    if len(fields) < 3:
        return None
    try:
        grams = float(fields[2].strip())
    except ValueError:
        return None
    return grams if math.isfinite(grams) else None


def grams_to_torque_nm(grams: float, arm_length_cm: float) -> float:
    return grams * 9.80665 * arm_length_cm / 100000.0


def scale_motor_torque(raw_value: float, multiplier: float) -> float:
    return raw_value * multiplier
