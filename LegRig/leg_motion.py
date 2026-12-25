"""Foot trajectory patterns for rig testing. Each returns an (dx, dy, dz) offset from the centre pose."""

import math

PATTERNS = ("Manual", "Step cycle", "Circle (sagittal)", "Squat", "Side sway")


def pattern_offset(name, t, period, amplitude, lift, stance_fraction=0.6):
    phase = (t / period) % 1.0 if period > 0 else 0.0
    w = 2.0 * math.pi * phase
    if name == "Circle (sagittal)":
        return amplitude * math.cos(w), 0.0, amplitude * math.sin(w)
    if name == "Squat":
        return 0.0, 0.0, amplitude * math.sin(w)
    if name == "Side sway":
        return 0.0, amplitude * math.sin(w), 0.0
    if name == "Step cycle":
        # Stance: foot slides back on the ground. Swing: foot lifts and returns forward.
        if phase < stance_fraction:
            s = phase / stance_fraction
            return amplitude * (0.5 - s), 0.0, 0.0
        s = (phase - stance_fraction) / (1.0 - stance_fraction)
        x = amplitude * (-0.5 + (1.0 - math.cos(math.pi * s)) / 2.0)
        return x, 0.0, lift * math.sin(math.pi * s)
    return 0.0, 0.0, 0.0


def pattern_path(name, period, amplitude, lift, samples=120):
    if name == "Manual":
        return []
    return [pattern_offset(name, period * i / samples, period, amplitude, lift) for i in range(samples + 1)]


def gamepad_foot_velocity(state, speed):
    """Foot velocity (vx, vy, vz) in mm/s from a gamepad state, in the leg frame (x fwd, y left, z up).

    Left stick up/right moves the foot forward/right. The right trigger pushes the foot down (extends the
    leg), the left trigger pulls it up.
    """
    if state is None:
        return 0.0, 0.0, 0.0
    return state.ly * speed, -state.lx * speed, (state.lt - state.rt) * speed
