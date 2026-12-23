# Leg Rig

Host software for a single 3-DOF leg test rig (hip abduction, hip flexion, knee) built from Piccolo drivers.
It solves inverse kinematics, shows the leg in 3D and streams joint targets to the three drivers through one
USB port (frames for other addresses are bridged onto CAN by the firmware).

```
py -3 leg_rig.py            # runs in simulation mode when not connected
py -3 -m unittest           # kinematics / config tests
```

Requires `numpy`, `matplotlib` and `pyserial`. The serial protocol code is reused from `../PiccoloGuiPy`.

## Conventions

- Leg frame: origin at the hip, **x forward, y left, z up**, millimetres.
- `q1` abduction about x; `q2` hip and `q3` knee about the abducted y axis. All zero = leg straight down.
  A backward-bending knee has `q3 < 0`.
- Hip offset 0 gives a spherical hip (all three hip axes intersect).
- With **Knee motor at hip** (belt/linkage drive) the knee actuator turns by `q2 + q3`; joint limits are always
  entered as joint angles.
- Motor counts: `zero_counts + direction * gear * (angle - reference) * 16384 / 2π`.

## Using the rig

1. **Geometry**: set the link lengths, motor size and foot load. The joint table shows the static actuator
   torque (τ = Jᵀ F) against the motor peak torque.
2. **Motors**: set each driver's address, direction and limits. After power-up, hold the leg in the reference
   pose and click **Capture zero**, then use *File → Save config* (`leg_config.json`).
3. **Connect → ARM → STREAM**. ARM sets position mode (3). If the measured pose is more than 10° away from the
   commanded pose, ARM asks for confirmation first. **STOP / Esc** stops streaming and disarms all drivers.
4. Move the foot with the X/Y/Z sliders (IK) or the joints directly (FK), or run a motion pattern
   (step cycle, circle, squat, side sway).

The Impedance tab is a placeholder: the firmware has no impedance mode yet, so the rig streams position
targets for now.
