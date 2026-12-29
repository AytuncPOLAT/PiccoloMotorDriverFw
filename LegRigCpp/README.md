# Native Leg Rig

Standalone C++17 alternative to [the Python Leg Rig](../LegRig/README.md).
The Python application and firmware are unchanged by this project.

- Dear ImGui controls, ImPlot telemetry and a depth-tested OpenGL 3D viewport.
- Dedicated worker for serial I/O, trajectories and Windows XInput. Rendering
  does not schedule motor updates. Latest-state snapshots and bounded queues,
  logs and history prevent UI backlogs.
- Compatible rig JSON: geometry, coupled-knee mapping, encoder references,
  joint limits, gains, watchdog and compact-CAN selection.
- Generic USB-CAN bridge v2, classic CAN at 1 Mbit/s, three motor nodes.
  Legacy impedance and compact CAN are supported. Direct motor USB supports
  legacy commands; the old motor-aware bridge v1 is not supported.

## Windows build

Requires CMake 3.21+, Git, OpenGL and Visual Studio C++ tools (2019 or newer).
Windows 10 version 1803 or newer is required for high-resolution waitable timers.
The first configure downloads the declared GLFW, Dear ImGui, ImPlot and
nlohmann JSON dependencies. No Python runtime is needed.

From PowerShell in this folder:

```powershell
cmake -S . -B "$env:LOCALAPPDATA\PiccoloMotorDriverFw\LegRigCpp-build" -G "Visual Studio 16 2019" -A x64
cmake --build "$env:LOCALAPPDATA\PiccoloMotorDriverFw\LegRigCpp-build" --config Release --parallel
ctest --test-dir "$env:LOCALAPPDATA\PiccoloMotorDriverFw\LegRigCpp-build" -C Release --output-on-failure
& "$env:LOCALAPPDATA\PiccoloMotorDriverFw\LegRigCpp-build\Release\LegRigCpp.exe"
```

Use the corresponding generator for a newer Visual Studio. A local Windows
checkout avoids MSBuild case-normalized dependency warnings on WSL UNC sources;
the application also builds from UNC sources with a local build directory.
The executable may require the Microsoft Visual C++ x64 runtime.

For headless core/transport tests, configure with `-DLEGRIG_BUILD_GUI=OFF`.
Linux GUI builds additionally require the GLFW/X11 and OpenGL development
packages. POSIX serial currently supports 115200 baud only; USB CDC ignores
the selected baud. Gamepad support is Windows XInput only.

## First use

1. Launch without hardware. **Stream (no arm)** runs the simulated feedback;
   edit foot/joint targets or enable a trajectory. Drag the viewport to orbit,
   use the wheel to zoom, and optionally display the workspace.
2. In **Rig**, load an existing Python `leg_config.json`, or configure geometry
   and motor mapping manually. Save explicitly; the default file is in the
   working directory. `--config FILE` selects a different configuration.
3. Check node addresses, directions, firmware-matching gear ratios, encoder
   references and limits. Connect to the bridge port. Connection does not arm
   motors or start a stream.
4. Choose legacy or compact mode in **Control**, while stopped. For the generic
   bridge use the existing v2 bridge firmware; no bridge changes are required.
5. Support/unload the leg, set conservative gains and torque limits, and use
   **Use measured pose** before **ARM + STREAM**. A measured/target difference
   above 10 degrees is refused, rather than offering the Python UI's override.
6. **STOP / DISARM**, Escape or gamepad B stops transmission, cancels trajectories
   and requests disarm of all three drivers. Stopping does not replay queued
   actions. Shutdown also attempts disarm. Watchdogs are the fallback if a
   communication failure prevents delivery; host "NOT ARMED" is not confirmation
   that a disconnected physical driver has disarmed.

Capture zero only updates the host's encoder mapping; save JSON afterwards.
It does not reset firmware encoder zero. Compact commands must remain inside
the absolute centered output turn (-180 to below +180 degrees), including
host offsets. Invalid targets stop streaming instead of wrapping.

Geometry, limits, mapping and protocol edits require STOP. Gains, torque limit,
watchdog and requested refresh rate can be changed live. Keep the watchdog
longer than the worst-case communication cycle, not just its nominal period.
Five consecutive application-response timeouts on a node stop/disarm the rig;
bridge faults or uncertain TX completion fail closed immediately. Feedback
ages are shown, incomplete cycles do not create fresh plot samples, and actual
status/error registers are polled independently of compact feedback.

Feedback torque is **commanded actuator torque**, not measured joint torque.
Static load estimates are separate. The UI shows actual refresh rate, I/O cycle
duration, sample ages, missed deadlines and render FPS. Motor exchanges remain
sequential; C++ does not eliminate USB Full Speed/CAN latency or make Windows
hard real-time.

Windows serial polling and stream scheduling use local high-resolution waitable
timers, not coarse `Sleep`/condition-variable timeouts. They do not change the
system-wide timer resolution. STOP/actions can interrupt the worker's timer.

## Validation

CTest exercises FK/IK, mapping/configuration, all 65,536 compact position codes,
framing/CRC recovery, fake-port v2/direct-USB exchanges, bridge faults and
uncertain transmissions, pose-jump arming refusal, worker STOP and live mapping
protection. The GUI test creates a hidden real OpenGL window, renders 120 frames
and runs the independent simulation worker. It never opens a serial port.
Deferred-response tests also check a three-node compact cycle against a 10 ms
mean budget and a 100 Hz worker against an 80..120 Hz achieved-rate range.
Those are mock-transport regression thresholds, not hardware throughput claims.

```powershell
.\LegRigCpp.exe --smoke-frames 120 --screenshot preview.ppm
```

This validates software and rendering, not real motor response. Start hardware
testing at a low rate with a supported leg and an accessible power cut-off.
