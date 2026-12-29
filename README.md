# Piccolo Motor Driver Firmware

Compact firmware for the Piccolo motor driver platform — STM32H7-based motor control, sensor drivers, and a small host GUI.

## Quick overview
- Core firmware: `AppLayer/`, `HardwareLayer/` — motor control, PID, telemetry.
- Drivers: `Drivers/` and `HardwareLayer/` (ADC, SPI, encoders, FDCAN, USB).
- GUI: `PiccoloGui/` — desktop interface for monitoring and control.

## Quickstart (Linux)
Prerequisites: CMake 3.22 or newer, Ninja, and the ARM toolchain (gcc-arm-none-eabi).

1. Configure & build (using CMake presets):

```
cd /path/to/PiccoloMotorDriverFw
cmake --preset Release
cmake --build --preset Release
```

2. Flash the device

```
./flash.sh
```

To select the Piccolo2 PCB profile explicitly:

```
cmake --preset Release-Piccolo2
cmake --build --preset Release-Piccolo2
```

The build directory contains both `PiccoloMotorDriver.elf` and
`PiccoloMotorDriver.hex`.

Release builds retain DWARF debug symbols while keeping size optimization
enabled. If optimization makes a variable unavailable during debugging, build
with the `Debug` preset instead.

3. Run the GUI (optional):

```
cd PiccoloGui
./build.sh
```

Notes:
- `flash.sh` wraps the platform-specific flashing steps; run with appropriate permissions.
- See `CMakePresets.json` for build configuration and targets.
- Piccolo2 uses the DRV8353S, 5 mΩ shunts, and the 47 kΩ / 1 kΩ supply divider
  from the KiCad schematic. PiccoloZero copies Piccolo2's pin mapping and supply
  divider, with the DRV8316R's integrated current sensing and no external shunts.
  Build it using
  `cmake --preset Release -B build/Release-PiccoloZero -DBOARD=PiccoloZero`
  followed by `cmake --build build/Release-PiccoloZero`.

## Motor control startup
On PiccoloZero, the DRV8316R constructor configures PC1 as a push-pull output
driven high to supply its VREF_ILIM analog reference.
The DRV8316R starts enabled with PB11/DRVOFF low so startup current-offset
calibration runs with the driver enabled. Motor control starts logically disarmed,
with zero PWM compare values; this is not a high-impedance bridge state.
The driver remains enabled until an explicit disarm or firmware error drives
DRVOFF high. Arming drives DRVOFF low. This does not change nSLEEP, which remains
high. PWM duties are cleared before enabling the bridge on each arm transition.
Piccolo2's gate-enable behavior is unchanged.

PiccoloZero converts current-sense voltages to amperes using a fixed 1.2 V/A
sensitivity matching the DRV8316R's startup gain setting. Changing that gain
requires updating the conversion; automatic gain tracking is not implemented.
Offset calibration and filtering are unchanged. This replaces PiccoloZero's
legacy shunt-based scaling, so existing current-loop PID settings and torque
command scaling need review before operating a motor. Piccolo2's current
conversion is unchanged.

Motor initialization applies the configuration loaded from flash (or the defaults
on first boot) to all PID controllers before creating the motor control task.
No PID write from PiccoloGui is required after a reboot. GUI configuration writes
continue to refresh the controllers at runtime; save changes to device flash if
they should persist across reboots.

### Torque direction
`inverseTorque` defaults to off. When enabled, it reverses the torque command in
torque, speed, and position modes; electrical-angle mode is unchanged.
In PiccoloGui, open **Motor Parameters**, toggle **Inverse Torque**, and click
**W** to apply it. **R** or **Read All** reads the current value; **Store** saves
the device configuration to flash so it survives a reboot.

The flag uses a previously reserved configuration word, preserving the existing
flash layout and property IDs. Older reserved values other than `1` load as off.

### Driver status
PiccoloGui polls **Driver Status** once per second while connected, independently
of motion auto-refresh. It shows bus voltage, signed d-axis motor current, motor
temperature from the winding NTC, the system error code
(`0` means no fault), and the firmware's logical armed state. Arm and Disarm
are confirmed by reading back that state; arming requires firmware that supports
driver status. Disarm still sends its command if status cannot be read.

Over USB or CAN, read the fields with `READ_REALTIME` (command `5`), one signed
32-bit little-endian value per response: bus voltage (`22`, mV), motor current
(`57`, mA), motor temperature (`58`, °C), error code (`59`), and armed state
(`60`, `0` or `1`). The existing `READ_FROM_DEVICE` bus-voltage register still
returns millivolts.

The firmware updates motor temperature once per second from `EXT0` (PA3,
ADC1 channel 15). Connect a 10 kΩ pull-up to the ADC reference supply and a
10 kΩ NTC (at 25 °C, Beta 3950 K) from EXT0 to analog ground. Motor temperature
is rounded to whole degrees Celsius. Register `58` returns `-2147483648`
before the first reading or when the ADC is near either rail (possible open
or short); PiccoloGuiPy shows `--` for that value. This is monitoring only,
not an automatic overtemperature shutdown.

Encoder inversion is no longer configurable. Existing flash layouts are
preserved, but the old direction setting is ignored. If it was enabled, verify
encoder direction and recalibrate the motor encoder offset before re-arming.

### Compact impedance CAN protocol

The separate `AppLayer/impedanceControlCommunication` module provides a
MIT-style compact exchange alongside the legacy protocol. This is a custom
variant, not a drop-in MIT motor interface: position scaling, CAN IDs, and
special-command handling differ.

- Classic CAN, 1 Mbit/s, standard 11-bit IDs.
- Node IDs are 0..255, loaded from the existing device-address configuration.
  Restart after changing the address.
- Command ID: `0x100 + node`; feedback ID: `0x200 + node`.
  Node 2 receives `0x102` and replies on `0x202`.
- Legacy CAN IDs and USB/RS485 serial frames are unchanged. This compact
  motor interface is CAN-only. The separate PiccoloZero bridge-only image
  below adds a USB tunnel without changing the motor firmware's USB protocol.

The eight-byte command uses big-endian bit packing:

| Byte | Contents |
| --- | --- |
| 0 | Position bits 15..8 |
| 1 | Position bits 7..0 |
| 2 | Velocity bits 11..4 |
| 3 | Velocity bits 3..0, then Kp bits 11..8 |
| 4 | Kp bits 7..0 |
| 5 | Kd bits 11..4 |
| 6 | Kd bits 3..0, then feedforward torque bits 11..8 |
| 7 | Feedforward torque bits 7..0 |

Position maps `0..65535` to `-180` through just below `+180` output-shaft
degrees, relative to the existing encoder/home reference:
`position_counts = round((raw_position - 32768) * counts_per_output_turn / 65536)`.
The result is bounded to the representable centered turn. This is an absolute
target within that turn, not a nearest-turn or shortest-path command.
Internally, full-resolution motor encoder counts are preserved.
Piccolo2 has 16,384 counts per motor revolution and a 16:1 gearbox:
`position_counts = (raw_position - 32768) * 4`. PiccoloZero currently has no
gearbox-ratio definition, so its existing controller uses 1:1; configure the
board's actual ratio before using a geared output.

The 12-bit fields map linearly over `0..4095`:

| Field | Physical range |
| --- | --- |
| Velocity | -45..+45 output-shaft rad/s |
| Kp | 0..500 Nm/rad |
| Kd | 0..5 Nm*s/rad |
| Feedforward torque | -18..+18 output-shaft Nm |

Signed 12-bit fields do not have an exact zero code: use the nearest code
(`2047` or `2048`). The controller's configured torque limit still applies,
even though the wire range allows +/-18 Nm.

Every valid command produces one six-byte feedback frame:
`[node, position_hi, position_lo, velocity_11_4,
(velocity_3_0 << 4) | torque_11_8, torque_7_0]`.
Position wraps into the centered output turn; velocity and torque saturate
to the ranges above. Torque is the existing controller's limited **commanded
joint torque**, not a measured load or phase current. Feedback is a snapshot
of the latest control state, not an acknowledgment that the new command has
already run in the control loop.

Set impedance mode (`7`) and arm explicitly using the existing interface.
Compact commands received while disarmed or in another mode return feedback
but do not apply setpoints, change mode, arm, or refresh the watchdog.
While armed in impedance mode, all five fields are submitted atomically for
the motor-control task; existing travel limits and watchdog remain active.
Streaming gains do not change flash/configuration values. Disarming restores
configured gains on the next inactive control cycle; configuration refreshes
also restore them. Legacy MIT all-`FF` arm/disarm/zero packets ending in
`FC`, `FD`, or `FE` are rejected, rather than executed as extreme commands.

CAN faults are reported through the existing driver-status error register
(`59`) and SystemError disarming/LED behavior:

| Code | Fault |
| --- | --- |
| 8 | CAN configuration/initialization/start failure |
| 9 | CAN TX enqueue failure, including full hardware FIFO |
| 10 | CAN receive/read failure or rejected compact command |
| 11 | Hardware RX loss or application command-queue overflow |
| 12 | CAN bus-off |

Malformed DLC/type frames are counted in `FdCanDriver::invalidRxFrames` and
discarded before application dispatch. Fault reporting runs in task context.
An existing system fault is retained rather than overwritten by a CAN fault.
Disarm clears a latched fault; persistent start/bus-off failures are reported
again. Bus-off recovery is not automatic: correct the bus fault and restart
the controller. No additional software TX retry queue is introduced here.

Run the focused host codec/controller tests on Linux:

```sh
g++ -std=c++14 -Wall -Wextra -Werror -DPICCOLO_GUI -DBOARD_PICCOLO2 \
  -include tests/impedance/dependencies.hpp \
  -Itests/impedance -IAppLayer -IAppLayer/Common -IHardwareLayer \
  tests/impedance/communication_test.cpp \
  AppLayer/impedanceControlCommunication.cpp AppLayer/ImpedanceControl.cpp \
  AppLayer/Common/SystemData.cpp -o /tmp/piccolo-impedance-test
/tmp/piccolo-impedance-test
```

### PiccoloZero USB-CAN bridge-only firmware

Use a **separate PiccoloZero board** as the USB bridge for all three CAN motor
nodes. This image does not construct motor hardware, initialize ADC/PWM/SPI
motor peripherals, start motor-control tasks, or modify stored motor settings.
It drives the DRV8316R's active-high DRVOFF pin high at startup and keeps the
power stage disabled. USB remains Full Speed; CAN remains classic 1 Mbit/s.

```sh
cmake --preset Release-PiccoloZero-Bridge
cmake --build --preset Release-PiccoloZero-Bridge
```

Outputs are `build/Release-PiccoloZero-Bridge/PiccoloUsbCanBridge.elf` and
`.hex`. The normal `Release-Piccolo2` motor build is unchanged.
Flash the bridge with the existing sector-preserving script:

```powershell
pwsh -NoProfile -ExecutionPolicy Bypass -File .\scripts\flash-device.ps1 `
  -Firmware .\build\Release-PiccoloZero-Bridge\PiccoloUsbCanBridge.elf
```

Connect bridge CAN and ground to the motor network and use proper termination.
Motor addresses 1, 2 and 3 are all remote CAN devices; **254 is reserved by
the Python host as its CAN reply address**, not an actuator. Motors need the
compact-protocol firmware described above. The bridge is a **generic raw CAN
transport**: it knows nothing about motor addresses, registers, command IDs,
payload packing or expected replies. Both GUIs use the shared Python transport
to translate their legacy motor operations and compact commands into raw CAN.
The host serializes motor exchanges to avoid legacy replies sharing CAN ID 254.
Bulk cogging-map chunk download still requires a direct motor USB connection.

In the Python configuration GUI, open **Jog -> Impedance** and select
**Compact CAN via PiccoloZero bridge** before Start. In Leg Rig's
**Impedance** tab, select **Compact CAN (PiccoloZero bridge)** before ARM
or STREAM. Legacy mode remains the default. Set each gearbox ratio to the
**motor firmware's** ratio, not the bridge board's ratio. Leg Rig saves the
selection in its JSON control settings.

Both clients discover bridge capabilities when connecting the driver port.
No probe response selects direct motor USB; an unsupported/faulted bridge
response is an explicit connection error. Torque-sensor ports are not probed.
The clients also check bridge support before arming in compact mode and
reject targets outside the centered output turn rather than wrapping them.
Capturing a GUI home/zero does not change the firmware's encoder origin:
the absolute encoded target must still be in the allowed turn. Compact
feedback contains wrapped single-turn position and commanded joint torque;
the real impedance-status and error registers are polled at most once per
200 ms per active node. Gains travel in every compact command; torque-limit
and watchdog changes still use legacy configuration writes.

The bridge processes USB parsing and transmissions in its main loop;
interrupts only copy bytes/CAN frames into bounded queues. Stalled CAN
transmissions (100 ms), overflow, and CAN controller faults
latch a bridge fault, light the error LED and return an explicit USB error.
CAN is closed and queued transmissions are aborted on a fault. Correct the
problem and disconnect/reconnect the driver port; commands are never replayed
automatically. Closing/opening the CDC port (DTR transition), or unplugging/
reconnecting USB, resets the bridge transport, clears its latched error,
discards old USB/CAN traffic and leaves CAN unconfigured/closed. The host
then explicitly configures and opens CAN again. A persistent wiring or bus
problem will produce a new fault; reconnect does not clear motor SystemErrors.
Missing application replies are **host timeouts**, not bridge faults.
Unsolicited CAN traffic is forwarded without waiting for a request.
Motor watchdogs remain responsible for loss-of-host safety; keep them enabled.
Disconnecting USB closes the bridge's CAN controller but does not disarm motors.
A bridge fault is distinct from a
motor's SystemError.

#### Generic bridge USB protocol v2

The bridge starts with CAN **unconfigured/closed**. No motor firmware is
included. The Python clients configure classic CAN at 1 Mbit/s, install
receive filters for legacy replies and compact feedback, then open CAN.
Reconnecting explicitly closes/reconfigures the channel, so a previous host
session cannot leave queued frames to be transmitted by the next session.

All multibyte values below are little-endian. USB packets are:

`[C9, 5B, version=2, kind, sequence:u16, payload_length:u16, payload, crc:u16]`

Payload length is 0..80; CRC16/XMODEM (initial value 0) covers header and
payload. The stream parser handles fragmentation, concatenation and bad
CRC/length resynchronization. Sequence is echoed for command completion;
unsolicited receive/error events use sequence 0. Sequence numbers are USB-only:
they do not guarantee CAN application-reply freshness, which belongs to the
motor protocol. Reserve nonzero sequences for host commands.

| Kind | Request payload | Reply |
|---|---|---|
| `00` capabilities | empty | 16 bytes, described below |
| `10` configure | nominal bitrate:u32, data bitrate:u32, mode:u8 | empty, same kind |
| `11` filter | slot:u8, flags:u8, ID:u32, mask:u32 | empty, same kind |
| `12` open | empty | empty, same kind |
| `13` close | empty | empty, same kind |
| `14` status | empty | 16 bytes, described below |
| `20` transmit | ID:u32, flags:u8, byte_length:u8, data | `22`, empty, after actual CAN transmission |
| `21` received event | not a host command | ID:u32, flags:u8, byte_length:u8, data |
| `7F` error | not a host command | one error-code byte |

CAN flags: bit 0 extended (29-bit) ID, bit 1 remote/RTR, bit 2 FD,
bit 3 BRS. RX additionally reports ESI in bit 4; TX must leave bit 4 clear.
Classic CAN allows byte lengths 0..8. FD allows 0..8, 12, 16, 20, 24,
32, 48, 64. Remote frames carry a requested length 0..8 but **no data**;
FD remote frames and BRS without FD are rejected.

Configure/open/filter operations do not transmit data frames. Configure and
filter require a closed channel. Configure restores accept-all filters;
there are eight mask-filter slots **per ID type**, with slot 0 initially
enabled in each bank. Filter flags: bit 0 extended bank, bit 1 enabled.
Match is `(received_ID & mask) == (ID & mask)`; enabled slots are ORed.
Unmatched frames are rejected. Close discards the configuration and queued RX;
configure again before reopening. Mode bits: bit 0 enable FD/BRS, bit 1
listen-only (no transmit or ACK), bit 2 internal loopback for isolated
controller testing without transmitting on the external CAN bus.
Listen-only and loopback are mutually exclusive.
Classic CAN is always available in FD mode.

Nominal rates must be 50,000..1,000,000 bit/s and divide 5,000,000 exactly.
Data rates must be 1,000,000..10,000,000 bit/s and divide 10,000,000 exactly.
Timing uses an 80% sample point at the existing 100 MHz FDCAN clock.
Typical settings: nominal 125k/250k/500k/1M; FD data 1M/2M/5M.
**FD electrical operation and maximum data rate depend on the installed
transceiver, wiring, termination and other devices; they are not established
by successful firmware configuration.** Keep the current motors on classic
1 Mbit/s. USB remains Full Speed; lossless capture of an arbitrarily busy
high-rate FD bus is not guaranteed. Narrow filters and drain RX continuously.

Capabilities bytes: `[version, fault, max_CAN_bytes, filters_per_bank,
features:u16, max_USB_payload:u16, max_nominal_bitrate:u32, max_data_bitrate:u32]`.
Features bits 0..5 advertise classic, extended IDs, RTR, FD/BRS, filters and
internal loopback.
Hosts must check version/capabilities and may ignore appended capability bytes.
Status bytes: `[version, fault, open, mode, reserved[4], RX_count:u32,
TX_complete_count:u32]`; counters wrap at 32 bits.
Errors 1..4 mean unsupported version, unsupported operation, invalid request,
and invalid channel state; these do not latch faults. Hardware errors 8..12
use the CAN SystemError codes and latch for the current CDC connection.
Hosts must assert DTR while using the bridge; dropping/reasserting DTR starts
a fresh, closed session and clears bridge faults. USB TX queue failure is
reported in subsequent capability/status probes if the error event could not
be queued. No silent overflow or automatic bus-off retries within a session
are attempted.

Only the old 16-byte `C9 5A` **capability probe** is retained for discovery;
it announces version 2. Old compact/legacy USB commands are not supported
by the new bridge. Updated clients still support v1 bridges and direct motor
USB. Update the GUIs together with this one-time bridge firmware upgrade.
Future motor command layouts/IDs belong exclusively in host/motor code;
changing this USB transport itself or exceeding its hardware limits can
still require a bridge firmware update.

The shared `SerialManager` exposes `use_raw_can`, `configure_can`, `set_can_filter`,
`open_can`, `close_can`, `send_can`, `receive_can` and `can_status` for other
host applications. For example (import from `PiccoloGuiPy` on the Python path):

```python
from serial_manager import SerialManager

link = SerialManager()
link.connect("COM29", 115200)
try:
    link.use_raw_can()  # Probe/close only: no transient motor-policy channel.
    link.configure_can(1000000, 2000000, fd=True, listen_only=True)
    link.set_can_filter(0, 0x123, 0x7FF)
    link.set_can_filter(0, 0, 0, extended=True, enabled=False)
    link.open_can()
    frame = link.receive_can(timeout_s=1.0)
    print(frame.identifier, frame.flags, frame.data)
finally:
    link.close_can()
    link.disconnect()
```

`send_can` accepts arbitrary IDs/payloads, flags and optional RTR `length`;
its completion confirms CAN transmission, **not application acknowledgement**.
The host maintains a bounded RX queue while waiting for transmit completions
and motor replies. Do not ignore receive-overflow errors; stop/reconnect.

Host-side validation:

```powershell
py -3 -m unittest discover -s PiccoloGuiPy -p test_piccolo_gui.py
py -3 -m unittest discover -s LegRig -p test_leg_kinematics.py
```

The actual generic bridge also has hardware-independent C++ tests:

```sh
g++ -std=c++17 -Wall -Wextra -Werror -DPICCOLO_GUI \
  -Itests/bridge -IBridge -IHardwareLayer -IAppLayer/Common \
  tests/bridge/bridge_test.cpp Bridge/UsbCanBridge.cpp \
  AppLayer/Common/Crc16.cpp -o /tmp/piccolo-bridge-test
/tmp/piccolo-bridge-test
```

For the attached bridge only, an opt-in hardware regression exercises classic
0..8-byte frames, standard/extended IDs, remote frames, all FD lengths through
64 bytes with BRS at 2/5 Mbit/s, and actual hardware mask filters.
It uses **internal loopback only**, closes CAN afterwards, and sends no
external CAN or motor commands:

```powershell
$env:PICCOLO_BRIDGE_TEST_PORT = "COM29"
$env:PYTHONPATH = (Resolve-Path .\PiccoloGuiPy).ProviderPath
py -3 -m unittest test_piccolo_gui.RawBridgeHardwareTests
Remove-Item Env:PICCOLO_BRIDGE_TEST_PORT
Remove-Item Env:PYTHONPATH
```

Internal loopback bypasses transceiver delay compensation; normal FD/BRS
operation enables it. Loopback does not validate the external transceiver
or a multi-node CAN FD network.

### DRV8353S gate driver configuration
PiccoloGui's **Gate Driver (DRV8353S)** section exposes high-/low-side source and
sink current, peak drive time, and CSA gain (5, 10, 20, or 40 V/V). **W** applies
each setting immediately and verifies the device response; **R** / **Read All**
read the configuration. **Store** persists all settings across reboots; JSON
save/load includes them.

Defaults remain 50 mA source / 100 mA sink on both sides, 4000 ns drive time,
and 20 V/V CSA gain. Existing flash settings are retained; a version marker in
reserved space initializes only the newly implemented gate settings on upgrade.
Current conversion scales relative to the existing 20 V/V calibration.

Status codes: 0 = OK, 1 = unsupported IC, 2 = invalid value, 3 = SPI/readback
failure. Failed SPI writes do not commit configuration and disarm the motor.
No disarm requirement is enforced for setting changes; changing strength or gain
while driving can disturb motor control. DRV8316R configuration is not supported.

## Weight-to-torque GUI (Windows)

Run from the repository root with Python 3:

```
py -3 -m pip install -r scripts\requirements.txt
py -3 scripts\weight_torque_gui.py
```

The weight sensor port defaults to COM36; choose the motor driver's port
separately. Both baud rates default to 115200 and can be changed in the GUI.
The sensor should send comma-separated ASCII lines; the third field is used as
the weight in grams and may include a `g`/`grams` suffix. The slider scales grams into the
integer torque command sent using the firmware's serial frame format. Starting
output selects torque control but does not arm the motor. Stopping output or
losing fresh weight data sends a zero torque command.

## Caches and DMA buffers
The Cortex-M7 instruction and data caches are enabled at startup. Any memory a DMA
controller reads or writes must be declared with `DMA_BUFFER` from
`HardwareLayer/DmaMemory.hpp`. Those buffers are placed in the `.dma_buffer` section in
D2 SRAM (`0x30000000`, 32 KB). The MPU maps that SRAM as non-cacheable, and startup
clears it. Do not pass ordinary stack, `.data`, or `.bss` buffers directly to DMA; copy
them into a `DMA_BUFFER` first, as the RS485 transmit path does. DTCM cannot be used for
DMA1/DMA2 buffers.

The core runs at 400 MHz (25 MHz HSE / 5 × 80), which requires regulator scale VOS1 and
two flash wait states (`Hardware::SystemClockConfig`). Running at VOS3 causes corrupted
flash fetches and a boot-time MemManage fault once the caches are enabled.
## Project layout
- `AppLayer/` — application logic and control loops.
- `HardwareLayer/` — hardware abstraction and peripheral drivers.
- `PiccoloGui/` — host GUI and tools.
- `scripts/` — utility scripts, including the weight-to-torque GUI.

## License
This project is covered by the terms in the `LICENSE` file.

Questions or issues: please open an issue in the repository.
