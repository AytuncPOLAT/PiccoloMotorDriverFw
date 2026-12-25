import json
import struct
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import protocol as p
from serial_manager import SerialError, SerialManager
from torque_sensor import grams_to_torque_nm, parse_grams, scale_motor_torque


class FakeDevicePort:
    """Minimal firmware simulator implementing the pyserial calls SerialManager uses."""

    def __init__(self, address=1, noise=b""):
        self.address = address
        self.registers = {int(prop): 0 for prop in p.Prop}
        self.registers[p.Prop.GATE_DRIVER_TYPE] = p.GATE_DRIVER_8353
        self.cogging_map = list(range(p.COGGING_MAP_SIZE))
        self.rx = bytearray(noise)
        self.written = []
        self.silent = False

    def reset_input_buffer(self):
        pass

    def reset_output_buffer(self):
        pass

    def flush(self):
        pass

    def close(self):
        pass

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, n):
        data = bytes(self.rx[:n])
        del self.rx[:n]
        return data

    def write(self, data):
        self.written.append(bytes(data))
        frame = p.parse_frame(bytes(data))
        if frame is None or frame.message_id != self.address or self.silent:
            return len(data)
        if frame.command == p.Cmd.PING:
            self.rx += p.build_frame(self.address, p.Cmd.PING_RESPONSE)
        elif frame.command == p.Cmd.READ_FROM_DEVICE and frame.register_address == p.Prop.COGGING_MAP_CHUNK:
            first = struct.unpack("<I", frame.data)[0]
            count = min(p.COGGING_MAP_CHUNK_SAMPLES, p.COGGING_MAP_SIZE - first)
            self.rx += p.build_cogging_chunk(self.address, first, self.cogging_map[first:first + count])
        elif frame.command == p.Cmd.READ_FROM_DEVICE:
            self.rx += p.build_value_frame(self.address, p.Cmd.READ_FROM_DEVICE, frame.register_address,
                                           self.registers.get(frame.register_address, 0))
        elif frame.command == p.Cmd.READ_REALTIME:
            self.rx += p.build_value_frame(self.address, p.Cmd.READ_REALTIME, frame.register_address,
                                           self.registers[frame.register_address])
        elif frame.command == p.Cmd.DRIVER_ARM and not self.registers[p.Prop.ERROR_CODE]:
            self.registers[p.Prop.IS_ARMED] = 1
        elif frame.command == p.Cmd.DRIVER_DISARM:
            self.registers[p.Prop.IS_ARMED] = 0
            self.registers[p.Prop.ERROR_CODE] = 0
        elif frame.command == p.Cmd.WRITE_TO_DEVICE:
            self.registers[frame.register_address] = frame.value
        return len(data)


class ProtocolTests(unittest.TestCase):
    def test_crc_matches_firmware_table(self):
        # Spot-check entries of crc16Table in AppLayer/Common/Crc16.hpp, plus the CRC-16/XMODEM check value.
        self.assertEqual(p._CRC_TABLE[1], 0x1021)
        self.assertEqual(p._CRC_TABLE[0x80], 0x9188)
        self.assertEqual(p._CRC_TABLE[255], 0x1EF0)
        self.assertEqual(p.crc16(b"123456789"), 0x31C3)

    def test_frame_layout_and_round_trip(self):
        raw = p.build_value_frame(3, p.Cmd.WRITE_TO_DEVICE, p.Prop.PID_DQ_KP, -2)
        self.assertEqual(len(raw), p.SERIAL_FRAME_SIZE)
        self.assertEqual(raw[:5], bytes([3, p.HOST_SOURCE_ID, p.Prop.PID_DQ_KP, p.Cmd.WRITE_TO_DEVICE, 0]))
        self.assertEqual(raw[5:9], struct.pack("<i", -2))
        frame = p.parse_frame(raw)
        self.assertEqual((frame.message_id, frame.register_address, frame.value), (3, p.Prop.PID_DQ_KP, -2))
        self.assertIsNone(p.parse_frame(raw[:-1] + bytes([raw[-1] ^ 0xFF])))

    def test_find_frame_skips_garbage(self):
        good = p.build_value_frame(1, p.Cmd.READ_FROM_DEVICE, 5, 42)
        frame = p.find_frame(b"\x00hello\n" + good, lambda f: f.register_address == 5)
        self.assertEqual(frame.value, 42)

    def test_cogging_chunk_frame_size(self):
        self.assertEqual(len(p.build_cogging_chunk(1, 0, range(64))), p.COGGING_CHUNK_FRAME_SIZE)
        self.assertEqual(p.COGGING_CHUNK_FRAME_SIZE, 266)

    def test_config_items_match_cpp_model(self):
        items = p.build_config_items()
        props = [i.prop for i in items]
        self.assertEqual(props[:27], list(p.Prop)[:27])
        self.assertEqual(props[27:29], [p.Prop.INVERSE_TORQUE, p.Prop.ANTI_COGGING_TORQUE_PERCENTAGE])
        self.assertNotIn(41, props)
        self.assertEqual(props[29:36], [p.Prop(v) for v in range(p.Prop.GATE_HS_SOURCE,
                                                                  p.Prop.GATE_CONFIG_STATUS + 1)])
        self.assertEqual(props[36:], [p.Prop(v) for v in range(p.Prop.IMPEDANCE_KP,
                                                                p.Prop.IMPEDANCE_WATCHDOG_MS + 1)])
        by_prop = {i.prop: i for i in items}
        self.assertEqual(by_prop[p.Prop.CURRENT_AMPLIFIER_GAIN].category, p.Category.GATE_DRIVER)
        self.assertEqual(by_prop[p.Prop.INVERSE_TORQUE].category, p.Category.MOTOR_PARAMETERS)
        self.assertEqual(by_prop[p.Prop.FLASH_MAGIC].value, -1091584273)

    def test_config_json_round_trip_is_compatible_with_cpp_file(self):
        items = p.build_config_items()
        items[5].value = 1234
        data = json.loads(json.dumps(p.config_to_json_dict(items)))
        self.assertEqual(data["configuration"][5], {"property_id": 5, "label": "PID DQ Kp", "value": 1234})
        fresh = p.build_config_items()
        self.assertEqual(p.apply_config_json_dict(fresh, data), len(fresh))
        self.assertEqual(fresh[5].value, 1234)

    def test_parse_telemetry_csv(self):
        self.assertEqual(p.parse_telemetry_csv("1,2,3,4,5,6,7"), (1, 2, 3, 4, 5, 6, 7))
        self.assertIsNone(p.parse_telemetry_csv("1,2,3"))
        self.assertIsNone(p.parse_telemetry_csv("a,2,3,4,5,6,7"))


class SerialManagerTests(unittest.TestCase):
    def make(self, **kwargs):
        device = FakeDevicePort(**kwargs)
        manager = SerialManager(port_factory=lambda _port, _baud: device)
        manager.connect("FAKE", 115200)
        return manager, device

    def test_read_write_property(self):
        manager, device = self.make(address=2)
        manager.write_property(2, p.Prop.PID_SPD_KP, 2000)
        self.assertEqual(device.registers[p.Prop.PID_SPD_KP], 2000)
        self.assertEqual(manager.read_property(2, p.Prop.PID_SPD_KP), 2000)

    def test_read_tolerates_leading_text_and_times_out_when_silent(self):
        manager, device = self.make(noise=b"debug line\r\n")
        device.registers[p.Prop.DC_BUS_VOLTAGE] = 2400
        self.assertEqual(manager.read_property(1, p.Prop.DC_BUS_VOLTAGE), 2400)
        device.silent = True
        with self.assertRaises(SerialError):
            manager.read_property(1, p.Prop.DC_BUS_VOLTAGE, timeout_s=0.05)

    def test_ping_and_commands(self):
        manager, device = self.make()
        self.assertGreaterEqual(manager.ping(1), 0.0)
        manager.arm(1)
        manager.send_command(1, p.Cmd.MOTION_SPEED_COMMAND, -500)
        arm, speed = (p.parse_frame(raw) for raw in device.written[-2:])
        self.assertEqual(arm.command, p.Cmd.DRIVER_ARM)
        self.assertEqual((speed.command, speed.value), (p.Cmd.MOTION_SPEED_COMMAND, -500))

    def test_driver_status_reads_measurements_and_arm_state(self):
        manager, device = self.make(address=2)
        device.registers.update({p.Prop.DC_BUS_VOLTAGE: 24120, p.Prop.MOTOR_CURRENT: -1234,
                                 p.Prop.MOTOR_TEMPERATURE: 25})
        manager.set_armed(2, True)
        self.assertEqual(manager.read_driver_status(2), p.DriverStatus(24.12, -1.234, 25, 0, True))
        manager.set_armed(2, False)
        self.assertFalse(manager.read_driver_status(2).is_armed)

    def test_arm_rejected_by_firmware_is_reported(self):
        manager, device = self.make()
        device.registers[p.Prop.ERROR_CODE] = 3
        with self.assertRaisesRegex(SerialError, "Driver did not arm"):
            manager.set_armed(1, True)
        status = manager.read_driver_status(1)
        self.assertFalse(status.is_armed)
        self.assertEqual(status.error_code, 3)

    def test_arm_is_not_sent_without_status_support(self):
        manager, device = self.make()
        device.silent = True
        with self.assertRaises(SerialError):
            manager.set_armed(1, True)
        self.assertEqual([p.parse_frame(raw).command for raw in device.written], [p.Cmd.READ_REALTIME])

    def test_cogging_chunk_download(self):
        manager, _device = self.make()
        self.assertEqual(manager.read_cogging_chunk(1, 4032), list(range(4032, 4096)))
        with self.assertRaises(SerialError):
            manager.read_cogging_chunk(1, p.COGGING_MAP_SIZE)

    def test_poll_lines_splits_text(self):
        manager, device = self.make()
        device.rx += b"1,2,3,4,5,6,7\r\npartial"
        self.assertEqual(manager.poll_lines(), ["1,2,3,4,5,6,7"])
        device.rx += b" line\n"
        self.assertEqual(manager.poll_lines(), ["partial line"])

    def test_requires_connection(self):
        with self.assertRaises(SerialError):
            SerialManager().read_property(1, p.Prop.SERIAL_NO)


class TorqueSensorTests(unittest.TestCase):
    def test_parse_grams_from_third_csv_value(self):
        self.assertEqual(parse_grams("12,34,567.8,90"), 567.8)
        self.assertIsNone(parse_grams("12,34"))
        self.assertIsNone(parse_grams("12,34,not-a-number"))
        self.assertIsNone(parse_grams("12,34,nan"))

    def test_grams_to_newton_meters(self):
        self.assertAlmostEqual(grams_to_torque_nm(1000, 10), 0.980665)

    def test_scale_motor_torque(self):
        self.assertAlmostEqual(scale_motor_torque(250, 0.004), 1.0)


class ArmControlTests(unittest.TestCase):
    def setUp(self):
        import tkinter as tk
        from panels import TelemetryPanel
        from telemetry import TelemetryBuffer

        self.root = tk.Tk()
        self.addCleanup(self.root.destroy)
        self.ctx = SimpleNamespace(serial=Mock(is_connected=True), worker=Mock(),
                                   device_address=lambda: 1, log=Mock(), logging_enabled=True,
                                   telemetry=TelemetryBuffer())
        self.panel = TelemetryPanel(self.root, self.ctx)
        self.panel.set_driver_status(p.DriverStatus(24.12, -1.23, 25, 0, False))
        self.panel.pack_panel(fill="x")
        self.root.update()

    def test_circular_control_works_when_collapsed(self):
        self.panel.set_collapsed(True)
        self.root.update()
        control = self.panel.header_arm
        self.assertTrue(control.winfo_ismapped())
        self.assertEqual(control.type(self.panel._arm_circle), "oval")
        self.assertFalse(hasattr(self.panel, "arm_button"))

        control.event_generate("<Button-1>", x=1, y=1)
        self.ctx.worker.submit.assert_not_called()
        control.event_generate("<Button-1>", x=44, y=44)
        job, done, _failed = self.ctx.worker.submit.call_args.args
        self.assertFalse(self.panel.armed)
        job()
        self.ctx.serial.set_armed.assert_called_once_with(1, True)
        done(None)
        self.assertTrue(self.panel.armed)
        self.assertEqual(control.itemcget(self.panel._arm_text, "text"), "Disarm")

        self.panel._activate_arm(None)
        job, done, _failed = self.ctx.worker.submit.call_args.args
        job()
        self.ctx.serial.set_armed.assert_called_with(1, False)
        done(None)
        self.assertFalse(self.panel.armed)

    def test_failed_arm_keeps_control_disarmed(self):
        self.panel._activate_arm(None)
        _job, _done, failed = self.ctx.worker.submit.call_args.args
        failed(SerialError("Write failed"))
        self.assertIsNone(self.panel.armed)
        self.assertEqual(self.panel.header_arm.itemcget(self.panel._arm_text, "text"), "Disarm")
        self.ctx.log.assert_called_once_with("Arm/Disarm failed: Write failed")

    def test_status_updates_arm_indicator_after_firmware_fault(self):
        self.panel.set_driver_status(p.DriverStatus(24.12, -1.23, 25, 0, True))
        self.panel.set_driver_status(p.DriverStatus(18.0, 0, 25, 3, False))
        self.assertFalse(self.panel.armed)
        self.assertIn("Error Code: 3   Driver: Disarmed", self.panel.values_label.cget("text"))
        self.assertIn("25 \u00b0C (placeholder)", self.panel.values_label.cget("text"))


class TorqueCalibrationPanelTests(unittest.TestCase):
    def setUp(self):
        import tkinter as tk
        from panels import TorqueCalibrationPanel

        self.root = tk.Tk()
        self.addCleanup(self.root.destroy)
        serial = Mock(is_connected=False)
        serial.list_ports.return_value = []
        self.ctx = SimpleNamespace(torque_sensor_serial=serial, serial=Mock(is_connected=False),
                                   worker=Mock(), log=Mock(), device_address=lambda: 1)
        self.panel = TorqueCalibrationPanel(self.root, self.ctx)

    def test_plot_enable_is_unchecked_by_default_and_gates_calibration_capture(self):
        self.assertFalse(self.panel.plot_enabled_var.get())
        self.panel.on_motor_torque(25)
        self.assertEqual(list(self.panel._motor_raw), [])

        self.panel.plot_enabled_var.set(True)
        self.panel._on_plot_enabled_changed()
        self.panel.on_motor_torque(25)
        self.assertEqual(list(self.panel._motor_raw), [25.0])

    def test_sensor_reading_remains_live_while_plot_is_disabled(self):
        self.panel._on_sensor_lines(["1,2,500"])
        self.assertEqual(self.panel.grams_label.cget("text"), "500.00 g")
        self.assertEqual(self.panel.torque_label.cget("text"), "0.490 N·m")
        self.assertEqual(list(self.panel._external_grams), [])

    def test_unchecking_stops_calibration_capture_without_affecting_other_polling(self):
        self.panel.plot_enabled_var.set(True)
        self.panel._on_plot_enabled_changed()
        self.panel.on_motor_torque(25)
        self.panel.plot_enabled_var.set(False)
        self.panel._on_plot_enabled_changed()
        self.panel.on_motor_torque(30)
        self.assertEqual(list(self.panel._motor_raw), [25.0])


class AutoRefreshTorqueReadTests(unittest.TestCase):
    def _run_fast_job(self):
        from piccolo_gui import PiccoloApp

        serial = Mock()
        worker = Mock()
        app = SimpleNamespace(
            device_address=lambda: 1,
            serial=serial,
            _fast_busy=False,
            _last_fast=0.0,
            telemetry_panel=SimpleNamespace(refresh_interval=0.1),
            worker=worker,
            _on_fast=Mock(),
            _on_fast_error=Mock(),
        )
        PiccoloApp._auto_refresh(app, now=1.0)
        job = worker.submit.call_args.args[0]
        job()
        return serial

    def test_auto_refresh_requests_torque_independent_of_calibration_checkbox(self):
        serial = self._run_fast_job()
        props = [call.args[1] for call in serial.read_property.call_args_list]
        self.assertEqual(props, [p.Prop.MULTI_TURN_ENCODER, p.Prop.MOTION_SPEED, p.Prop.MOTION_TORQUE])

    def test_telemetry_torque_value_comes_from_stream_not_property_request(self):
        from piccolo_gui import PiccoloApp
        from telemetry import TelemetryBuffer

        app = SimpleNamespace(_poll_busy=True, log=Mock(), _elapsed=lambda: 1.0,
                              telemetry=TelemetryBuffer(), _last_torque=0.0)
        PiccoloApp._on_lines(app, ["1,2,345,4,5,6,7"])
        self.assertEqual(app._last_torque, 345.0)
        self.assertEqual(app.telemetry.last("torque"), 345.0)

    def test_driver_torque_refresh_is_forwarded_to_calibration_independent_of_checkbox(self):
        from piccolo_gui import PiccoloApp

        calibration = SimpleNamespace(on_motor_torque=Mock())
        app = SimpleNamespace(
            _fast_busy=True,
            _last_encoder=0.0,
            _last_speed=0.0,
            _last_torque=0.0,
            torque_calibration=calibration,
            _push_with_last=Mock(),
            log=Mock(),
        )
        PiccoloApp._on_fast(app, ({p.Prop.MOTION_TORQUE: 123}, None))
        calibration.on_motor_torque.assert_called_once_with(123.0)


class FakeGamepad:
    available = True

    def __init__(self):
        self.state = None

    def poll(self):
        return self.state


class GamepadTests(unittest.TestCase):
    def test_axis_normalization_applies_deadzone_and_full_scale(self):
        from gamepad import normalize_axis
        self.assertEqual(normalize_axis(1000), 0.0)
        self.assertEqual(normalize_axis(32767), 1.0)
        self.assertEqual(normalize_axis(-32768), -1.0)
        self.assertAlmostEqual(normalize_axis(16384), -normalize_axis(-16384), places=3)

    def test_left_stick_maps_to_joint_position_and_feedforward(self):
        from panels import impedance_setpoint
        # Full right on a 16:1 joint with 0.5 rad range.
        target, torque = impedance_setpoint(1.0, -0.5, 1000, 0.5, 2.0, 16.0)
        self.assertEqual(target, 1000 + round(0.5 * 16384 * 16 / (2 * 3.141592653589793)))
        self.assertEqual(torque, -1000)


class ImpedancePanelTests(unittest.TestCase):
    def setUp(self):
        import tkinter as tk
        from gamepad import GamepadState
        from panels import ImpedancePanel, ImpedanceStreamer

        self.GamepadState = GamepadState
        self.root = tk.Tk()
        self.addCleanup(self.root.destroy)
        self.serial = Mock(is_connected=True)
        self.serial.read_property.return_value = 5000
        self.worker = Mock()
        self.ctx = SimpleNamespace(serial=self.serial, worker=self.worker, device_address=lambda: 1, log=Mock())
        self.pad = FakeGamepad()
        self.streamer = ImpedanceStreamer(self.serial, threaded=False)
        self.panel = ImpedancePanel(self.root, self.ctx, gamepad=self.pad, streamer=self.streamer)

    def _run_last_job(self):
        job, done, _failed = self.worker.submit.call_args.args
        done(job())

    def _start(self):
        self.pad.state = self.GamepadState(buttons=frozenset({"A"}))
        self.panel.tick(1.0)
        self._run_last_job()
        self.pad.state = None

    def test_gamepad_start_stream_and_stop(self):
        self._start()
        self.assertTrue(self.panel.streaming)
        self.assertTrue(self.streamer.running)
        self.assertEqual(self.panel.home, 5000)
        self.serial.write_property.assert_any_call(1, p.Prop.DEV_CONTROL_MODE, int(p.ControllerType.IMPEDANCE))
        self.serial.set_armed.assert_called_once_with(1, True)

        self.pad.state = self.GamepadState(lx=1.0, ly=0.5)
        self.panel.tick(1.1)
        self.streamer.cycle()
        expected_target, expected_torque = (
            5000 + round(0.5 * 16384 * 16 / (2 * 3.141592653589793)), 250)
        self.serial.send_command.assert_any_call(1, p.Cmd.MOTION_POS_COMMAND, expected_target)
        self.serial.send_command.assert_any_call(1, p.Cmd.MOTION_TORQUE_COMMAND, expected_torque)

        self.pad.state = self.GamepadState(buttons=frozenset({"B"}))
        self.panel.tick(1.2)
        self._run_last_job()
        self.assertFalse(self.panel.streaming)
        self.assertFalse(self.streamer.running)
        self.serial.set_armed.assert_called_with(1, False)

    def test_streamer_stops_sending_when_ui_setpoint_goes_stale(self):
        self._start()
        self.streamer.cycle()
        self.assertEqual(self.serial.send_command.call_count, 2)
        with patch("panels.time.monotonic", return_value=time.monotonic() + 1.0):
            self.streamer.cycle()
        self.assertEqual(self.serial.send_command.call_count, 2)

    def test_watchdog_disarm_read_back_stops_streaming(self):
        self._start()
        self.serial.read_property.return_value = 3  # IMPEDANCE_STATUS = watchdog disarmed
        self.streamer.cycle()
        self.panel.tick(1.1)
        self.assertFalse(self.panel.streaming)
        self.assertFalse(self.streamer.running)

    def test_right_stick_ramps_stiffness_and_marks_gains_for_upload(self):
        self.panel.vars["kp"].set(5.0)
        self.pad.state = self.GamepadState(ry=1.0)
        self.panel.tick(1.0)
        self._run_last_job()
        self.panel.tick(1.3)  # dt is clamped to 0.1 s
        self.assertAlmostEqual(self.panel._value("kp"), 5.0 + 50.0 * 0.1 / 2.0)
        self._run_last_job()
        self.serial.write_property.assert_called_with(1, p.Prop.IMPEDANCE_WATCHDOG_MS, 200)
        self.serial.write_property.assert_any_call(1, p.Prop.IMPEDANCE_KP, 7500)


if __name__ == "__main__":
    unittest.main()
