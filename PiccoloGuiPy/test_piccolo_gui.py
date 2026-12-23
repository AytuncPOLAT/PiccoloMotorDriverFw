import json
import struct
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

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
        self.assertEqual(props[27:30], [p.Prop.INVERSE_TORQUE, p.Prop.INVERSE_ENCODER,
                                        p.Prop.ANTI_COGGING_TORQUE_PERCENTAGE])
        self.assertEqual(props[30:], [p.Prop(v) for v in range(p.Prop.GATE_HS_SOURCE,
                                                               p.Prop.GATE_CONFIG_STATUS + 1)])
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
        self.ctx.serial.arm.assert_called_once_with(1)
        done(None)
        self.assertTrue(self.panel.armed)
        self.assertEqual(control.itemcget(self.panel._arm_text, "text"), "Disarm")

        self.panel._activate_arm(None)
        job, done, _failed = self.ctx.worker.submit.call_args.args
        job()
        self.ctx.serial.disarm.assert_called_once_with(1)
        done(None)
        self.assertFalse(self.panel.armed)

    def test_failed_arm_keeps_control_disarmed(self):
        self.panel._activate_arm(None)
        _job, _done, failed = self.ctx.worker.submit.call_args.args
        failed(SerialError("Write failed"))
        self.assertFalse(self.panel.armed)
        self.assertEqual(self.panel.header_arm.itemcget(self.panel._arm_text, "text"), "Arm")
        self.ctx.log.assert_called_once_with("Arm/Disarm failed: Write failed")


if __name__ == "__main__":
    unittest.main()
