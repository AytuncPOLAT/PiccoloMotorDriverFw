import json
import os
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
        for offset in range(0, len(data), p.SERIAL_FRAME_SIZE):
            self._handle(p.parse_frame(bytes(data[offset:offset + p.SERIAL_FRAME_SIZE])))
        return len(data)

    def _handle(self, frame):
        if frame is None or frame.message_id != self.address or self.silent:
            return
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
        elif frame.command == p.Cmd.MOTION_POS_COMMAND:
            self.position_target = frame.value
        elif frame.command == p.Cmd.IMPEDANCE_COMMAND:
            self.registers[p.Prop.MOTION_TORQUE] = frame.value
            for prop in p.IMPEDANCE_STATE_PROPS:
                self.rx += p.build_value_frame(self.address, p.Cmd.IMPEDANCE_COMMAND, prop, self.registers[prop])



class FakeRawBridgePort(FakeDevicePort):
    """Raw bridge simulator; all motor-specific translation is deliberately on the host."""

    def __init__(self, address=2):
        super().__init__(address)
        self.can_sent = []
        self.channel_open = True  # Simulate reconnecting to a bridge left running by another host.
        self.raw_writes = []

    def inject_can(self, identifier, data=b"", flags=0, length=None):
        self.rx += p.build_raw_packet(0x21, 0, p.build_can_payload(identifier, data, flags, length))

    def write(self, data):
        self.written.append(bytes(data))
        discovery = p.find_bridge_frame(data, lambda f: f.kind == 0)
        if discovery is not None:
            self.rx += p.build_bridge_frame(0, discovery.node, discovery.sequence, b"\x02\x00\x40\x08\x1f")
            return len(data)
        packets = p.pop_raw_packets(bytearray(data))
        for request in packets:
            self.raw_writes.append(request)
            if request.kind == 0:
                self.rx += p.build_raw_packet(0, request.sequence, bytes.fromhex("020040081f005000") +
                                              struct.pack("<II", 1000000, 10000000))
            elif request.kind == 0x10 and self.channel_open:
                self.rx += p.build_raw_packet(p.BRIDGE_ERROR, request.sequence, b"\x04")
            elif request.kind == 0x20:
                frame = p.decode_can_payload(request.data)
                self.can_sent.append(frame)
                if frame.identifier == 0x100 + self.address:
                    self.inject_can(0x200 + self.address, bytes.fromhex("024000555aaa"))
                elif frame.identifier == self.address and frame.flags == 0 and frame.length == 8:
                    self.assert_source = frame.data[0]
                    self.assert_flags = frame.data[3]
                    saved_rx = self.rx
                    self.rx = bytearray()
                    self._handle(p.SerialFrame(self.address, frame.data[1], frame.data[2], frame.data[4:]))
                    replies = self.rx
                    self.rx = saved_rx
                    for offset in range(0, len(replies), p.SERIAL_FRAME_SIZE):
                        reply = p.parse_frame(bytes(replies[offset:offset + p.SERIAL_FRAME_SIZE]))
                        payload = bytes([self.address, reply.register_address, reply.command, 2]) + reply.data
                        self.inject_can(p.BRIDGE_NODE_ID, payload)
                self.rx += p.build_raw_packet(0x22, request.sequence)
            else:
                if request.kind == 0x12:
                    self.channel_open = True
                elif request.kind == 0x13:
                    self.channel_open = False
                self.rx += p.build_raw_packet(request.kind, request.sequence)
        return len(data)


class ProtocolTests(unittest.TestCase):
    def test_raw_packet_stream_recovers_corruption_and_preserves_partial_fd(self):
        payload = p.build_can_payload(0x1ABCDEF, bytes(range(64)), 13)
        frame = p.build_raw_packet(0x21, 0, payload)
        bad = frame[:-1] + bytes([frame[-1] ^ 0xFF])
        buffer = bytearray(b"noise\xc9\x5b\x02\x00\x00\x00\xff\xff" + bad + frame[:20])
        self.assertEqual(p.pop_raw_packets(buffer), [])
        self.assertEqual(buffer, frame[:20])
        buffer += frame[20:] + p.build_raw_packet(0x22, 42)
        packets = p.pop_raw_packets(buffer)
        self.assertEqual([packet.kind for packet in packets], [0x21, 0x22])
        decoded = p.decode_can_payload(packets[0].data)
        self.assertEqual((decoded.identifier, decoded.flags, decoded.length, decoded.data),
                         (0x1ABCDEF, 13, 64, bytes(range(64))))
        self.assertEqual(buffer, b"")

    def test_raw_can_validates_lengths_ids_and_remote_frames(self):
        remote = p.decode_can_payload(p.build_can_payload(0x7FF, flags=2, length=8))
        self.assertEqual((remote.length, remote.data), (8, b""))
        for identifier, data, flags, length in ((0x800, b"", 0, None), (0x20000000, b"", 1, None),
                                               (1, bytes(9), 4, None), (1, b"", 8, None),
                                               (1, b"", 6, 8), (1, bytes(12), 0, None),
                                               (1, b"x", 2, 1)):
            with self.subTest(identifier=identifier, flags=flags, length=length), self.assertRaises(ValueError):
                p.build_can_payload(identifier, data, flags, length)

    def test_compact_layout_matches_firmware_vector_and_centered_position(self):
        data = p.build_compact_command(-65536, -15.0, 333.333, 1.666667, 6.0, 16.0)
        self.assertEqual(data, bytes.fromhex("4000555aaa555aaa"))
        feedback = p.decode_compact_feedback(bytes.fromhex("024000555aaa"), 2, 16.0)
        self.assertEqual(feedback, {p.Prop.MULTI_TURN_ENCODER: -65536,
                                   p.Prop.IMPEDANCE_JOINT_VELOCITY: -15000,
                                   p.Prop.IMPEDANCE_JOINT_TORQUE: 6000})
        for raw in range(65536):
            counts = (raw - 32768) * 4
            data = p.build_compact_command(counts, 0, 0, 0, 0, 16)
            self.assertEqual(int.from_bytes(data[:2], "big"), raw)

    def test_compact_invalid_ranges_are_rejected_without_wrapping(self):
        for target, kp, kd, gear in ((131072, 1, 1, 16), (-131073, 1, 1, 16),
                                     (0, 501, 1, 16), (0, 1, 6, 16), (0, 1, 1, 0),
                                     (0, float("nan"), 1, 16)):
            with self.subTest(target=target, kp=kp, kd=kd, gear=gear), self.assertRaises(ValueError):
                p.build_compact_command(target, 0, kp, kd, 0, gear)

    def test_bridge_framing_rejects_bad_crc_and_ignores_stale_sequence(self):
        good = p.build_bridge_frame(2, 2, 7, bytes.fromhex("028000800800"))
        bad = good[:-1] + bytes([good[-1] ^ 0xFF])
        stale = p.build_bridge_frame(2, 2, 6)
        frame = p.find_bridge_frame(b"noise" + bad + stale + good, lambda f: f.sequence == 7)
        self.assertEqual((frame.kind, frame.node, frame.data[:6]), (2, 2, bytes.fromhex("028000800800")))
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


@unittest.skipUnless(os.environ.get("PICCOLO_BRIDGE_TEST_PORT"), "Opt-in isolated bridge hardware test")
class RawBridgeHardwareTests(unittest.TestCase):
    def test_internal_loopback_formats_and_filters(self):
        manager = SerialManager()
        manager.connect(os.environ["PICCOLO_BRIDGE_TEST_PORT"], 115200)
        self.addCleanup(manager.disconnect)
        manager.use_raw_can()
        self.addCleanup(manager.close_can)

        def exchange(identifier, data, flags, length=None):
            manager.send_can(identifier, data, flags=flags, length=length)
            frame = manager.receive_can(timeout_s=0.2)
            self.assertEqual((frame.identifier, frame.flags & 15, frame.length, frame.data),
                             (identifier, flags, len(data) if length is None else length, data))

        for fd, data_rate in ((False, 2000000), (True, 2000000), (True, 5000000)):
            manager.configure_can(1000000, data_rate, fd=fd, loopback=True)
            manager.open_can()
            self.assertEqual(manager.can_status()[:4], bytes([2, 0, 1, 5 if fd else 4]))
            for extended, identifier in ((0, 0x321), (1, 0x1ABCDEF)):
                for length in p.CAN_LENGTHS if fd else range(9):
                    with self.subTest(fd=fd, rate=data_rate, extended=extended, length=length):
                        exchange(identifier, bytes(range(length)), extended | (12 if fd else 0))
                if not fd:
                    for length in (0, 8):
                        exchange(identifier, b"", extended | 2, length)
            manager.close_can()

        for extended, identifier, mask in ((False, 0x321, 0x7FF), (True, 0x1ABCDE0, 0x1FFFFFF0)):
            manager.configure_can(1000000, 2000000, fd=True, loopback=True)
            manager.set_can_filter(0, 0, 0, extended=not extended, enabled=False)
            manager.set_can_filter(0, identifier, mask, extended=extended)
            manager.open_can()
            manager.send_can(identifier ^ 0x100, b"filtered", flags=int(extended))
            with self.assertRaisesRegex(SerialError, "CAN response timeout"):
                manager.receive_can(timeout_s=0.03)
            exchange(identifier | (15 if extended else 0), b"accepted", int(extended))
            self.assertEqual(manager.can_status()[1], 0, "A filtered/missing reply must not fault the bridge")
            manager.close_can()


class SerialManagerTests(unittest.TestCase):
    def make_raw(self):
        device = FakeRawBridgePort()
        manager = SerialManager(port_factory=lambda _port, _baud: device)
        manager.connect("FAKE", 115200, detect_bridge=True)
        return manager, device

    def test_raw_bridge_reconnect_and_legacy_motor_operations(self):
        manager, device = self.make_raw()
        self.assertEqual([packet.kind for packet in device.raw_writes[:3]], [0, 0x13, 0x10])
        self.assertEqual(len([packet for packet in device.raw_writes if packet.kind == 0x11]), 3)
        manager.write_property(2, p.Prop.IMPEDANCE_KP, 123)
        self.assertEqual(manager.read_property(2, p.Prop.IMPEDANCE_KP), 123)
        self.assertEqual((device.assert_source, device.assert_flags), (254, 1))
        manager.set_armed(2, True)
        self.assertTrue(manager.read_driver_status(2).is_armed)
        manager.disarm(2)
        self.assertFalse(manager.read_driver_status(2).is_armed)
        manager.impedance_update(2, -100, 200)
        self.assertEqual(device.position_target, -100)
        self.assertEqual(device.registers[p.Prop.MOTION_TORQUE], 200)
        with self.assertRaisesRegex(SerialError, "direct motor USB"):
            manager.read_cogging_chunk(2, 0)

    def test_generic_raw_mode_does_not_open_a_motor_channel(self):
        device = FakeRawBridgePort()
        manager = SerialManager(port_factory=lambda _port, _baud: device)
        manager.connect("FAKE", 115200)
        manager.use_raw_can()
        self.assertEqual([packet.kind for packet in device.raw_writes], [0, 0x13])
        self.assertFalse(device.channel_open)
        manager.configure_can(500000, 5000000, fd=True, loopback=True)
        manager.open_can()
        config = next(packet for packet in device.raw_writes if packet.kind == 0x10)
        self.assertEqual(struct.unpack("<IIB", config.data), (500000, 5000000, 5))

    def test_raw_bridge_compact_feedback_and_actual_status(self):
        manager, device = self.make_raw()
        device.registers[p.Prop.IMPEDANCE_STATUS] = 2
        values = manager.compact_impedance_update(2, -65536, 6000, 10, 0.1, 16)
        self.assertEqual(values[p.Prop.MULTI_TURN_ENCODER], -65536)
        self.assertEqual(values[p.Prop.IMPEDANCE_STATUS], 2)
        self.assertEqual(device.can_sent[0].identifier, 0x102)
        before = len(device.can_sent)
        manager.compact_impedance_update(2, 0, 0, 10, 0.1, 16)
        self.assertEqual(len(device.can_sent), before + 1)

    def test_raw_bridge_unsolicited_frames_survive_text_poll_and_other_transactions(self):
        manager, device = self.make_raw()
        device.inject_can(0x1ABCDEF, bytes(range(64)), flags=13)
        self.assertEqual(manager.poll_lines(), [])
        manager.read_property(2, p.Prop.DEV_ADDRESS)
        result = manager.receive_can(timeout_s=0.01)
        self.assertEqual((result.identifier, result.data), (0x1ABCDEF, bytes(range(64))))
        manager.close_can()
        manager.configure_can(500000, 5000000, fd=True)
        manager.open_can()
        manager.send_can(0x1FFFFFFF, bytes(range(64)), flags=13)
        self.assertEqual(device.can_sent[-1].data, bytes(range(64)))
        manager.send_can(0x123, flags=2, length=8)
        self.assertEqual((device.can_sent[-1].flags, device.can_sent[-1].length), (2, 8))

    def test_raw_bridge_faults_and_queue_overflow_are_explicit(self):
        manager, device = self.make_raw()
        device.rx += p.build_raw_packet(p.BRIDGE_ERROR, 0, b"\x0c")
        with self.assertRaisesRegex(SerialError, "bus-off"):
            manager.receive_can(timeout_s=0.01)
        for _ in range(257):
            device.inject_can(0x123, b"x")
        with self.assertRaisesRegex(SerialError, "queue overflow"):
            manager.receive_can(timeout_s=0.01)

    def test_compact_bridge_probe_exchange_and_real_status(self):
        manager, device = self.make(address=2)
        original_write = device.write

        def write(data):
            request = p.find_bridge_frame(data, lambda _f: True)
            if request is None:
                return original_write(data)
            device.written.append(bytes(data))
            payload = b"\x01" if request.kind == 0 else bytes.fromhex("024000555aaa")
            device.rx += p.build_bridge_frame(0 if request.kind == 0 else 2, request.node,
                                              request.sequence, payload)
            return len(data)

        device.write = write
        device.registers[p.Prop.IMPEDANCE_STATUS] = 2
        result = manager.compact_impedance_update(2, -65536, 6000, 15, 0.4, 16)
        self.assertEqual(result[p.Prop.MULTI_TURN_ENCODER], -65536)
        self.assertEqual(result[p.Prop.IMPEDANCE_STATUS], 2)
        self.assertEqual(result[p.Prop.IMPEDANCE_JOINT_TORQUE], 6000)
        self.assertEqual([p.find_bridge_frame(raw, lambda _f: True).kind for raw in device.written[:2]], [0, 1])
        self.assertEqual(p.parse_frame(device.written[2]).register_address, p.Prop.IMPEDANCE_STATUS)
        before = len(device.written)
        manager.compact_impedance_update(2, 0, 0, 10, 0.1, 16)
        self.assertEqual(len(device.written), before + 1, "Do not repeat capability/status queries every cycle")

    def test_compact_bad_range_does_not_transmit_and_bridge_fault_is_explicit(self):
        manager, device = self.make()
        with self.assertRaisesRegex(SerialError, "180"):
            manager.compact_impedance_update(1, 131072, 0, 10, 0.1, 16)
        self.assertEqual(device.written, [])
        device.rx += p.build_bridge_frame(p.BRIDGE_ERROR, 1, 0, b"\x0c")
        with self.assertRaisesRegex(SerialError, "bus-off"):
            manager.check_compact_bridge()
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

    def test_impedance_update_is_one_write_with_state_reply(self):
        manager, device = self.make(address=2)
        device.registers.update({p.Prop.MULTI_TURN_ENCODER: -70000, p.Prop.IMPEDANCE_JOINT_TORQUE: -1500,
                                 p.Prop.IMPEDANCE_JOINT_VELOCITY: 42, p.Prop.IMPEDANCE_STATUS: 1})
        # A late reply to an earlier read must not be mistaken for impedance state.
        device.rx += p.build_value_frame(2, p.Cmd.READ_FROM_DEVICE, p.Prop.IMPEDANCE_STATUS, 3)
        state = manager.impedance_update(2, 123456, -250)
        self.assertEqual(len(device.written), 1)
        self.assertEqual((device.position_target, device.registers[p.Prop.MOTION_TORQUE]), (123456, -250))
        self.assertEqual(state, {p.Prop.MULTI_TURN_ENCODER: -70000, p.Prop.IMPEDANCE_JOINT_TORQUE: -1500,
                                 p.Prop.IMPEDANCE_JOINT_VELOCITY: 42, p.Prop.IMPEDANCE_STATUS: 1})
        device.silent = True
        with self.assertRaisesRegex(SerialError, "Impedance update timeout"):
            manager.impedance_update(2, 0, 0, timeout_s=0.05)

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
        self.assertIn("Motor Temp: 25 \u00b0C", self.panel.values_label.cget("text"))

    def test_unavailable_motor_temperature_is_not_displayed_as_a_number(self):
        self.panel.set_driver_status(p.DriverStatus(24.12, -1.23, p.MOTOR_TEMPERATURE_UNAVAILABLE, 0, False))
        self.panel.refresh()
        self.assertIn("Motor Temp: -- \u00b0C", self.panel.values_label.cget("text"))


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
    def test_telemetry_requests_pause_while_impedance_streams(self):
        from piccolo_gui import PiccoloApp

        impedance = SimpleNamespace(tick=Mock(), streaming=True)
        app = SimpleNamespace(
            worker=Mock(), _drain_logs=Mock(), torque_calibration=Mock(),
            jog=SimpleNamespace(impedance=impedance), serial=SimpleNamespace(is_connected=True),
            _was_connected=True, device_address=lambda: 2, _status_address=2,
            _poll_busy=True, _last_line_poll=0.0, _poll_driver_status=Mock(), _auto_refresh=Mock(),
            telemetry_panel=SimpleNamespace(auto_refresh=True, refresh=Mock()),
            _last_ui_refresh=float("inf"))
        PiccoloApp._tick_once(app)
        app._poll_driver_status.assert_not_called()
        app._auto_refresh.assert_not_called()
        impedance.streaming = False
        PiccoloApp._tick_once(app)
        app._poll_driver_status.assert_called_once()
        app._auto_refresh.assert_called_once()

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
        self.serial.impedance_update.assert_called_once_with(1, expected_target, expected_torque)

        self.pad.state = self.GamepadState(buttons=frozenset({"B"}))
        self.panel.tick(1.2)
        self._run_last_job()
        self.assertFalse(self.panel.streaming)
        self.assertFalse(self.streamer.running)
        self.serial.set_armed.assert_called_with(1, False)

    def test_compact_mode_probes_before_arming_and_streams_all_gains(self):
        self.panel.compact_var.set(True)
        self._start()
        names = [call[0] for call in self.serial.method_calls]
        self.assertLess(names.index("check_compact_bridge"), names.index("set_armed"))
        self.panel.tick(1.1)
        self.streamer.cycle()
        self.serial.compact_impedance_update.assert_called_once_with(1, 5000, 0, 5.0, 0.1, 16.0)
        self.serial.impedance_update.assert_not_called()
        self.assertEqual(str(self.panel.protocol_toggle["state"]), "disabled")

    def test_compact_out_of_turn_home_is_rejected_before_arming(self):
        self.panel.compact_var.set(True)
        self.serial.read_property.return_value = 131072
        self.panel.start()
        job, _done, _failed = self.worker.submit.call_args.args
        with self.assertRaisesRegex(ValueError, "180"):
            job()
        self.serial.set_armed.assert_not_called()

    def test_streamer_stops_sending_when_ui_setpoint_goes_stale(self):
        self._start()
        self.streamer.cycle()
        self.assertEqual(self.serial.impedance_update.call_count, 1)
        with patch("panels.time.monotonic", return_value=time.monotonic() + 1.0):
            self.streamer.cycle()
        self.assertEqual(self.serial.impedance_update.call_count, 1)

    def test_watchdog_disarm_read_back_stops_streaming(self):
        self._start()
        self.serial.impedance_update.return_value = {
            p.Prop.MULTI_TURN_ENCODER: 5000, p.Prop.IMPEDANCE_JOINT_TORQUE: 0,
            p.Prop.IMPEDANCE_JOINT_VELOCITY: 0, p.Prop.IMPEDANCE_STATUS: 3}  # watchdog disarmed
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
