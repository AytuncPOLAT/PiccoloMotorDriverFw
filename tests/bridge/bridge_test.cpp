#include "UsbCanBridge.hpp"
#include <cstdlib>
#include <cstdio>

namespace
{
	void Check(bool condition, const char* message)
	{
		if (!condition) { std::fprintf(stderr, "%s\n", message); std::exit(1); }
	}

	std::vector<uint8_t> Packet(uint8_t kind, uint16_t sequence, std::vector<uint8_t> data = {})
	{
		std::vector<uint8_t> frame = {0xC9, 0x5B, 2, kind, uint8_t(sequence), uint8_t(sequence >> 8),
			uint8_t(data.size()), 0};
		frame.insert(frame.end(), data.begin(), data.end());
		Common::Crc16 crc;
		const uint16_t checksum = crc.Calculate(0, frame.data(), frame.size());
		frame.push_back(checksum); frame.push_back(checksum >> 8U);
		return frame;
	}

	void Request(UsbCanBridge& bridge, uint8_t kind, uint16_t sequence, std::vector<uint8_t> data = {})
	{
		HardwareLayer::UsbVirtualCom::latest->Inject(Packet(kind, sequence, data));
		bridge.Poll();
	}

	void Open(UsbCanBridge& bridge)
	{
		testTick = 0; testTxFree = 32;
		bridge.Init();
		Request(bridge, 0x10, 1, {0x40, 0x42, 0x0F, 0, 0x80, 0x84, 0x1E, 0, 1});
		Request(bridge, 0x12, 2);
	}

	void TestFramingAndDiscovery()
	{
		UsbCanBridge bridge;
		bridge.Init();
		auto& usb = *HardwareLayer::UsbVirtualCom::latest;
		auto frame = Packet(0, 0x1234);
		auto corrupt = frame; corrupt.back() ^= 0xFF;
		usb.Inject(corrupt);
		usb.Inject({frame.begin(), frame.begin() + 3});
		bridge.Poll();
		Check(usb.output.empty(), "Fragmented request must wait for its complete CRC");
		usb.Inject({frame.begin() + 3, frame.end()});
		bridge.Poll();
		Check(usb.output.size() == 1 && usb.output[0][4] == 0x34 && usb.output[0][5] == 0x12 &&
			usb.output[0][8] == 2 && usb.output[0][10] == 64,
			"Parser must recover after corruption and return versioned FD capabilities");
		std::vector<uint8_t> discovery(16);
		discovery[0] = 0xC9; discovery[1] = 0x5A; discovery[4] = 7;
		Common::Crc16 crc;
		uint16_t checksum = crc.Calculate(0, discovery.data(), 14);
		discovery[14] = checksum; discovery[15] = checksum >> 8;
		usb.Inject(discovery); bridge.Poll();
		Check(usb.output.back()[6] == 2 && usb.output.back()[4] == 7, "Old probe must announce version 2");
		usb.Inject({0xC9, 0x5B, 2, 0, 1, 0, 255, 255});
		Request(bridge, 0x76, 8);
		Check(usb.output.back()[3] == 0x7F && usb.output.back()[8] == 2,
			"Invalid lengths must resynchronize; unknown operations must explicitly fail");
		Request(bridge, 0, 9);
		Check(usb.output.back()[8] == 2 && usb.output.back()[9] == 0, "Invalid requests must not latch hardware faults");
	}

	void TestRawRouting()
	{
		UsbCanBridge bridge;
		Open(bridge);
		auto& usb = *HardwareLayer::UsbVirtualCom::latest;
		auto& can = *HardwareLayer::FdCanDriver::latest;
		Check(can.nominalRate == 1000000 && can.dataRate == 2000000 && can.configMode == 1,
			"USB configuration must pass bitrates and CAN FD selection through");
		std::vector<uint8_t> payload = {0xEF, 0xCD, 0xAB, 0x01, 13, 64};
		for (unsigned i = 0; i < 64; ++i) payload.push_back(i);
		testTxFree = 31;
		Request(bridge, 0x20, 7, payload);
		Request(bridge, 0x20, 8, {0x23, 1, 0, 0, 0, 0});
		Check(can.sent.size() == 1 && can.sent[0].id == 0x1ABCDEF && can.sent[0].flags == 13 &&
			can.sent[0].length == 64 && can.sent[0].data[63] == 63,
			"Extended 64-byte FD BRS payloads must be forwarded unchanged, with no motor semantics");
		can.Inject(0x1ABCDEF, payload.data() + 6, 64, 29);
		bridge.Poll();
		Check(usb.output.back()[3] == 0x21 && usb.output.back()[4] == 0 &&
			usb.output.back()[12] == 29 && usb.output.back().size() == 80 && usb.output.back()[77] == 63,
			"Unsolicited RX must preserve flags including ESI and never complete a TX");
		testTxFree = 32;
		bridge.Poll();
		Check(can.sent.size() == 2 && usb.output.back()[3] == 0x22 && usb.output.back()[4] == 7,
			"TX completion must echo the sequence and release the next queued request");
		bridge.Poll();
		Check(usb.output.back()[3] == 0x22 && usb.output.back()[4] == 8,
			"A zero-length frame requires no application reply");
		testTick = 1000; bridge.Poll();
		Request(bridge, 0x14, 9);
		Check(usb.output.back()[9] == 0 && can.opened, "Missing motor replies must not fault the raw bridge");
		Request(bridge, 0x13, 10);
		Request(bridge, 0x10, 10, {0x40, 0x42, 0x0F, 0, 0x80, 0x84, 0x1E, 0, 1});
		Request(bridge, 0x11, 11, {3, 3, 0x56, 4, 0, 0, 0xFF, 7, 0, 0});
		Check(can.filterCalls == 1, "Closed-channel filter requests must reach the driver");
		Request(bridge, 0x20, 12, {0, 0, 0, 0, 0, 0});
		Check(usb.output.back()[3] == 0x7F && usb.output.back()[8] == 4, "Closed channel must reject TX");
		Request(bridge, 0x12, 13);
		Request(bridge, 0x20, 14, {0x23, 1, 0, 0, 2, 8});
		Check(can.sent.back().flags == 2 && can.sent.back().length == 8, "RTR must carry a requested DLC without data");
		bridge.Poll();
		can.Inject(0x123, nullptr, 8, 2); bridge.Poll();
		Check(usb.output.back()[6] == 6 && usb.output.back()[13] == 8, "RTR receive must not expose stale payload bytes");
	}

	void TestFaults()
	{
		UsbCanBridge bridge;
		Open(bridge);
		auto& usb = *HardwareLayer::UsbVirtualCom::latest;
		auto& can = *HardwareLayer::FdCanDriver::latest;
		testTxFree = 31;
		Request(bridge, 0x20, 21, {1, 0, 0, 0, 0, 1, 42});
		testTick = 100;
		bridge.Poll();
		Check(!can.opened && usb.output.back()[3] == 0x7F && usb.output.back()[4] == 21 &&
			usb.output.back()[8] == 9, "Stalled TX must abort/close CAN and report a correlated fault");
		Request(bridge, 0x20, 22, {1, 0, 0, 0, 0, 0});
		Check(can.sent.size() == 1 && usb.output.back()[8] == 9, "Fault must prevent stale/new transmissions");
		Request(bridge, 0x14, 23);
		Check(usb.output.back()[9] == 9, "Fault must remain queryable");
		Request(bridge, 0x13, 24);
		Check(usb.output.back()[3] == 0x13, "Closing a faulted channel must remain safe and idempotent");
		Request(bridge, 0, 25);
		Check(usb.output.back()[9] == 9, "Close must not clear a latched transport fault");
		usb.SetConnected(false);
		bridge.Poll();
		usb.SetConnected(true);
		Request(bridge, 0, 26);
		Check(usb.output.back()[9] == 0 && !can.opened, "Reconnect must clear the fault but leave CAN closed");
		Request(bridge, 0x10, 27, {0x40, 0x42, 0x0F, 0, 0x80, 0x84, 0x1E, 0, 1});
		Request(bridge, 0x12, 28);
		can.error = Common::ErrorType::CAN_BUS_OFF;
		bridge.Poll();
		Check(!can.opened && usb.output.back()[8] == 12, "A persistent CAN fault must be reported again");
	}

	void TestReconnectDiscardsOldTraffic()
	{
		UsbCanBridge bridge;
		Open(bridge);
		auto& usb = *HardwareLayer::UsbVirtualCom::latest;
		auto& can = *HardwareLayer::FdCanDriver::latest;
		testTxFree = 31;
		Request(bridge, 0x20, 31, {1, 0, 0, 0, 0, 1, 42});
		usb.Inject(Packet(0x20, 32, {2, 0, 0, 0, 0, 1, 43}));
		uint8_t data[] = {99};
		can.Inject(0x456, data, 1);
		can.error = Common::ErrorType::CAN_BUS_OFF;
		usb.SetConnected(false);
		usb.SetConnected(true);
		usb.Inject(Packet(0, 40));
		bridge.Poll();
		Check(can.resetCalls == 1 && !can.opened && can.sent.size() == 1,
			"A fast reconnect must abort pending CAN and drop queued USB/CAN traffic");
		Check(usb.output.back()[3] == 0 && usb.output.back()[4] == 40 && usb.output.back()[9] == 0,
			"Reconnect must preserve new-session bytes and clear stale driver errors");
		bridge.Poll();
		Check(can.sent.size() == 1, "Old transmissions must never resume after reconnect");

		auto partial = Packet(0x10, 41, {0x40, 0x42, 0x0F, 0, 0x80, 0x84, 0x1E, 0, 1});
		usb.Inject({partial.begin(), partial.begin() + 8});
		bridge.Poll();
		usb.SetConnected(false);
		usb.SetConnected(true);
		Request(bridge, 0, 42);
		Check(usb.output.back()[4] == 42 && usb.output.back()[3] == 0,
			"Reconnect must discard an incomplete old USB packet");
	}

	void TestOverflow()
	{
		UsbCanBridge bridge;
		Open(bridge);
		auto& can = *HardwareLayer::FdCanDriver::latest;
		uint8_t data[] = {42};
		for (unsigned i = 0; i < 32; ++i) can.Inject(0x456, data, 1);
		bridge.Poll();
		auto& output = HardwareLayer::UsbVirtualCom::latest->output;
		Check(!can.opened && output.back()[3] == 0x7F && output.back()[8] == 11,
			"RX overflow must report failure and close rather than silently dropping frames");
	}
}

int main()
{
	TestFramingAndDiscovery();
	TestRawRouting();
	TestFaults();
	TestOverflow();
	TestReconnectDiscardsOldTraffic();
	std::puts("Generic USB CAN bridge framing, CAN FD, routing, filters and fault tests passed");
}
