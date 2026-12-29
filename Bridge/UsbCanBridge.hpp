#ifndef USB_CAN_BRIDGE_HPP
#define USB_CAN_BRIDGE_HPP

#include "FdcanDriver.hpp"
#include "UsbVirtualCom.hpp"
#include "Crc16.hpp"
#include <array>

class UsbCanBridge : public Common::ICallback::GenericCallback, public Common::IUart::Callback
{
public:
	void Init();
	void Poll();
	void OnReceive(uint8_t* data, uint32_t length, void*) override;
	void OnReceiveCallback(uint8_t* data, uint32_t length, void*) override;
	void OnConnectionChanged(bool connected) override;
	void OnCallback(uint8_t) override {}

private:
	static constexpr uint32_t TIMEOUT_MS = 100;
	static constexpr uint32_t MAX_PAYLOAD = 80;
	struct CanFrame
	{
		uint32_t id;
		uint8_t flags;
		uint8_t length;
		uint8_t data[64];
	};
	HardwareLayer::FdCanDriver can;
	HardwareLayer::UsbVirtualCom usb;
	Common::Crc16 crc;
	uint8_t input[2048] = {};
	volatile uint32_t inputHead = 0;
	volatile uint32_t inputTail = 0;
	CanFrame received[32] = {};
	volatile uint32_t rxHead = 0;
	volatile uint32_t rxTail = 0;
	volatile bool overflow = false;
	volatile bool sessionChanged = false;
	volatile uint32_t sessionInputStart = 0;
	uint8_t parseBuffer[MAX_PAYLOAD + 10] = {};
	uint32_t parseLength = 0;
	uint32_t lastHeartbeat = 0;
	uint32_t txTime = 0;
	uint32_t rxCount = 0;
	uint32_t txCount = 0;
	uint16_t txSequence = 0;
	bool txPending = false;
	bool configured = false;
	bool opened = false;
	uint8_t mode = 0;
	Common::ErrorType fault = Common::ErrorType::OK;

	void ParseInput();
	void ResetSession();
	void ProcessRequest(uint8_t kind, uint16_t sequence, const uint8_t* data, uint16_t length);
	void Reply(uint8_t kind, uint16_t sequence, const uint8_t* data = nullptr, uint16_t length = 0);
	void Error(uint16_t sequence, uint8_t code);
	void Fail(Common::ErrorType error, uint16_t sequence = 0);
	void BadRequest(uint16_t sequence);
	void Discovery();
};

#endif
