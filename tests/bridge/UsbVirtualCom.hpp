#ifndef BRIDGE_TEST_USB_HPP
#define BRIDGE_TEST_USB_HPP

#include "IUart.hpp"
#include <vector>

namespace HardwareLayer
{
	class UsbVirtualCom
	{
	public:
		inline static UsbVirtualCom* latest = nullptr;
		UsbVirtualCom() { latest = this; }
		void Init() {}
		void EnableConnectionEvents() {}
		void SetConnected(bool connected) { callback->OnConnectionChanged(connected); }
		void RegisterOnReceiveCallback(Common::IUart::Callback* value) { callback = value; }
		uint8_t Transmit(uint8_t* data, uint32_t length)
		{
			output.emplace_back(data, data + length);
			return 0;
		}
		void Inject(std::vector<uint8_t> data) { callback->OnReceiveCallback(data.data(), data.size(), this); }
		std::vector<std::vector<uint8_t>> output;
	private:
		Common::IUart::Callback* callback = nullptr;
	};
}

#endif
