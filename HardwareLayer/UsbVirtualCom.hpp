#ifndef USB_VIRTUAL_COM_HPP
#define USB_VIRTUAL_COM_HPP

#include "IUart.hpp"

extern "C"
{
#include "main.h"
#include "cmsis_os.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
}

namespace HardwareLayer
{
	class UsbVirtualCom
	: public Common::IUart
	{
	public:
		UsbVirtualCom();
		void Init();
		uint8_t Transmit(uint8_t *data, uint32_t size) override;
		uint8_t Receive(uint8_t *data, uint32_t size) override;
		void RegisterOnReceiveCallback(Callback* callBack) override;
		void* GetInstance() override;
		void EnableConnectionEvents() { connectionEvents = true; }
		void ConnectionChanged(bool connected);
		bool AcceptsInput() const { return !connectionEvents || hostConnected; }

		IUart::Callback* callbackHandle;
	private:
		bool connectionEvents = false;
		bool hostConnected = false;
	};
}
#endif // USB_VIRTUAL_COM_HPP
