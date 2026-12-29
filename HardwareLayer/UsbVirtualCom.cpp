#include "UsbVirtualCom.hpp"
#include <algorithm>

using namespace HardwareLayer;

UsbVirtualCom* global_usbComPtr;

extern USBD_HandleTypeDef hUsbDeviceHS;

namespace
{
	// CDC_Transmit_HS only accepts one transfer at a time and, without USB DMA, reads the
	// source buffer later from the USB ISR. Callers pass stack buffers, so data is copied here
	// and drained one transfer at a time from the transmit-complete callback.
	constexpr uint32_t TX_RING_SIZE = 2048;
	uint8_t txRing[TX_RING_SIZE];
	uint8_t txChunk[512];
	uint32_t txHead = 0;
	uint32_t txTail = 0;

	// Must be called with interrupts disabled.
	void KickTransmit()
	{
		auto* hcdc = static_cast<USBD_CDC_HandleTypeDef*>(hUsbDeviceHS.pClassData);
		if (hcdc == nullptr || hcdc->TxState != 0U || txHead == txTail)
		{
			return;
		}

		const uint32_t used = (txHead - txTail) % TX_RING_SIZE;
		const uint32_t count = std::min<uint32_t>(used, sizeof(txChunk));
		for (uint32_t i = 0; i < count; ++i)
		{
			txChunk[i] = txRing[(txTail + i) % TX_RING_SIZE];
		}

		if (CDC_Transmit_HS(txChunk, static_cast<uint16_t>(count)) == USBD_OK)
		{
			txTail = (txTail + count) % TX_RING_SIZE;
		}
	}
}

UsbVirtualCom::UsbVirtualCom()
: callbackHandle(nullptr)
{
	global_usbComPtr = this;
}

void* UsbVirtualCom::GetInstance()
{
	return this;
}

void UsbVirtualCom::Init()
{
	MX_USB_DEVICE_Init();
}

uint8_t UsbVirtualCom::Transmit(uint8_t *data, uint32_t size)
{
	const uint32_t primask = __get_PRIMASK();
	__disable_irq();

	const uint32_t freeSpace = TX_RING_SIZE - 1U - ((txHead - txTail) % TX_RING_SIZE);
	const bool fits = size <= freeSpace;
	if (fits)
	{
		for (uint32_t i = 0; i < size; ++i)
		{
			txRing[(txHead + i) % TX_RING_SIZE] = data[i];
		}
		txHead = (txHead + size) % TX_RING_SIZE;
	}
	KickTransmit();

	__set_PRIMASK(primask);
	return fits ? 0U : 1U;
}

uint8_t UsbVirtualCom::Receive(uint8_t *data, uint32_t size)
{

}

void UsbVirtualCom::RegisterOnReceiveCallback(Common::IUart::Callback* callback)
{
	callbackHandle = callback;
}

void UsbVirtualCom::ConnectionChanged(bool connected)
{
	if (hostConnected == connected) return;
	hostConnected = connected;
	if (!connectionEvents) return;
	const uint32_t primask = __get_PRIMASK();
	__disable_irq();
	txHead = txTail = 0;
	if (callbackHandle != nullptr) callbackHandle->OnConnectionChanged(connected);
	__set_PRIMASK(primask);
}

void USB_CDC_ConnectionChanged(uint8_t connected)
{
	if (global_usbComPtr != nullptr) global_usbComPtr->ConnectionChanged(connected != 0U);
}

void USB_CDC_RxHandler(uint8_t *Buf, uint32_t Len)
{
	if(global_usbComPtr->callbackHandle != nullptr && global_usbComPtr->AcceptsInput())
	{
		global_usbComPtr->callbackHandle->OnReceiveCallback(Buf, Len, global_usbComPtr);
	}
}

void USB_CDC_TxCompleteHandler(void)
{
	const uint32_t primask = __get_PRIMASK();
	__disable_irq();
	KickTransmit();
	__set_PRIMASK(primask);
}
