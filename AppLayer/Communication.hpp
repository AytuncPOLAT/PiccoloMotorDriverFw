#ifndef COMMUNICATION_HPP
#define COMMUNICATION_HPP

#include <ICallback.hpp>
#include "IUart.hpp"
#include "Crc16.hpp"
#include "SystemData.hpp"
#include "impedanceControlCommunication.hpp"
#include "UserInterface.hpp"
#include "FdcanDriver.hpp"
#include "cmsis_os2.h"

namespace AppLayer
{
	class SystemError;
	struct __attribute__((packed)) Payload
	{
		uint8_t payload[8];
	};

	struct __attribute__((packed)) DataFrameCanBridge
	{
		Common::CMD_TYPE cmd;
		uint8_t address;
		Payload payload;
		uint16_t checksum;
	};

	struct __attribute__((packed)) RealTimeCommand
	{
		Common::CMD_TYPE cmd;
		uint8_t padding[3];
		uint8_t data[4];
	};

	class Communication
	: public Common::ICallback
	{
	public:

		Communication(Common::IUart& uartRef, Common::IUart& rs485Ref, HardwareLayer::FdCanDriver &canBusRef, Common::SystemData &systemDataRef, UserInterface& userInterfaceRef);

		void OnUsbCdcReceive(uint8_t *Buf, uint32_t Len);
		void OnRs485Receive(uint8_t *Buf, uint32_t Len);

        static void TaskThread(void *argument);

	    void TransmitDataFrame(Common::CommPacket packet);
		void RespondCoggingMapChunk(const Common::CommPacket& request,
								uint32_t firstIndex,
								const int32_t* correctionSamples,
								uint16_t sampleCount);

	    void Init();
		void SetSystemError(SystemError& error);
		void ProcessCanErrors();
		void ReportCanReceiveError();
		void RespondImpedance(const ImpedanceControlCommunication::Feedback& feedback,
							  uint32_t countsPerOutputTurn);
		void Respond(Common::CommPacket packet);
		void SendPingResponse(Common::CommPacket packet);

		void RegisterCallback(GenericCallback* callBack) override;

	private:
		Common::IUart &usbCdc;
		Common::IUart &rs485;

		HardwareLayer::FdCanDriver &canBus;
		SystemError* systemError = nullptr;

		struct CanCallbackAdapter : public Common::ICallback::GenericCallback
		{
			Communication &parent;
			CanCallbackAdapter(Communication &p) : parent(p) {}
			void OnReceive(uint8_t* Buf, uint32_t Len, void* instance) override { parent.OnCanReceive(Buf, Len); }
			void OnCallback(uint8_t arg) override { (void)arg; }
		} canCallbackAdapter;


		bool isDataReceived;

		Common::SystemData& systemData;
		Common::ICallback::GenericCallback* callbackHandle;
		UserInterface& userInterface;
		Common::CoggingMapChunkFrame coggingMapChunkTx = {};

		void OnCanReceive(uint8_t* Buf, uint32_t Len);

		// Reassembles serial frames from a byte stream: the host may merge several frames
		// into one USB packet or split a frame across packets.
		struct FrameAssembler
		{
			uint8_t buffer[sizeof(Common::SerialFrame)];
			uint32_t length = 0;
		};
		FrameAssembler usbAssembler;
		FrameAssembler rs485Assembler;

		Common::UartReceiveAdapter<Communication> usbCdcCallback;
		Common::UartReceiveAdapter<Communication> rs485Callback;

		void ProcessStream(FrameAssembler& assembler, const uint8_t *Buf, uint32_t Len);
		void ProcessFrame(const Common::SerialFrame& frame, BaseType_t& higherPriorityTaskWoken);
		bool LoadAndValidateSerialFrame(Common::CommPacket &packet, const uint8_t *Buf, uint32_t Len);
	};
}
#endif // COMMUNICATION_HPP
