#include "Communication.hpp"
#include <cstring>
#include "SystemData.hpp"
#include "SystemError.hpp"

// Layer-2 (Comm bridge) communication logic.
// Handles packets come from Layer-1 (Phy) and redirect to Layer-3 (App) when needed

using namespace AppLayer;

namespace
{

}

Communication::Communication(Common::IUart& uartRef,
							Common::IUart& rs485Ref,
							HardwareLayer::FdCanDriver &canBusRef,
							Common::SystemData &systemDataRef,
							UserInterface& userInterfaceRef)
: usbCdc(uartRef)
, rs485(rs485Ref)
, canBus(canBusRef)
, systemData(systemDataRef)
, userInterface(userInterfaceRef)
, usbCdcCallback(*this, &Communication::OnUsbCdcReceive)
, rs485Callback(*this, &Communication::OnRs485Receive)
, canCallbackAdapter(*this)
{
	usbCdc.RegisterOnReceiveCallback(&usbCdcCallback);
	rs485.RegisterOnReceiveCallback(&rs485Callback);
	canBus.RegisterCallback(&canCallbackAdapter);
}

void Communication::Init()
{
	/*
	xTaskCreate(this->TaskThread, "commTask", 128 * 4, (void*) this,
			24, NULL);
	*/
}

void Communication::SetSystemError(SystemError& error)
{
	systemError = &error;
}

void Communication::ProcessCanErrors()
{
	const Common::ErrorType error = canBus.TakeError();
	if (error != Common::ErrorType::OK && systemError != nullptr && !systemError->HasError())
	{
		systemError->SetError(error);
	}
}

void Communication::ReportCanReceiveError()
{
	canBus.ReportError(Common::ErrorType::CAN_RECEIVE);
}

void Communication::RespondImpedance(const ImpedanceControlCommunication::Feedback& feedback,
									uint32_t countsPerOutputTurn)
{
	if (systemData.configurationData.deviceAddress > ImpedanceControlCommunication::MAX_NODE_ID)
	{
		canBus.ReportError(Common::ErrorType::CAN_CONFIGURATION);
		return;
	}
	const uint8_t node = static_cast<uint8_t>(systemData.configurationData.deviceAddress);
	ImpedanceControlCommunication::FeedbackFrame frame = {};
	if (!ImpedanceControlCommunication::EncodeFeedback(node, feedback, countsPerOutputTurn, frame))
	{
		canBus.ReportError(Common::ErrorType::CAN_CONFIGURATION);
		return;
	}
	if (canBus.AddMessageToTxQueue(ImpedanceControlCommunication::FEEDBACK_ID_BASE + node,
								  frame.data(), static_cast<uint8_t>(frame.size())))
	{
		userInterface.CanBusTxActivity();
	}
}

void Communication::TaskThread(void *argument)
{
	Communication *objectHandle = static_cast<Communication*>(argument);

	while(1)
	{
		osDelay(100);
	}
}

void Communication::RegisterCallback(Common::ICallback::GenericCallback* callback)
{
	callbackHandle = callback;
}

void Communication::OnUsbCdcReceive(uint8_t *Buf, uint32_t Len)
{
	ProcessStream(usbAssembler, Buf, Len);
}

void Communication::OnRs485Receive(uint8_t *Buf, uint32_t Len)
{
	ProcessStream(rs485Assembler, Buf, Len);
}

void Communication::OnCanReceive(uint8_t* Buf, uint32_t Len)
{
	Common::CommPacket packet = {};
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;
	if (Len != ImpedanceControlCommunication::CommandFrame{}.size())
	{
		canBus.ReportError(Common::ErrorType::CAN_RECEIVE);
		return;
	}
	packet.frame.canFrame.messageID = static_cast<uint8_t>(systemData.configurationData.deviceAddress);
	memcpy(&packet.frame.canFrame.sourceID, Buf, Len);

	if ((canBus.RxHeader.Identifier & 0x700U) == ImpedanceControlCommunication::COMMAND_ID_BASE)
	{
		if (canBus.RxHeader.Identifier !=
			ImpedanceControlCommunication::COMMAND_ID_BASE + systemData.configurationData.deviceAddress)
		{
			canBus.ReportError(Common::ErrorType::CAN_RECEIVE);
			return;
		}
		packet.interface = Common::INTERFACE::CAN_IMPEDANCE;
		if (Common::packetQueue == nullptr ||
			xQueueSendToBackFromISR(Common::packetQueue, &packet, &xHigherPriorityTaskWoken) != pdTRUE)
		{
			canBus.ReportError(Common::ErrorType::CAN_RX_OVERFLOW);
		}
		userInterface.CanBusRxActivity();
		portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
		return;
	}
	packet.interface = Common::INTERFACE::CAN;

	if(packet.frame.canFrame.flags == 0x02) // Redirected packet
	{
		packet.frame.canFrame.messageID = packet.frame.canFrame.sourceID;
		packet.frame.canFrame.registerAddress = packet.frame.canFrame.registerAddress;
		memcpy(&packet.frame.canFrame.data, &packet.frame.canFrame.data[0], 4);
		packet.interface = Common::INTERFACE::USB_CDC; //Change the interface
		TransmitDataFrame(packet);
	}

	else if(packet.frame.canFrame.flags == 0x01) // First CAN request e.g. read req
	{
		if(packet.frame.canFrame.command == Common::CMD_TYPE::PING)
		{
			SendPingResponse(packet);
			userInterface.PingActivity();
		}
		else
		{
			if (Common::packetQueue == nullptr ||
				xQueueSendToBackFromISR(Common::packetQueue, &packet, &xHigherPriorityTaskWoken) != pdTRUE)
			{
				canBus.ReportError(Common::ErrorType::CAN_RX_OVERFLOW);
			}
			userInterface.CommActivity();
		}
	}

	userInterface.CanBusRxActivity();
	portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void Communication::ProcessStream(FrameAssembler& assembler, const uint8_t *Buf, uint32_t Len)
{
	constexpr uint32_t frameSize = sizeof(Common::SerialFrame);
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;

	for (uint32_t i = 0; i < Len; ++i)
	{
		assembler.buffer[assembler.length++] = Buf[i];
		if (assembler.length < frameSize)
		{
			continue;
		}

		Common::CommPacket packet;
		if (LoadAndValidateSerialFrame(packet, assembler.buffer, frameSize))
		{
			assembler.length = 0;
			ProcessFrame(packet.frame, xHigherPriorityTaskWoken);
		}
		else
		{
			// Not aligned to a frame boundary: drop the oldest byte and keep searching.
			memmove(assembler.buffer, assembler.buffer + 1, frameSize - 1);
			assembler.length = frameSize - 1;
		}
	}

	portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void Communication::ProcessFrame(const Common::SerialFrame& frame, BaseType_t& xHigherPriorityTaskWoken)
{
	Common::CommPacket packet;
	packet.interface = Common::INTERFACE::USB_CDC;
	packet.frame = frame;

	if(packet.frame.canFrame.messageID == systemData.configurationData.deviceAddress) // Address match, consume the frame
	{
		if(packet.frame.canFrame.command == Common::CMD_TYPE::PING)
		{
			SendPingResponse(packet);
			userInterface.PingActivity();
		}
		else
		{
			if (Common::packetQueue == nullptr ||
				xQueueSendToBackFromISR(Common::packetQueue, &packet, &xHigherPriorityTaskWoken) != pdTRUE)
			{
				canBus.ReportError(Common::ErrorType::CAN_RX_OVERFLOW);
			}

			userInterface.CommActivity();
		}
	}
	else // Redirect to CANBus
	{
		packet.frame.canFrame.flags = 0x01; //First redirection

		//Stamp own address. Target node is going to use it to find the redirecting node.
		packet.frame.canFrame.sourceID = systemData.configurationData.deviceAddress;

		canBus.AddMessageToTxQueue(packet.frame.canFrame.messageID, (uint8_t*)&packet.frame.canFrame.sourceID);

		userInterface.CommActivity();
	}
}

bool Communication::LoadAndValidateSerialFrame(Common::CommPacket &packet, const uint8_t *Buf, uint32_t Len)
{
	Common::Crc16 crc;

	if(Len == sizeof(Common::SerialFrame)) // Serial packet
	{
		memcpy((void*)&packet.frame, (void*)Buf, sizeof(Common::SerialFrame));
		auto localChecksum = crc.Calculate(0, reinterpret_cast<uint8_t*>(&packet.frame), sizeof (packet.frame) - 2);

		if(packet.frame.checksum == localChecksum) // Valid frame
		{
			return true;
		}
	}

	return false;
}

void Communication::TransmitDataFrame(Common::CommPacket packet)
{
    Common::Crc16 crc;

    if(packet.interface == Common::INTERFACE::USB_CDC)
    {
    	packet.frame.checksum = crc.Calculate(0, reinterpret_cast<uint8_t*>(&packet.frame), sizeof (packet.frame) - 2);

		usbCdc.Transmit((uint8_t*)&packet.frame, sizeof(packet.frame));
    }
}

void Communication::SendPingResponse(Common::CommPacket packet)
{
	if(packet.interface == Common::INTERFACE::CAN)
	{
		packet.frame.canFrame.flags = 0x02; // Mark return path;
		packet.frame.canFrame.command = Common::CMD_TYPE::PING_RESPONSE;
		packet.frame.canFrame.registerAddress = 0;
		packet.frame.canFrame.messageID = packet.frame.canFrame.sourceID; //Swap the source address with target address (msgID)
		packet.frame.canFrame.sourceID = systemData.configurationData.deviceAddress;

		if (canBus.AddMessageToTxQueue(packet.frame.canFrame.messageID, &packet.frame.canFrame.sourceID))
		{
			userInterface.CanBusTxActivity();
		}
		return;
	}

	else if(packet.interface == Common::INTERFACE::USB_CDC)
	{
		packet.frame.canFrame.command = Common::CMD_TYPE::PING_RESPONSE;
		packet.frame.canFrame.messageID = systemData.configurationData.deviceAddress;
		packet.frame.canFrame.registerAddress = 0;
		packet.frame.canFrame.data[0] = 0;
		packet.frame.canFrame.data[1] = 0;
		packet.frame.canFrame.data[2] = 0;
		packet.frame.canFrame.data[3] = 0;
		TransmitDataFrame(packet);
	}
}

void Communication::Respond(Common::CommPacket packet)
{
	if(packet.interface == Common::INTERFACE::CAN)
	{
		packet.frame.canFrame.flags = 0x02; // Mark return path;
		packet.frame.canFrame.messageID = packet.frame.canFrame.sourceID; //Swap the source address with target address (msgID)
		packet.frame.canFrame.sourceID = systemData.configurationData.deviceAddress;
		if (canBus.AddMessageToTxQueue(packet.frame.canFrame.messageID, &packet.frame.canFrame.sourceID))
		{
			userInterface.CanBusTxActivity();
		}
	}

	else
		TransmitDataFrame(packet);
}

void Communication::RespondCoggingMapChunk(const Common::CommPacket& request,
											uint32_t firstIndex,
											const int32_t* correctionSamples,
											uint16_t sampleCount)
{
	if (request.interface != Common::INTERFACE::USB_CDC ||
		firstIndex >= Common::COGGING_MAP_SIZE ||
		sampleCount > Common::COGGING_MAP_CHUNK_SAMPLES)
	{
		return;
	}

	coggingMapChunkTx = {};
	coggingMapChunkTx.marker = Common::COGGING_MAP_CHUNK_MARKER;
	coggingMapChunkTx.messageID = request.frame.canFrame.messageID;
	coggingMapChunkTx.registerAddress = static_cast<uint8_t>(Common::PROPERTY::COGGING_MAP_CHUNK);
	coggingMapChunkTx.command = static_cast<uint8_t>(Common::CMD_TYPE::READ_FROM_DEVICE);
	coggingMapChunkTx.firstIndex = static_cast<uint16_t>(firstIndex);
	coggingMapChunkTx.sampleCount = sampleCount;
	if (correctionSamples != nullptr && sampleCount > 0)
	{
		std::memcpy(coggingMapChunkTx.samples, correctionSamples, sampleCount * sizeof(int32_t));
	}

	Common::Crc16 crc;
	coggingMapChunkTx.checksum = crc.Calculate(0, reinterpret_cast<uint8_t*>(&coggingMapChunkTx),
																		sizeof(coggingMapChunkTx) - sizeof(coggingMapChunkTx.checksum));
	usbCdc.Transmit(reinterpret_cast<uint8_t*>(&coggingMapChunkTx), sizeof(coggingMapChunkTx));
}
