#include "UsbCanBridge.hpp"
#include "BoardConfig/BoardConfig.h"
#include <cstring>

namespace
{
	uint16_t Read16(const uint8_t* data) { return data[0] | (uint16_t(data[1]) << 8U); }
	uint32_t Read32(const uint8_t* data)
	{
		return Read16(data) | (uint32_t(Read16(data + 2)) << 16U);
	}
	void Write32(uint8_t* data, uint32_t value)
	{
		for (unsigned i = 0; i < 4; ++i) data[i] = static_cast<uint8_t>(value >> (8U * i));
	}
}

void UsbCanBridge::Init()
{
	can.RegisterCallback(this);
	usb.RegisterOnReceiveCallback(this);
	usb.EnableConnectionEvents();
	usb.Init();
}

void UsbCanBridge::OnConnectionChanged(bool)
{
	sessionInputStart = inputHead;
	overflow = false;
	sessionChanged = true;
}

void UsbCanBridge::ResetSession()
{
	const uint32_t primask = __get_PRIMASK();
	__disable_irq();
	can.ResetRaw();
	inputTail = sessionInputStart;
	parseLength = 0;
	rxTail = rxHead;
	txPending = false;
	configured = false;
	opened = false;
	mode = 0;
	rxCount = txCount = 0;
	fault = Common::ErrorType::OK;
	sessionChanged = false;
	__set_PRIMASK(primask);
}

void UsbCanBridge::OnReceiveCallback(uint8_t* data, uint32_t length, void*)
{
	const uint32_t tail = sessionChanged ? sessionInputStart : inputTail;
	const uint32_t free = sizeof(input) - 1U - ((inputHead - tail) % sizeof(input));
	if (length > free)
	{
		overflow = true;
		return;
	}
	uint32_t head = inputHead;
	for (uint32_t i = 0; i < length; ++i)
	{
		input[head] = data[i];
		head = (head + 1U) % sizeof(input);
	}
	__DMB();
	inputHead = head;
}

void UsbCanBridge::OnReceive(uint8_t* data, uint32_t length, void*)
{
	if (sessionChanged) return;
	const uint32_t next = (rxHead + 1U) % 32U;
	if (next == rxTail || length > 64U)
	{
		overflow = true;
		return;
	}
	auto& frame = received[rxHead];
	const auto& header = can.RxHeader;
	frame.id = header.Identifier;
	frame.flags = (header.IdType == FDCAN_EXTENDED_ID ? 1U : 0U) |
		(header.RxFrameType == FDCAN_REMOTE_FRAME ? 2U : 0U) |
		(header.FDFormat == FDCAN_FD_CAN ? 4U : 0U) |
		(header.BitRateSwitch == FDCAN_BRS_ON ? 8U : 0U) |
		(header.ErrorStateIndicator == FDCAN_ESI_PASSIVE ? 16U : 0U);
	frame.length = static_cast<uint8_t>(length);
	if (!(frame.flags & 2U)) std::memcpy(frame.data, data, length);
	__DMB();
	rxHead = next;
}

void UsbCanBridge::Reply(uint8_t kind, uint16_t sequence, const uint8_t* data, uint16_t length)
{
	if (sessionChanged) return;
	std::array<uint8_t, MAX_PAYLOAD + 10> frame = {};
	frame[0] = 0xC9; frame[1] = 0x5B; frame[2] = 2; frame[3] = kind;
	frame[4] = static_cast<uint8_t>(sequence); frame[5] = sequence >> 8U;
	frame[6] = static_cast<uint8_t>(length); frame[7] = length >> 8U;
	if (length) std::memcpy(frame.data() + 8, data, length);
	const uint16_t checksum = crc.Calculate(0, frame.data(), length + 8U);
	frame[length + 8U] = static_cast<uint8_t>(checksum);
	frame[length + 9U] = checksum >> 8U;
	if (usb.Transmit(frame.data(), length + 10U) != 0U) fault = Common::ErrorType::CAN_TRANSMIT;
}

void UsbCanBridge::Error(uint16_t sequence, uint8_t code)
{
	Reply(0x7F, sequence, &code, 1);
}

void UsbCanBridge::Fail(Common::ErrorType error, uint16_t sequence)
{
	if (fault == Common::ErrorType::OK)
	{
		fault = error;
		Error(txPending ? txSequence : sequence, static_cast<uint8_t>(error));
	}
	txPending = false;
	if (opened)
	{
		can.StopRaw();
		opened = false;
		configured = false;
	}
}

void UsbCanBridge::BadRequest(uint16_t sequence)
{
	const auto error = can.TakeError();
	if (error == Common::ErrorType::OK) Error(sequence, 3);
	else Fail(error, sequence);
}

void UsbCanBridge::Discovery()
{
	if (sessionChanged) return;
	// Retain the v1 capability probe only, so old hosts get an explicit version mismatch.
	uint8_t frame[16] = {0xC9, 0x5A, 0, parseBuffer[3], parseBuffer[4], parseBuffer[5],
		2, static_cast<uint8_t>(fault), 64, 8, 0x3F};
	const uint16_t checksum = crc.Calculate(0, frame, 14);
	frame[14] = static_cast<uint8_t>(checksum); frame[15] = checksum >> 8U;
	if (usb.Transmit(frame, sizeof(frame)) != 0U) Fail(Common::ErrorType::CAN_TRANSMIT);
}

void UsbCanBridge::Poll()
{
	if (sessionChanged) ResetSession();
	if (overflow)
	{
		overflow = false;
		Fail(Common::ErrorType::CAN_RX_OVERFLOW);
	}
	if (configured)
	{
		const auto error = can.TakeError();
		if (error != Common::ErrorType::OK) Fail(error);
	}
	if (fault != Common::ErrorType::OK && opened)
	{
		can.StopRaw();
		opened = false;
		configured = false;
	}
	while (rxTail != rxHead)
	{
		__DMB();
		const CanFrame frame = received[rxTail];
		__DMB();
		rxTail = (rxTail + 1U) % 32U;
		if (!opened || fault != Common::ErrorType::OK) continue;
		uint8_t payload[70] = {};
		Write32(payload, frame.id);
		payload[4] = frame.flags; payload[5] = frame.length;
		const uint8_t size = (frame.flags & 2U) ? 0U : frame.length;
		std::memcpy(payload + 6, frame.data, size);
		Reply(0x21, 0, payload, 6U + size);
		++rxCount;
	}
	if (txPending && HAL_FDCAN_GetTxFifoFreeLevel(&can.hfdcan) == 32U)
	{
		txPending = false;
		++txCount;
		Reply(0x22, txSequence);
	}
	if (txPending && HAL_GetTick() - txTime >= TIMEOUT_MS) Fail(Common::ErrorType::CAN_TRANSMIT);
	if (!txPending) ParseInput();
	if (HAL_GetTick() - lastHeartbeat >= 500U)
	{
		lastHeartbeat = HAL_GetTick();
		HAL_GPIO_TogglePin(BOARD_STATUS_HEARTBEAT_PORT, BOARD_STATUS_HEARTBEAT_PIN);
	}
	HAL_GPIO_WritePin(BOARD_STATUS_ERROR_PORT, BOARD_STATUS_ERROR_PIN,
		fault == Common::ErrorType::OK ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

void UsbCanBridge::ParseInput()
{
	while (inputTail != inputHead && !txPending && !sessionChanged)
	{
		parseBuffer[parseLength++] = input[inputTail];
		__DMB();
		inputTail = (inputTail + 1U) % sizeof(input);
		while (parseLength >= 2U)
		{
			const bool discovery = parseBuffer[0] == 0xC9 && parseBuffer[1] == 0x5A;
			const bool raw = parseBuffer[0] == 0xC9 && parseBuffer[1] == 0x5B;
			uint32_t size = 0;
			if (discovery) size = 16;
			if (raw)
			{
				if (parseLength < 8U) break;
				size = 10U + Read16(parseBuffer + 6);
			}
			if (size >= 10U && size <= sizeof(parseBuffer))
			{
				if (parseLength < size) break;
				if (crc.Calculate(0, parseBuffer, size - 2U) == Read16(parseBuffer + size - 2U))
				{
					if (discovery)
					{
						if (parseBuffer[2] == 0U) Discovery();
					}
					else if (parseBuffer[2] != 2U) Error(Read16(parseBuffer + 4), 1);
					else ProcessRequest(parseBuffer[3], Read16(parseBuffer + 4), parseBuffer + 8, size - 10U);
					parseLength -= size;
					std::memmove(parseBuffer, parseBuffer + size, parseLength);
					break;
				}
			}
			std::memmove(parseBuffer, parseBuffer + 1, --parseLength);
		}
	}
}

void UsbCanBridge::ProcessRequest(uint8_t kind, uint16_t sequence, const uint8_t* data, uint16_t length)
{
	if (sessionChanged) return;
	if (kind == 0 || kind == 0x14)
	{
		if (length) { Error(sequence, 3); return; }
		uint8_t info[16] = {2, static_cast<uint8_t>(fault), 64, 8, 0x3F, 0, 80, 0};
		if (kind == 0)
		{
			Write32(info + 8, 1000000); Write32(info + 12, 10000000);
		}
		else
		{
			info[2] = opened; info[3] = mode;
			std::memset(info + 4, 0, 4);
			Write32(info + 8, rxCount); Write32(info + 12, txCount);
		}
		Reply(kind, sequence, info, sizeof(info));
		return;
	}
	if (fault != Common::ErrorType::OK && kind != 0x13)
	{ Error(sequence, static_cast<uint8_t>(fault)); return; }
	switch (kind)
	{
	case 0x10:
		if (opened) { Error(sequence, 4); return; }
		if (length != 9 || !can.ConfigureRaw(Read32(data), Read32(data + 4), data[8]))
		{ BadRequest(sequence); return; }
		configured = true; mode = data[8];
		break;
	case 0x11:
		if (!configured || opened) { Error(sequence, 4); return; }
		if (length != 10 || data[1] > 3U ||
			!can.SetRawFilter(data[0], data[1] & 1U, data[1] & 2U, Read32(data + 2), Read32(data + 6)))
		{ BadRequest(sequence); return; }
		break;
	case 0x12:
		if (length || !configured || opened) { Error(sequence, 4); return; }
		if (!can.Start()) { Fail(Common::ErrorType::CAN_CONFIGURATION, sequence); return; }
		opened = true;
		break;
	case 0x13:
		if (length) { Error(sequence, 3); return; }
		if (opened && !can.StopRaw()) { Fail(Common::ErrorType::CAN_CONFIGURATION, sequence); return; }
		opened = false;
		configured = false;
		rxTail = rxHead;
		break;
	case 0x20:
		if (!opened) { Error(sequence, 4); return; }
		if (length < 6U || length != 6U + ((data[4] & 2U) ? 0U : data[5]) ||
			!can.SendRaw(Read32(data), data[4], data + 6, data[5]))
		{ BadRequest(sequence); return; }
		txPending = true; txSequence = sequence; txTime = HAL_GetTick();
		return;
	default:
		Error(sequence, 2);
		return;
	}
	Reply(kind, sequence);
}
