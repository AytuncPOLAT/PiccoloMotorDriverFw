#ifndef BRIDGE_TEST_FDCAN_HPP
#define BRIDGE_TEST_FDCAN_HPP

#include "ICallback.hpp"
#include "ErrorHandler.hpp"
#include <array>
#include <vector>
#include <cstring>

inline uint32_t testTick = 0;
inline uint32_t testTxFree = 32;
inline uint32_t HAL_GetTick() { return testTick; }
inline void __DMB() {}
inline uint32_t __get_PRIMASK() { return 0; }
inline void __disable_irq() {}
inline void __set_PRIMASK(uint32_t) {}
inline void HAL_GPIO_TogglePin(int, int) {}
inline void HAL_GPIO_WritePin(int, int, int) {}
constexpr int GPIO_PIN_RESET = 0;
constexpr int GPIO_PIN_SET = 1;
constexpr int FDCAN_EXTENDED_ID = 1;
constexpr int FDCAN_REMOTE_FRAME = 1;
constexpr int FDCAN_FD_CAN = 1;
constexpr int FDCAN_BRS_ON = 1;
constexpr int FDCAN_ESI_PASSIVE = 1;
struct FDCAN_HandleTypeDef {};
inline uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef*) { return testTxFree; }

namespace HardwareLayer
{
	class FdCanDriver
	{
	public:
		struct Sent { uint32_t id; uint8_t flags; uint8_t length; std::array<uint8_t, 64> data; };
		inline static FdCanDriver* latest = nullptr;
		FdCanDriver() { latest = this; }
		void RegisterCallback(Common::ICallback::GenericCallback* value) { callback = value; }
		bool ConfigureRaw(uint32_t nominal, uint32_t data, uint8_t mode)
		{ nominalRate = nominal; dataRate = data; configMode = mode; return true; }
		bool SetRawFilter(uint8_t index, bool, bool, uint32_t, uint32_t)
		{ ++filterCalls; return index < 8; }
		bool Start() { opened = true; return true; }
		bool StopRaw() { opened = false; testTxFree = 32; return true; }
		void ResetRaw() { opened = false; testTxFree = 32; error = Common::ErrorType::OK; ++resetCalls; }
		bool SendRaw(uint32_t id, uint8_t flags, const uint8_t* data, uint8_t length)
		{
			if (length > 64 || flags > 15) return false;
			Sent frame = {id, flags, length, {}};
			if (!(flags & 2)) std::memcpy(frame.data.data(), data, length);
			sent.push_back(frame);
			return true;
		}
		Common::ErrorType TakeError() { auto result = error; error = Common::ErrorType::OK; return result; }
		void Inject(uint32_t id, const uint8_t* data, uint32_t length, uint8_t flags = 0)
		{
			RxHeader.Identifier = id;
			RxHeader.IdType = flags & 1;
			RxHeader.RxFrameType = (flags >> 1) & 1;
			RxHeader.FDFormat = (flags >> 2) & 1;
			RxHeader.BitRateSwitch = (flags >> 3) & 1;
			RxHeader.ErrorStateIndicator = (flags >> 4) & 1;
			uint8_t copy[64] = {};
			if (!(flags & 2)) std::memcpy(copy, data, length);
			callback->OnReceive(copy, length, this);
		}
		FDCAN_HandleTypeDef hfdcan;
		struct { uint32_t Identifier; uint8_t IdType, RxFrameType, FDFormat, BitRateSwitch, ErrorStateIndicator; } RxHeader = {};
		std::vector<Sent> sent;
		uint32_t nominalRate = 0, dataRate = 0, filterCalls = 0;
		uint32_t resetCalls = 0;
		uint8_t configMode = 0;
		bool opened = false;
		Common::ErrorType error = Common::ErrorType::OK;
	private:
		Common::ICallback::GenericCallback* callback = nullptr;
	};
}

#endif
