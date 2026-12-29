#ifndef FDCANDRIVER_HPP_
#define FDCANDRIVER_HPP_

#include "ICallback.hpp"
#include "ErrorHandler.hpp"

#include <cstdint>
extern "C"
{
    #include "stm32h7xx_hal.h"
}

namespace HardwareLayer
{
    class FdCanDriver : public Common::ICallback
    {
    public:
        FdCanDriver();
        void Init(uint32_t filterCount = 1);
        bool Start();

        bool AddMessageToTxQueue(uint16_t msgId, const uint8_t* payload, uint8_t length = 8);

        bool SetFilters(uint32_t legacyId, uint32_t impedanceId);
        bool ConfigureRaw(uint32_t nominalRate, uint32_t dataRate, uint8_t mode);
        bool SetRawFilter(uint8_t index, bool extended, bool enabled, uint32_t id, uint32_t mask);
        bool StopRaw();
        void ResetRaw();
        bool SendRaw(uint32_t id, uint8_t flags, const uint8_t* payload, uint8_t length);
        bool IsRaw() const { return raw; }
        void ReportError(Common::ErrorType error);
        Common::ErrorType TakeError();

        void RegisterCallback(Common::ICallback::GenericCallback* callBack) override;

        FDCAN_HandleTypeDef hfdcan = {};
        uint8_t RxData[64] = {};
        FDCAN_RxHeaderTypeDef RxHeader = {};
        bool newData = false;
        volatile uint32_t invalidRxFrames = 0;
        Common::ICallback::GenericCallback* callbackHandle = nullptr;

    private:
        volatile uint32_t pendingErrors = 0;
        bool initialized = false;
        bool filtersConfigured = false;
        bool startAttempted = false;
        bool raw = false;
        uint32_t rawNominalRate = 1000000;
        uint32_t rawDataRate = 2000000;
        uint8_t rawMode = 0;
    };
}

#endif /* FDCANDRIVER_HPP_ */
