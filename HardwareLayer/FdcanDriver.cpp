#include "FdcanDriver.hpp"
#include "BoardConfig/BoardConfig.h"
#include <cstring>

using namespace HardwareLayer;

namespace
{
    FdCanDriver* global_fdcan;
}

extern "C"
{
    void FDCAN1_IT0_IRQHandler(void)
    {
        HAL_FDCAN_IRQHandler(&global_fdcan->hfdcan);
    }

    void FDCAN1_IT1_IRQHandler(void)
    {
        HAL_FDCAN_IRQHandler(&global_fdcan->hfdcan);
    }

    void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hcan, uint32_t RxFifo0ITs)
    {
	if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U)
	{
		global_fdcan->ReportError(Common::ErrorType::CAN_RX_OVERFLOW);
	}
	if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)
	{
		return;
	}

	// Drain everything that arrived while the interrupt was pending.
	while (HAL_FDCAN_GetRxFifoFillLevel(hcan, FDCAN_RX_FIFO0) > 0U)
	{
		if (HAL_FDCAN_GetRxMessage(hcan, FDCAN_RX_FIFO0, &global_fdcan->RxHeader, global_fdcan->RxData) != HAL_OK)
		{
			global_fdcan->ReportError(Common::ErrorType::CAN_RECEIVE);
			break;
		}
		const auto& header = global_fdcan->RxHeader;
		if (!global_fdcan->IsRaw() && (header.IdType != FDCAN_STANDARD_ID || header.RxFrameType != FDCAN_DATA_FRAME ||
			header.FDFormat != FDCAN_CLASSIC_CAN ||
			(header.DataLength != FDCAN_DLC_BYTES_8 && header.DataLength != FDCAN_DLC_BYTES_6)))
		{
			global_fdcan->invalidRxFrames++;
			continue;
		}
		global_fdcan->newData = true;

		if(global_fdcan->callbackHandle != nullptr)
		{
			static constexpr uint8_t lengths[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
			const uint32_t dlc = header.DataLength & 15U;
			const uint32_t length = header.FDFormat == FDCAN_FD_CAN ? lengths[dlc] : (dlc > 8U ? 8U : dlc);
			global_fdcan->callbackHandle->OnReceive(global_fdcan->RxData, length, global_fdcan);
		}
	}

    }

    void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hcan, uint32_t errorStatus)
    {
	if (hcan == &global_fdcan->hfdcan && (errorStatus & FDCAN_IT_BUS_OFF) != 0U)
	{
		FDCAN_ProtocolStatusTypeDef status = {};
		if (HAL_FDCAN_GetProtocolStatus(hcan, &status) != HAL_OK || status.BusOff != 0U)
		{
			global_fdcan->ReportError(Common::ErrorType::CAN_BUS_OFF);
		}
	}
    }
}

FdCanDriver::FdCanDriver()
{
    global_fdcan = this;
}

void FdCanDriver::Init(uint32_t filterCount)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_FDCAN;
    PeriphClkInitStruct.FdcanClockSelection = RCC_FDCANCLKSOURCE_PLL;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
    {
        ReportError(Common::ErrorType::CAN_CONFIGURATION);
        return;
    }

    __HAL_RCC_FDCAN_CLK_ENABLE();
    BOARD_ENABLE_GPIO_PORT_CLOCKS();

    /**FDCAN1 GPIO Configuration
    PD0     ------> FDCAN1_RX
    PD1     ------> FDCAN1_TX
    */
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Pin = BOARD_FDCAN_RX_PIN;
    GPIO_InitStruct.Alternate = BOARD_FDCAN_RX_AF;
    HAL_GPIO_Init(BOARD_FDCAN_RX_PORT, &GPIO_InitStruct);
    GPIO_InitStruct.Pin = BOARD_FDCAN_TX_PIN;
    GPIO_InitStruct.Alternate = BOARD_FDCAN_TX_AF;
    HAL_GPIO_Init(BOARD_FDCAN_TX_PORT, &GPIO_InitStruct);

    hfdcan.Instance = FDCAN1;
    hfdcan.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    hfdcan.Init.Mode = FDCAN_MODE_NORMAL;
    // Without retransmission, a frame that loses arbitration or hits a bus error is silently lost.
    hfdcan.Init.AutoRetransmission = ENABLE;
    hfdcan.Init.TransmitPause = DISABLE;
    hfdcan.Init.ProtocolException = DISABLE;
    hfdcan.Init.NominalPrescaler = 25;
    hfdcan.Init.NominalSyncJumpWidth = 1;
    hfdcan.Init.NominalTimeSeg1 = 2;
    hfdcan.Init.NominalTimeSeg2 = 1;
    hfdcan.Init.DataPrescaler = 1;
    hfdcan.Init.DataSyncJumpWidth = 1;
    hfdcan.Init.DataTimeSeg1 = 1;
    hfdcan.Init.DataTimeSeg2 = 1;
    hfdcan.Init.MessageRAMOffset = 0;
    hfdcan.Init.StdFiltersNbr = filterCount;
    hfdcan.Init.ExtFiltersNbr = 0;
    hfdcan.Init.RxFifo0ElmtsNbr = 32;
    hfdcan.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
    hfdcan.Init.RxFifo1ElmtsNbr = 0;
    hfdcan.Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_8;
    hfdcan.Init.RxBuffersNbr = 0;
    hfdcan.Init.RxBufferSize = FDCAN_DATA_BYTES_8;
    hfdcan.Init.TxEventsNbr = 0;
    hfdcan.Init.TxBuffersNbr = 0;
    hfdcan.Init.TxFifoQueueElmtsNbr = 32;
    hfdcan.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
    hfdcan.Init.TxElmtSize = FDCAN_DATA_BYTES_8;

    if (raw)
    {
        hfdcan.Init.FrameFormat = (rawMode & 1U) ? FDCAN_FRAME_FD_BRS : FDCAN_FRAME_CLASSIC;
        hfdcan.Init.Mode = (rawMode & 4U) ? FDCAN_MODE_INTERNAL_LOOPBACK :
                          (rawMode & 2U) ? FDCAN_MODE_BUS_MONITORING : FDCAN_MODE_NORMAL;
        hfdcan.Init.NominalPrescaler = 100000000U / (20U * rawNominalRate);
        hfdcan.Init.NominalSyncJumpWidth = 4;
        hfdcan.Init.NominalTimeSeg1 = 15;
        hfdcan.Init.NominalTimeSeg2 = 4;
        hfdcan.Init.DataPrescaler = 100000000U / (10U * rawDataRate);
        hfdcan.Init.DataSyncJumpWidth = 2;
        hfdcan.Init.DataTimeSeg1 = 7;
        hfdcan.Init.DataTimeSeg2 = 2;
        hfdcan.Init.ExtFiltersNbr = 8;
        hfdcan.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_64;
        hfdcan.Init.TxElmtSize = FDCAN_DATA_BYTES_64;
    }

    if (HAL_FDCAN_Init(&hfdcan) != HAL_OK ||
        HAL_FDCAN_ConfigGlobalFilter(&hfdcan, FDCAN_REJECT, FDCAN_REJECT,
                                    FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
    {
        ReportError(Common::ErrorType::CAN_CONFIGURATION);
        return;
    }
    initialized = true;
}

bool FdCanDriver::Start()
{
    startAttempted = true;
    if (!initialized || !filtersConfigured ||
        HAL_FDCAN_ActivateNotification(&hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                                      FDCAN_IT_RX_FIFO0_MESSAGE_LOST | FDCAN_IT_BUS_OFF, 0) != HAL_OK ||
        HAL_FDCAN_Start(&hfdcan) != HAL_OK)
    {
        ReportError(Common::ErrorType::CAN_CONFIGURATION);
        return false;
    }
    HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, 5, 0);
    HAL_NVIC_SetPriority(FDCAN1_IT1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
    HAL_NVIC_EnableIRQ(FDCAN1_IT1_IRQn);
    return true;
}

bool FdCanDriver::AddMessageToTxQueue(uint16_t msgId, const uint8_t* payload, uint8_t length)
{
    if (msgId > 0x7FFU || payload == nullptr || (length != 6U && length != 8U))
    {
        ReportError(Common::ErrorType::CAN_TRANSMIT);
        return false;
    }
    FDCAN_TxHeaderTypeDef txHeader = {};
    txHeader.Identifier = msgId;
    txHeader.IdType = FDCAN_STANDARD_ID;
    txHeader.TxFrameType = FDCAN_DATA_FRAME;
    txHeader.DataLength = length == 6U ? FDCAN_DLC_BYTES_6 : FDCAN_DLC_BYTES_8;
    txHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    txHeader.BitRateSwitch = FDCAN_BRS_OFF;
    txHeader.FDFormat = FDCAN_CLASSIC_CAN;
    txHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    txHeader.MessageMarker = 0x0;

    // The HAL copies whole words even for a six-byte DLC.
    uint8_t paddedPayload[8] = {};
    std::memcpy(paddedPayload, payload, length);
    // Called from the USB/FDCAN ISRs and from task context; the FIFO put index must not race.
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const HAL_StatusTypeDef result = HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan, &txHeader, paddedPayload);
    __set_PRIMASK(primask);
    if (result != HAL_OK)
    {
        ReportError(Common::ErrorType::CAN_TRANSMIT);
        return false;
    }
    return true;
}

bool FdCanDriver::SetFilters(uint32_t legacyId, uint32_t impedanceId)
{
    if (!initialized || legacyId > 0xFFU || impedanceId > 0x7FFU)
    {
        ReportError(Common::ErrorType::CAN_CONFIGURATION);
        return false;
    }
    FDCAN_FilterTypeDef sFilterConfig = {};
    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.FilterType = FDCAN_FILTER_DUAL;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sFilterConfig.FilterID1 = legacyId;
    sFilterConfig.FilterID2 = impedanceId;
    if (HAL_FDCAN_ConfigFilter(&hfdcan, &sFilterConfig) != HAL_OK)
    {
        ReportError(Common::ErrorType::CAN_CONFIGURATION);
        return false;
    }
    filtersConfigured = true;
    return true;
}

bool FdCanDriver::ConfigureRaw(uint32_t nominalRate, uint32_t dataRate, uint8_t mode)
{
    if (mode > 7U || (mode & 6U) == 6U || nominalRate < 50000U || nominalRate > 1000000U ||
        5000000U % nominalRate != 0U || dataRate < 1000000U || dataRate > 10000000U ||
        10000000U % dataRate != 0U)
    {
        return false;
    }
    if (initialized && HAL_FDCAN_DeInit(&hfdcan) != HAL_OK)
    {
        ReportError(Common::ErrorType::CAN_CONFIGURATION);
        return false;
    }
    initialized = false;
    filtersConfigured = false;
    startAttempted = false;
    raw = true;
    rawNominalRate = nominalRate;
    rawDataRate = dataRate;
    rawMode = mode;
    Init(8);
    if (!initialized) return false;
    // Internal loopback bypasses the transceiver path measured by delay compensation.
    if ((mode & 1U) && !(mode & 4U) &&
        (HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan,
            (hfdcan.Init.DataTimeSeg1 + 1U) * hfdcan.Init.DataPrescaler, 0) != HAL_OK ||
         HAL_FDCAN_EnableTxDelayCompensation(&hfdcan) != HAL_OK))
    {
        ReportError(Common::ErrorType::CAN_CONFIGURATION);
        return false;
    }
    for (uint8_t i = 0; i < 8; ++i)
    {
        if (!SetRawFilter(i, false, i == 0, 0, 0) ||
            !SetRawFilter(i, true, i == 0, 0, 0)) return false;
    }
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan, FDCAN_REJECT, FDCAN_REJECT,
                                    FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK)
    {
        ReportError(Common::ErrorType::CAN_CONFIGURATION);
        return false;
    }
    return true;
}

bool FdCanDriver::SetRawFilter(uint8_t index, bool extended, bool enabled, uint32_t id, uint32_t mask)
{
    if (!initialized || !raw || index >= 8U || id > (extended ? 0x1FFFFFFFU : 0x7FFU) ||
        mask > (extended ? 0x1FFFFFFFU : 0x7FFU)) return false;
    FDCAN_FilterTypeDef filter = {};
    filter.IdType = extended ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
    filter.FilterIndex = index;
    filter.FilterType = FDCAN_FILTER_MASK;
    filter.FilterConfig = enabled ? FDCAN_FILTER_TO_RXFIFO0 : FDCAN_FILTER_DISABLE;
    filter.FilterID1 = id;
    filter.FilterID2 = mask;
    if (HAL_FDCAN_ConfigFilter(&hfdcan, &filter) != HAL_OK)
    {
        ReportError(Common::ErrorType::CAN_CONFIGURATION);
        return false;
    }
    filtersConfigured = true;
    return true;
}

bool FdCanDriver::StopRaw()
{
    if (HAL_FDCAN_AbortTxRequest(&hfdcan, 0xFFFFFFFFU) != HAL_OK ||
        HAL_FDCAN_Stop(&hfdcan) != HAL_OK || HAL_FDCAN_DeInit(&hfdcan) != HAL_OK)
    {
        ReportError(Common::ErrorType::CAN_CONFIGURATION);
        return false;
    }
    startAttempted = false;
    initialized = false;
    filtersConfigured = false;
    return true;
}

bool FdCanDriver::SendRaw(uint32_t id, uint8_t flags, const uint8_t* payload, uint8_t length)
{
    static constexpr uint8_t lengths[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
    uint8_t dlc = 0;
    while (dlc < 16U && lengths[dlc] != length) ++dlc;
    if (!raw || (rawMode & 2U) || flags > 15U ||
        id > ((flags & 1U) ? 0x1FFFFFFFU : 0x7FFU) || dlc == 16U ||
        (!(flags & 4U) && length > 8U) || ((flags & 8U) && !(flags & 4U)) ||
        ((flags & 4U) && (!(rawMode & 1U) || (flags & 2U)))) return false;
    FDCAN_TxHeaderTypeDef header = {};
    header.Identifier = id;
    header.IdType = (flags & 1U) ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
    header.TxFrameType = (flags & 2U) ? FDCAN_REMOTE_FRAME : FDCAN_DATA_FRAME;
    header.DataLength = dlc;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = (flags & 8U) ? FDCAN_BRS_ON : FDCAN_BRS_OFF;
    header.FDFormat = (flags & 4U) ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    uint8_t padded[64] = {};
    if (!(flags & 2U)) std::memcpy(padded, payload, length);
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan, &header, padded) != HAL_OK)
    {
        ReportError(Common::ErrorType::CAN_TRANSMIT);
        return false;
    }
    return true;
}

void FdCanDriver::ResetRaw()
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (raw)
    {
        HAL_NVIC_DisableIRQ(FDCAN1_IT0_IRQn);
        HAL_NVIC_DisableIRQ(FDCAN1_IT1_IRQn);
        __HAL_RCC_FDCAN_FORCE_RESET();
        __HAL_RCC_FDCAN_RELEASE_RESET();
        HAL_NVIC_ClearPendingIRQ(FDCAN1_IT0_IRQn);
        HAL_NVIC_ClearPendingIRQ(FDCAN1_IT1_IRQn);
        hfdcan = {};
    }
    initialized = false;
    filtersConfigured = false;
    startAttempted = false;
    pendingErrors = 0;
    __set_PRIMASK(primask);
}

void FdCanDriver::ReportError(Common::ErrorType error)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    pendingErrors |= 1UL << static_cast<uint8_t>(error);
    __set_PRIMASK(primask);
}

Common::ErrorType FdCanDriver::TakeError()
{
    if (startAttempted)
    {
        if (!initialized || !filtersConfigured || hfdcan.State != HAL_FDCAN_STATE_BUSY)
        {
            ReportError(Common::ErrorType::CAN_CONFIGURATION);
        }
        else if ((hfdcan.Instance->PSR & FDCAN_PSR_BO) != 0U)
        {
            ReportError(Common::ErrorType::CAN_BUS_OFF);
        }
    }
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    Common::ErrorType result = Common::ErrorType::OK;
    for (uint8_t code = static_cast<uint8_t>(Common::ErrorType::CAN_BUS_OFF);
         code >= static_cast<uint8_t>(Common::ErrorType::CAN_CONFIGURATION); --code)
    {
        const uint32_t mask = 1UL << code;
        if ((pendingErrors & mask) != 0U)
        {
            pendingErrors &= ~mask;
            result = static_cast<Common::ErrorType>(code);
            break;
        }
    }
    __set_PRIMASK(primask);
    return result;
}

void FdCanDriver::RegisterCallback(Common::ICallback::GenericCallback* callback)
{
    callbackHandle = callback;
}
