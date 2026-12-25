#include "FdcanDriver.hpp"
#include "BoardConfig/BoardConfig.h"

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
    	if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)
    	{
    		return;
    	}

    	// Drain everything that arrived while the interrupt was pending.
    	while (HAL_FDCAN_GetRxFifoFillLevel(hcan, FDCAN_RX_FIFO0) > 0U)
    	{
    		if (HAL_FDCAN_GetRxMessage(hcan, FDCAN_RX_FIFO0, &global_fdcan->RxHeader, global_fdcan->RxData) != HAL_OK)
    		{
    			break;
    		}
    		global_fdcan->newData = true;

    		if(global_fdcan->callbackHandle != nullptr)
    		{
    			global_fdcan->callbackHandle->OnReceive(global_fdcan->RxData, 8, global_fdcan);
    		}
    	}
    }
}

FdCanDriver::FdCanDriver()
{
    global_fdcan = this;
}

void FdCanDriver::Init()
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_FDCAN;
    PeriphClkInitStruct.FdcanClockSelection = RCC_FDCANCLKSOURCE_PLL;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
    {
        //Error_Handler();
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
    hfdcan.Init.StdFiltersNbr = 1;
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

    HAL_FDCAN_Init(&hfdcan);

    /* Configure standard ID reception filter to Rx buffer 0 */
    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.FilterType = FDCAN_FILTER_DUAL;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXBUFFER;
    sFilterConfig.FilterID1 = 0x111;
    sFilterConfig.FilterID2 = 0x555;
    sFilterConfig.RxBufferIndex = 0;
    //HAL_FDCAN_ConfigFilter(&hfdcan, &sFilterConfig);

    /* Configure extended ID reception filter to Rx FIFO 1 */
    sFilterConfig.IdType = FDCAN_EXTENDED_ID;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.FilterType = FDCAN_FILTER_RANGE_NO_EIDM;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
    sFilterConfig.FilterID1 = 0x1111111;
    sFilterConfig.FilterID2 = 0x2222222;
    //HAL_FDCAN_ConfigFilter(&hfdcan, &sFilterConfig);


    // Only frames matching the device-address filter (SetSingleFilter) are accepted.
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);

    HAL_FDCAN_ActivateNotification(&hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);

    HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, 5, 5);
    HAL_NVIC_SetPriority(FDCAN1_IT1_IRQn, 5, 5);
    HAL_NVIC_SetPriority(FDCAN_CAL_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
    HAL_NVIC_EnableIRQ(FDCAN1_IT1_IRQn);
    //HAL_NVIC_EnableIRQ(FDCAN_CAL_IRQn);

    /* Start the FDCAN module */
    HAL_FDCAN_Start(&hfdcan);
}

void FdCanDriver::AddMessageToTxQueue(uint8_t msgId, uint8_t* payload)
{
    FDCAN_TxHeaderTypeDef txHeader = {};
    txHeader.Identifier = msgId;
    txHeader.IdType = FDCAN_STANDARD_ID;
    txHeader.TxFrameType = FDCAN_DATA_FRAME;
    txHeader.DataLength = FDCAN_DLC_BYTES_8;
    txHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    txHeader.BitRateSwitch = FDCAN_BRS_OFF;
    txHeader.FDFormat = FDCAN_CLASSIC_CAN;
    txHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    txHeader.MessageMarker = 0x0;

    // Called from the USB/FDCAN ISRs and from task context; the FIFO put index must not race.
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan, &txHeader, payload);
    __set_PRIMASK(primask);
}

void FdCanDriver::SetSingleFilter(uint16_t canId)
{
    /* Configure standard ID reception filter to Rx FIFO 0 */
    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = filterIndex;
    sFilterConfig.FilterType = FDCAN_FILTER_DUAL;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sFilterConfig.FilterID1 = canId;
    sFilterConfig.FilterID2 = 0x999;
    HAL_FDCAN_ConfigFilter(&hfdcan, &sFilterConfig);

    filterIndex++;
}


void FdCanDriver::RegisterCallback(Common::ICallback::GenericCallback* callback)
{
    callbackHandle = callback;
}
