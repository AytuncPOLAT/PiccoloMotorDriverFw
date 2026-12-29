#include "main.h"
#include "BoardConfig/BoardConfig.h"
#include "SystemClock.hpp"
#include "UsbCanBridge.hpp"

extern PCD_HandleTypeDef hpcd_USB_OTG_HS;
extern TIM_HandleTypeDef htim23;

extern "C"
{
	void HAL_MspInit() { __HAL_RCC_SYSCFG_CLK_ENABLE(); }
	void OTG_HS_IRQHandler() { HAL_PCD_IRQHandler(&hpcd_USB_OTG_HS); }
	void TIM23_IRQHandler() { HAL_TIM_IRQHandler(&htim23); }
	void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* timer)
	{
		if (timer->Instance == TIM23) HAL_IncTick();
	}
	void Error_Handler()
	{
		__disable_irq();
		while (true) {}
	}
}

int main()
{
	HAL_Init();
	BOARD_ENABLE_GPIO_PORT_CLOCKS();

	// DRV8316R DRVOFF is active high. Never instantiate or initialize the motor hardware.
	HAL_GPIO_WritePin(BOARD_GATE_DRIVER_ENABLE_PORT, BOARD_GATE_DRIVER_ENABLE_PIN, GPIO_PIN_SET);
	GPIO_InitTypeDef gpio = {};
	gpio.Mode = GPIO_MODE_OUTPUT_PP;
	gpio.Pin = BOARD_GATE_DRIVER_ENABLE_PIN;
	HAL_GPIO_Init(BOARD_GATE_DRIVER_ENABLE_PORT, &gpio);
	gpio.Pin = BOARD_STATUS_ERROR_PIN;
	HAL_GPIO_Init(BOARD_STATUS_ERROR_PORT, &gpio);
	gpio.Pin = BOARD_STATUS_HEARTBEAT_PIN;
	HAL_GPIO_Init(BOARD_STATUS_HEARTBEAT_PORT, &gpio);

	ConfigureSystemClock();
	ConfigurePeripheralClocks();
	SCB_EnableICache();
	SCB_EnableDCache();
	static UsbCanBridge bridge;
	bridge.Init();
	while (true)
	{
		bridge.Poll();
	}
}
