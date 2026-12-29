#include "SystemClock.hpp"
#include "main.h"

void ConfigureSystemClock()
{
	RCC_OscInitTypeDef oscillator = {};
	RCC_ClkInitTypeDef clocks = {};
	HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
	__HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
	while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

	oscillator.OscillatorType = RCC_OSCILLATORTYPE_HSI48 | RCC_OSCILLATORTYPE_HSI | RCC_OSCILLATORTYPE_HSE;
	oscillator.HSEState = RCC_HSE_ON;
	oscillator.HSIState = RCC_HSI_DIV1;
	oscillator.HSICalibrationValue = 64;
	oscillator.HSI48State = RCC_HSI48_ON;
	oscillator.PLL.PLLState = RCC_PLL_ON;
	oscillator.PLL.PLLSource = RCC_PLLSOURCE_HSE;
	oscillator.PLL.PLLM = 5;
	oscillator.PLL.PLLN = 80;
	oscillator.PLL.PLLP = 1;
	oscillator.PLL.PLLQ = 4;
	oscillator.PLL.PLLR = 1;
	oscillator.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
	oscillator.PLL.PLLVCOSEL = RCC_PLL1VCOMEDIUM;
	oscillator.PLL.PLLFRACN = 0;
	if (HAL_RCC_OscConfig(&oscillator) != HAL_OK) Error_Handler();

	clocks.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 |
		RCC_CLOCKTYPE_PCLK2 | RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
	clocks.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
	clocks.SYSCLKDivider = RCC_SYSCLK_DIV1;
	clocks.AHBCLKDivider = RCC_HCLK_DIV4;
	clocks.APB3CLKDivider = RCC_APB3_DIV1;
	clocks.APB1CLKDivider = RCC_APB1_DIV2;
	clocks.APB2CLKDivider = RCC_APB2_DIV1;
	clocks.APB4CLKDivider = RCC_APB4_DIV1;
	if (HAL_RCC_ClockConfig(&clocks, FLASH_LATENCY_2) != HAL_OK) Error_Handler();
	HAL_RCC_MCOConfig(RCC_MCO1, RCC_MCO1SOURCE_PLL1QCLK, RCC_MCODIV_10);
}

void ConfigurePeripheralClocks()
{
	RCC_PeriphCLKInitTypeDef clocks = {};
	clocks.PeriphClockSelection = RCC_PERIPHCLK_CKPER;
	clocks.CkperClockSelection = RCC_CLKPSOURCE_HSI;
	if (HAL_RCCEx_PeriphCLKConfig(&clocks) != HAL_OK) Error_Handler();
}
