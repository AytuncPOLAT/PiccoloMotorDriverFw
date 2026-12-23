#include "DRV8316R_SpiDriver.hpp"
#include "BoardConfig/BoardConfig.h"
#include "DebugPrint.hpp"

Drv8316rSpiDriver::Drv8316rSpiDriver(HardwareLayer::SpiBus& spiBusRef)
: spiBus(spiBusRef)
{
	BOARD_ENABLE_GPIO_PORT_CLOCKS();
	HAL_GPIO_WritePin(BOARD_GATE_DRIVER_ANALOG_REF_PORT, BOARD_GATE_DRIVER_ANALOG_REF_PIN, GPIO_PIN_SET);

	GPIO_InitTypeDef gpio = {0};
	gpio.Pin = BOARD_GATE_DRIVER_ANALOG_REF_PIN;
	gpio.Mode = GPIO_MODE_OUTPUT_PP;
	gpio.Pull = GPIO_NOPULL;
	gpio.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(BOARD_GATE_DRIVER_ANALOG_REF_PORT, &gpio);
}

void Drv8316rSpiDriver::Init()
{
	SetEnabled(true);
	spiBus.Init();
}

void Drv8316rSpiDriver::SetEnabled(bool enabled)
{
	HAL_GPIO_WritePin(BOARD_GATE_DRIVER_ENABLE_PORT, BOARD_GATE_DRIVER_ENABLE_PIN,
		enabled ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

bool Drv8316rSpiDriver::Configure()
{
	SendCommand(0, 0);
	SetCurr2();
	SetOCP();
	return true;
}

std::uint8_t Drv8316rSpiDriver::SendCommand(std::uint8_t address,
		std::uint8_t data)
{
	drv8316_write_reg(0x03, 0x03);
	return 0;
}

void Drv8316rSpiDriver::SetCurr1()
{
	drv8316_write_reg(0x07, 0x00);
}

void Drv8316rSpiDriver::SetCurr2()
{
	drv8316_write_reg(0x07, 0x03);
}

void Drv8316rSpiDriver::SetOCP()
{
	drv8316_write_reg(0x06, 0x05);
}

bool Drv8316rSpiDriver::ClearFaults()
{
	drv8316_write_reg(0x04, 0x61);
	return true;
}

void Drv8316rSpiDriver::drv8316_write_reg(uint8_t reg, uint8_t data)
{
	uint16_t out = 0;
	out |= (data & 0xFF);
	out |= (reg & 0x3F) << 9;

	uint16_t parity = out;
	parity ^= parity >> 8;
	parity ^= parity >> 4;
	parity ^= parity >> 2;
	parity ^= parity >> 1;
	out |= (parity & 1) << 8;
	uint16_t in = 0;
	spiBus.Transfer16(out, in);
	outputDataFrame.data = in & 0xFF;
	outputDataFrame.status = (in >> 8) & 0xFF;
}
