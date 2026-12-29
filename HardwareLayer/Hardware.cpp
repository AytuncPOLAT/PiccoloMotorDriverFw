#include "Hardware.hpp"
#include "SystemClock.hpp"

Hardware::Hardware()
: usbCom()
, motorPwm(timer1Handle)
, spi2()
, gateDriver(spi2)
{
	ConfigureSystemClock();
	ConfigurePeripheralClocks();
}
