#include "SystemData.hpp"
#include "TemperatureMonitor.hpp"

#include <cassert>

int main()
{
	Common::DriverStatus status;
	AppLayer::TemperatureMonitor monitor(status);
	assert(status.motorTemperature == Common::MOTOR_TEMPERATURE_UNAVAILABLE);

	monitor.Update(2048); // 10 kOhm at 25 C
	assert(status.motorTemperature == 25);
	monitor.Update(462);
	assert(status.motorTemperature == 80);
	monitor.Update(3740);
	assert(status.motorTemperature == -20);

	monitor.Update(4);
	assert(status.motorTemperature == Common::MOTOR_TEMPERATURE_UNAVAILABLE);
	monitor.Update(2048);
	assert(status.motorTemperature == 25);
	monitor.Update(4091);
	assert(status.motorTemperature == Common::MOTOR_TEMPERATURE_UNAVAILABLE);
}
