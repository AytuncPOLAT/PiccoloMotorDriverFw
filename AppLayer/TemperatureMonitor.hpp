#ifndef TEMPERATURE_MONITOR_HPP
#define TEMPERATURE_MONITOR_HPP

#include <stdint.h>

namespace Common
{
	struct DriverStatus;
}

namespace AppLayer
{
	class TemperatureMonitor
	{
	public:
		explicit TemperatureMonitor(Common::DriverStatus& statusRef);
		void Update(uint16_t raw);

	private:
		Common::DriverStatus& status;
	};
}

#endif // TEMPERATURE_MONITOR_HPP
