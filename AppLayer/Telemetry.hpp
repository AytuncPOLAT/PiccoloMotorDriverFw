#ifndef TELEMETRY_HPP
#define TELEMETRY_HPP

#include "SystemData.hpp"
#include "AnalogProcessor.hpp"

namespace AppLayer
{

class Telemetry
{
public:
	Telemetry(Common::SystemData &systemDataRef, AnalogProcessor &analogProcessorRef);
	void Init();

private:
	static void TelemetryTask(void *argument);

	Common::SystemData &systemData;
	AnalogProcessor &analogProcessor;
};

} // namespace AppLayer

#endif // TELEMETRY_HPP
