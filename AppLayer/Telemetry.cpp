#include "Telemetry.hpp"

using namespace AppLayer;

Telemetry::Telemetry(Common::SystemData &systemDataRef, AnalogProcessor &analogProcessorRef)
: systemData(systemDataRef)
, analogProcessor(analogProcessorRef)
{
}

void Telemetry::Init()
{
	xTaskCreate(TelemetryTask,
			"TelemetryTask",
			128 * 4,
			(void*)this,
			25,
			NULL);
}

void Telemetry::TelemetryTask(void *argument)
{
	Telemetry *objectHandle = static_cast<Telemetry*>(argument);

	while(1)
	{
		objectHandle->systemData.realtimeData.driverStatus.busVoltage =
			static_cast<int32_t>(objectHandle->analogProcessor.GetBusVoltage());

		osDelay(5);
	}
}
