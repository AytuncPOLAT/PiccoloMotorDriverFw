#include "TemperatureMonitor.hpp"
#include "SystemData.hpp"

#include <cmath>

using namespace AppLayer;

namespace
{
	constexpr uint16_t ADC_FULL_SCALE = Common::ADC_MAX - 1;
	constexpr uint16_t ADC_RAIL_MARGIN = 4;
	constexpr float PULLUP_OHMS = 10000.0f;
	constexpr float NTC_R25_OHMS = 10000.0f;
	constexpr float NTC_BETA_K = 3950.0f;
	constexpr float KELVIN_OFFSET = 273.15f;
	constexpr float REFERENCE_K = 25.0f + KELVIN_OFFSET;
}

TemperatureMonitor::TemperatureMonitor(Common::DriverStatus& statusRef)
	: status(statusRef)
{
}

void TemperatureMonitor::Update(uint16_t raw)
{
	if (raw <= ADC_RAIL_MARGIN || raw >= ADC_FULL_SCALE - ADC_RAIL_MARGIN)
	{
		status.motorTemperature = Common::MOTOR_TEMPERATURE_UNAVAILABLE;
		return;
	}

	const float resistance = PULLUP_OHMS * raw / (ADC_FULL_SCALE - raw);
	const float inverseKelvin = 1.0f / REFERENCE_K + std::log(resistance / NTC_R25_OHMS) / NTC_BETA_K;
	status.motorTemperature = static_cast<int32_t>(std::lround(1.0f / inverseKelvin - KELVIN_OFFSET));
}
