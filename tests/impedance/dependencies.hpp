#ifndef IMPEDANCE_TEST_DEPENDENCIES_HPP
#define IMPEDANCE_TEST_DEPENDENCIES_HPP

// Replace only the ADC hardware dependency when running the real controller on the host.
#define ANALOG_PROCESSOR_HPP
namespace AppLayer
{
	class AnalogProcessor
	{
	public:
		static constexpr float CURRENT_UNITS_PER_AMP = 1200.0f;
	};
}

#endif
