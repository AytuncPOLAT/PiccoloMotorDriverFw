#ifndef ERROR_HANDLER_HPP
#define ERROR_HANDLER_HPP

#include <stdint.h>

namespace Common
{
	enum class ErrorType : uint8_t
	{
		OK = 0,
		MOTOR_OVERCURRENT = 1,
		MOTOR_OVERTEMP = 2,
		UNDER_VOLTAGE = 3,
		OVER_VOLTAGE = 4,
		CONTROLLER_MAX_ERROR = 5,
		CPU_MAX_UTILIZATION = 6,
		FLASHMEM,
		CAN_CONFIGURATION = 8,
		CAN_TRANSMIT = 9,
		CAN_RECEIVE = 10,
		CAN_RX_OVERFLOW = 11,
		CAN_BUS_OFF = 12
	};
}

#endif
