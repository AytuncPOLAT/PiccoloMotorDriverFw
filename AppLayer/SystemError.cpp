#include "SystemError.hpp"
#include "MotorControl.hpp"
#include "UserInterface.hpp"

using namespace AppLayer;

SystemError::SystemError(Common::DriverStatus& driverStatusRef, MotorControl& motorControlRef,
						 UserInterface& userInterfaceRef)
	: driverStatus(driverStatusRef)
	, motorControl(motorControlRef)
	, userInterface(userInterfaceRef)
{
}

void SystemError::SetError(Common::ErrorType error)
{
	// In error mode, motor should be disarmed and red LED blinks at 2hz
	taskENTER_CRITICAL();
	driverStatus.errorCode = error;
	motorControl.SetArmed(false);
	taskEXIT_CRITICAL();
	userInterface.SetUiState(UiState::Error);
}

void SystemError::ClearError()
{
	driverStatus.errorCode = Common::ErrorType::OK;
	userInterface.SetUiState(UiState::Warning);
}

bool SystemError::HasError() const
{
	return GetError() != Common::ErrorType::OK;
}

Common::ErrorType SystemError::GetError() const
{
	return driverStatus.errorCode;
}

