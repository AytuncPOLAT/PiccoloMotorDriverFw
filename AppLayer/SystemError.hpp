#ifndef SYSTEM_ERROR_HPP
#define SYSTEM_ERROR_HPP

#include "ErrorHandler.hpp"

class UserInterface;

namespace Common
{
struct DriverStatus;
}

namespace AppLayer
{
class MotorControl;

class SystemError
{
public:
	SystemError(Common::DriverStatus& driverStatusRef, MotorControl& motorControlRef,
				UserInterface& userInterfaceRef);

	void SetError(Common::ErrorType error);
	void ClearError();
	bool HasError() const;
	Common::ErrorType GetError() const;

private:
	Common::DriverStatus& driverStatus;
	MotorControl& motorControl;
	UserInterface& userInterface;
};

} // namespace AppLayer

#endif // SYSTEM_ERROR_HPP

