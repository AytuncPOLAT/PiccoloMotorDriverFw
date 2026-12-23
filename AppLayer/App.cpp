#include "App.hpp"

using namespace AppLayer;

App::App(Hardware &hardware)
: simpleLogger(hardware.usbCom)
, userInterface()
, communication(hardware.usbCom, hardware.rs485, hardware.fdcan, systemData, userInterface)
, analogProcessor(hardware.adc, systemData, hardware.gateDriver)
, motorControl(hardware.motorPwm, analogProcessor, systemData, hardware.as5047, hardware.externalQuadEncoder, hardware.gateDriver)
, systemError(motorControl, userInterface)
, powerSupply(analogProcessor, systemError)
, systemDataController(systemData, communication, hardware.flashStorage, userInterface, hardware.gateDriver, motorControl)
, telemetry(systemData, analogProcessor, hardware.as5047)
, hwPtr(hardware)
{
	motorControl.SetSystemError(&systemError);
}
