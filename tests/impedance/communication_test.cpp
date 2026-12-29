#include "impedanceControlCommunication.hpp"
#include "ImpedanceControl.hpp"
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <cmath>

using Protocol = AppLayer::ImpedanceControlCommunication;
using Controller = AppLayer::ImpedanceController;

namespace
{
	void Check(bool condition, const char* message)
	{
		if (!condition)
		{
			std::fprintf(stderr, "%s\n", message);
			std::exit(1);
		}
	}

	void TestPackingAndRanges()
	{
		Protocol::Command command = {};
		const Protocol::CommandFrame frame = {0x40, 0x00, 0x55, 0x5A, 0xAA, 0x55, 0x5A, 0xAA};
		Check(Protocol::DecodeCommand(frame, 262144, command), "Mixed-field decode failed");
		Check(command.positionCounts == -65536 && command.velocityMradPerSec == -15000 &&
			  command.kpMilliNmPerRad == 333333 && command.kdMicroNmSecondsPerRad == 1666667 &&
			  command.torqueMilliNm == 6000, "Command fields or nibble boundaries are incorrect");

		Protocol::FeedbackFrame feedback = {};
		Check(Protocol::EncodeFeedback(2, {-65536, -15000, 6000}, 262144, feedback),
			  "Feedback encoding failed");
		const Protocol::FeedbackFrame expected = {0x02, 0x40, 0x00, 0x55, 0x5A, 0xAA};
		Check(feedback == expected, "Feedback byte order or nibble boundaries are incorrect");

		Protocol::CommandFrame extremes = {};
		Check(Protocol::DecodeCommand(extremes, 262144, command), "Minimum decode failed");
		Check(command.positionCounts == -131072 && command.velocityMradPerSec == -45000 &&
			  command.kpMilliNmPerRad == 0 && command.kdMicroNmSecondsPerRad == 0 &&
			  command.torqueMilliNm == -18000, "Minimum range mapping is incorrect");
		extremes.fill(0xFF);
		Check(Protocol::DecodeCommand(extremes, 262144, command), "Maximum decode failed");
		Check(command.positionCounts == 131068 && command.velocityMradPerSec == 45000 &&
			  command.kpMilliNmPerRad == 500000 && command.kdMicroNmSecondsPerRad == 5000000 &&
			  command.torqueMilliNm == 18000, "Maximum range mapping is incorrect");

		Check(Protocol::EncodeFeedback(255, {0, 1000000, -1000000}, 262144, feedback),
			  "Saturated feedback encoding failed");
		const Protocol::FeedbackFrame saturated = {0xFF, 0x80, 0x00, 0xFF, 0xF0, 0x00};
		Check(feedback == saturated, "Feedback must saturate velocity/torque without corrupting adjacent fields");
	}

	void TestPositionResolutionAndWrap()
	{
		for (const uint32_t counts : {262144U, 147456U})
		{
			for (uint32_t raw = 0; raw < 65536U; ++raw)
			{
				Protocol::CommandFrame frame = {};
				frame[0] = static_cast<uint8_t>(raw >> 8U);
				frame[1] = static_cast<uint8_t>(raw);
				Protocol::Command command = {};
				Check(Protocol::DecodeCommand(frame, counts, command), "Position decode failed");
				if (counts == 262144U)
				{
					Check(command.positionCounts == (static_cast<int32_t>(raw) - 32768) * 4,
						  "Piccolo2 position must retain four encoder counts per wire step");
				}
				Protocol::FeedbackFrame feedback = {};
				Check(Protocol::EncodeFeedback(3, {command.positionCounts, 0, 0}, counts, feedback),
					  "Position feedback encoding failed");
				Check(((static_cast<uint32_t>(feedback[1]) << 8U) | feedback[2]) == raw,
					  "Position round trip lost resolution or crossed the centered-turn seam");
			}
		}

		for (const int32_t position : {-262144, 262144, std::numeric_limits<int32_t>::min()})
		{
			Protocol::FeedbackFrame feedback = {};
			Check(Protocol::EncodeFeedback(1, {position, 0, 0}, 262144, feedback), "Wrap encoding failed");
			Check(feedback[1] == 0x80 && feedback[2] == 0,
				  "Whole positive and negative turns must wrap to centered zero");
		}

		Protocol::CommandFrame endpoint = {};
		endpoint[0] = 0xFF;
		endpoint[1] = 0xFF;
		Protocol::Command command = {};
		Check(Protocol::DecodeCommand(endpoint, 16384, command) && command.positionCounts == 8191,
			  "Lower-resolution encoders must not round the positive endpoint outside the turn");
	}

	void TestInvalidCommands()
	{
		Protocol::CommandFrame frame = {};
		Protocol::Command command = {};
		Protocol::FeedbackFrame feedback = {};
		Check(!Protocol::DecodeCommand(frame, 0, command), "Zero counts per turn must be rejected");
		Check(!Protocol::EncodeFeedback(1, {0, 0, 0}, 0, feedback), "Invalid feedback scale must be rejected");
		Check(!Protocol::DecodeCommand(frame, std::numeric_limits<uint32_t>::max(), command),
			  "An unrepresentable position scale must be rejected");

		frame.fill(0xFF);
		for (const uint8_t special : {0xFC, 0xFD, 0xFE})
		{
			frame[7] = special;
			Check(!Protocol::DecodeCommand(frame, 262144, command),
				  "MIT special packets must not be interpreted as extreme motion commands");
		}
	}

	void Configure(Common::SystemData& data)
	{
		data.configurationData = {};
		data.configurationData.controlMode = static_cast<uint32_t>(Common::CONTROLLER_TYPE::IMPEDANCE);
		data.configurationData.motor.positionHomeMin = -1000000;
		data.configurationData.motor.positionHomeMax = 1000000;
		data.configurationData.impedance = {Common::IMPEDANCE_CONFIG_MAGIC, 2000, 0, 1000, 80000, 900, 1};
		data.realtimeData.driverStatus.isArmed = true;
	}

	void TestControllerCommandAndLimits()
	{
		Common::SystemData data;
		Configure(data);
		Controller controller(data);
		controller.ApplyConfiguration();
		controller.OnImpedanceCommand({65536, 0, 1000, 0, 0});
		bool disarm = false;
		controller.Update(0, true, disarm);
		Check(controller.GetCommunicationFeedback().torqueMilliNm == 1000,
			  "The first compact command after arming must apply, respecting the configured torque limit");
		Check(data.configurationData.impedance.kp == 2000,
			  "Streaming gains must not modify the persistent configuration");

		controller.OnImpedanceCommand({65536, 45000, 0, 0, 250});
		controller.Update(0, true, disarm);
		Check(controller.GetCommunicationFeedback().torqueMilliNm == 250,
			  "Gains and setpoints must apply together, not as separate legacy updates");

		data.configurationData.motor.positionHomeMin = -100;
		data.configurationData.motor.positionHomeMax = 100;
		controller.OnImpedanceCommand({65536, 0, 1000, 0, 0});
		controller.Update(0, true, disarm);
		const int32_t limitedTorque = static_cast<int32_t>(
			std::lround(100.0 * 6.28318530718 * 1000.0 / Controller::CountsPerOutputTurn()));
		Check(controller.GetCommunicationFeedback().torqueMilliNm == limitedTorque,
			  "Compact position commands must respect existing travel limits");

		for (unsigned i = 0; i < 16U; ++i)
		{
			controller.Update(0, true, disarm);
		}
		uint32_t status = 0;
		Check(controller.ReadProperty(Common::PROPERTY::IMPEDANCE_STATUS, status) &&
			  status == static_cast<uint32_t>(Controller::Status::WATCHDOG_DAMPING),
			  "Compact commands must preserve the existing watchdog");

		controller.OnImpedanceCommand({0, 0, 0, 0, 250});
		controller.Update(0, true, disarm);
		Check(controller.GetCommunicationFeedback().torqueMilliNm == 250,
			  "A fresh compact command must resume normal control after watchdog damping");
		bool requestedDisarm = false;
		for (unsigned i = 0; i < 16016U; ++i)
		{
			controller.Update(0, true, disarm);
			requestedDisarm = requestedDisarm || disarm;
		}
		Check(requestedDisarm && controller.GetCommunicationFeedback().torqueMilliNm == 0,
			  "The watchdog must still request disarming after its damping interval");
	}

	void TestArmingAndGainRestoration()
	{
		Common::SystemData data;
		Configure(data);
		Controller controller(data);
		controller.ApplyConfiguration();
		data.realtimeData.driverStatus.isArmed = false;
		controller.OnImpedanceCommand({65536, 0, 500000, 0, 18000});
		bool disarm = false;
		controller.Update(0, false, disarm);
		data.realtimeData.driverStatus.isArmed = true;
		controller.Update(0, true, disarm);
		Check(controller.GetCommunicationFeedback().torqueMilliNm == 0,
			  "Commands received while disarmed must not execute on a later arm");

		data.configurationData.controlMode = static_cast<uint32_t>(Common::CONTROLLER_TYPE::TORQUE);
		controller.OnImpedanceCommand({65536, 0, 500000, 0, 18000});
		data.configurationData.controlMode = static_cast<uint32_t>(Common::CONTROLLER_TYPE::IMPEDANCE);
		controller.Update(0, true, disarm);
		Check(controller.GetCommunicationFeedback().torqueMilliNm == 0,
			  "Compact commands must not change modes or apply outside impedance mode");

		controller.OnImpedanceCommand({65536, 0, 0, 0, 0});
		controller.Update(0, true, disarm);
		data.realtimeData.driverStatus.isArmed = false;
		controller.Update(0, false, disarm);
		data.realtimeData.driverStatus.isArmed = true;
		controller.Update(0, true, disarm);
		controller.OnMotionCommand(Common::CMD_TYPE::MOTION_POS_COMMAND, 1000);
		controller.Update(0, true, disarm);
		const int32_t legacyTorque = static_cast<int32_t>(
			std::lround(2000.0 * 1000.0 * 6.28318530718 / Controller::CountsPerOutputTurn()));
		Check(controller.GetCommunicationFeedback().torqueMilliNm == legacyTorque,
			  "Disarming must restore persistent gains for subsequent legacy control");
	}
}

int main()
{
	TestPackingAndRanges();
	TestPositionResolutionAndWrap();
	TestInvalidCommands();
	TestControllerCommandAndLimits();
	TestArmingAndGainRestoration();
	std::puts("Impedance communication and controller tests passed");
	return 0;
}
