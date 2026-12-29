#ifndef IMPEDANCE_CONTROL_HPP
#define IMPEDANCE_CONTROL_HPP

#include <stdint.h>
#include "SystemData.hpp"
#include "impedanceControlCommunication.hpp"

namespace AppLayer
{
	/*
	 * Joint-space impedance controller (CONTROLLER_TYPE::IMPEDANCE).
	 *
	 *   tau = Kp * (theta* - theta) + Kd * (omega* - omega) + tau_ff,  |tau| <= tauMax
	 *   i_d = tau / (N * eta * Kt)
	 *
	 * theta/omega are joint-side (after the GEARBOX_REDUCTION_RATIO gearbox).
	 * Motion commands while in impedance mode:
	 *   MOTION_POS_COMMAND    theta*  [motor encoder counts, same scale as MULTI_TURN_ENCODER]
	 *   MOTION_SPEED_COMMAND  omega*  [joint mrad/s]
	 *   MOTION_TORQUE_COMMAND tau_ff  [joint mNm]
	 *   IMPEDANCE_COMMAND     tau_ff  [joint mNm], answered with IMPEDANCE_STATE_PROPERTIES
	 *
	 * Threading: Update()/ApplyConfiguration() run in the motor-control task;
	 * OnMotionCommand()/WriteProperty()/ReadProperty() run in the system-data task.
	 */
	class ImpedanceController
	{
	public:
		enum class Status : int32_t
		{
			INACTIVE = 0,
			ACTIVE = 1,
			WATCHDOG_DAMPING = 2,
			WATCHDOG_DISARMED = 3,
		};

		explicit ImpedanceController(Common::SystemData& systemDataRef);

		static bool IsImpedanceMode(uint32_t controlMode);
		static uint32_t CountsPerOutputTurn();

		void ApplyConfiguration();

		// Runs every control cycle. Returns the d-axis current command in the
		// AnalogProcessor phase-current units. Sets requestDisarm on watchdog expiry.
		float Update(int32_t multiturnCounts, bool active, bool& requestDisarm);

		void OnMotionCommand(Common::CMD_TYPE command, int32_t value);
		void OnImpedanceCommand(const ImpedanceControlCommunication::Command& command);
		ImpedanceControlCommunication::Feedback GetCommunicationFeedback() const;
		bool WriteProperty(Common::PROPERTY property, uint32_t value);
		bool ReadProperty(Common::PROPERTY property, uint32_t& value) const;

	private:
		void EnsureValidConfiguration();
		void ResetEstimator(int32_t multiturnCounts);
		float EstimateVelocity(int32_t multiturnCounts);

		Common::SystemData& systemData;

		// Parameters in SI units, owned by the control task.
		float kp = 0.0f;
		float kd = 0.0f;
		float torqueLimit = 0.0f;
		float currentUnitsPerNm = 0.0f;
		uint32_t watchdogCycles = 0;

		// Active setpoints, owned by the control task.
		int32_t targetCounts = 0;
		float targetVelocity = 0.0f;
		float feedforwardTorque = 0.0f;

		// Pending setpoints written by the communication task under a critical section.
		volatile int32_t pendingTargetCounts = 0;
		volatile int32_t pendingVelocity = 0;
		volatile int32_t pendingTorque = 0;
		volatile int32_t pendingKp = 0;
		volatile int32_t pendingKd = 0;
		volatile uint32_t pendingFlags = 0;
		volatile uint32_t commandSequence = 0;

		uint32_t lastCommandSequence = 0;
		uint32_t cyclesSinceCommand = 0;
		uint32_t dampingCycles = 0;
		bool wasActive = false;

		// PLL position/velocity tracker in motor counts.
		double pllPosition = 0.0;
		double pllVelocity = 0.0;
		bool estimatorInitialized = false;

		// Telemetry
		volatile int32_t jointVelocityMradPerSec = 0;
		volatile int32_t jointTorqueMilliNm = 0;
		volatile Status status = Status::INACTIVE;
	};
}

#endif
