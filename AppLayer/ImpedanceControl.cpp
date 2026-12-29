#include "ImpedanceControl.hpp"
#include "AnalogProcessor.hpp"
#include "BoardConfig/BoardConfig.h"

extern "C"
{
#include "FreeRTOS.h"
#include "task.h"
}

#ifndef GEARBOX_REDUCTION_RATIO
#define GEARBOX_REDUCTION_RATIO 1
#endif

using namespace AppLayer;

namespace
{
	// Control task runs once per ADC conversion, which is synchronised to the 16 kHz PWM.
	constexpr float CONTROL_RATE_HZ = 16000.0f;
	constexpr double CONTROL_PERIOD_S = 1.0 / CONTROL_RATE_HZ;

	constexpr float GEAR_RATIO = static_cast<float>(GEARBOX_REDUCTION_RATIO);
	constexpr float TWO_PI = 6.28318530718f;
	constexpr float JOINT_RAD_PER_COUNT =
		TWO_PI / (static_cast<float>(Common::ENCODER_COUNTS_PER_REV) * GEAR_RATIO);

	// Velocity PLL bandwidth [rad/s]; gains from a critically damped 2nd-order tracker.
	constexpr double PLL_BANDWIDTH = 2000.0;
	constexpr double PLL_KP = 2.0 * PLL_BANDWIDTH;
	constexpr double PLL_KI = PLL_BANDWIDTH * PLL_BANDWIDTH;

	// After the watchdog expires the joint is only damped for this long, then disarmed.
	constexpr uint32_t WATCHDOG_DAMPING_CYCLES = static_cast<uint32_t>(CONTROL_RATE_HZ); // 1 s

	constexpr uint32_t PENDING_POSITION = 1U << 0;
	constexpr uint32_t PENDING_VELOCITY = 1U << 1;
	constexpr uint32_t PENDING_TORQUE = 1U << 2;
	constexpr uint32_t PENDING_GAINS = 1U << 3;

	constexpr Common::ImpedanceConfiguration DEFAULT_CONFIG = {
		Common::IMPEDANCE_CONFIG_MAGIC,
		5000,    // kp: 5 Nm/rad
		100000,  // kd: 0.1 Nm*s/rad
		1000,    // torque limit: 1 Nm (joint)
		80000,   // Kt: 0.08 Nm/A (motor side)
		900,     // gear efficiency: 90 %
		200,     // watchdog: 200 ms
	};

	struct Range
	{
		int32_t min;
		int32_t max;
	};

	constexpr Range KP_RANGE = {0, 500000};
	constexpr Range KD_RANGE = {0, 20000000};
	constexpr Range TORQUE_LIMIT_RANGE = {0, 50000};
	constexpr Range KT_RANGE = {1000, 10000000};
	constexpr Range EFFICIENCY_RANGE = {100, 1000};
	constexpr Range WATCHDOG_RANGE = {0, 10000};

	inline bool InRange(int32_t value, Range range)
	{
		return value >= range.min && value <= range.max;
	}

	bool IsValid(const Common::ImpedanceConfiguration& config)
	{
		return config.magic == Common::IMPEDANCE_CONFIG_MAGIC &&
			InRange(config.kp, KP_RANGE) &&
			InRange(config.kd, KD_RANGE) &&
			InRange(config.torqueLimit, TORQUE_LIMIT_RANGE) &&
			InRange(config.torqueConstant, KT_RANGE) &&
			InRange(config.gearEfficiency, EFFICIENCY_RANGE) &&
			InRange(config.watchdogMs, WATCHDOG_RANGE);
	}

	inline float Clamp(float value, float limit)
	{
		return value > limit ? limit : (value < -limit ? -limit : value);
	}

	inline int32_t RoundToInt(float value)
	{
		return static_cast<int32_t>(value >= 0.0f ? value + 0.5f : value - 0.5f);
	}
}

ImpedanceController::ImpedanceController(Common::SystemData& systemDataRef)
: systemData(systemDataRef)
{
}

bool ImpedanceController::IsImpedanceMode(uint32_t controlMode)
{
	return controlMode == static_cast<uint32_t>(Common::CONTROLLER_TYPE::IMPEDANCE);
}

uint32_t ImpedanceController::CountsPerOutputTurn()
{
	return Common::ENCODER_COUNTS_PER_REV * GEARBOX_REDUCTION_RATIO;
}

void ImpedanceController::EnsureValidConfiguration()
{
	// Covers blank or older flash images where this block was padding.
	if (!IsValid(systemData.configurationData.impedance))
	{
		systemData.configurationData.impedance = DEFAULT_CONFIG;
	}
}

void ImpedanceController::ApplyConfiguration()
{
	EnsureValidConfiguration();
	const Common::ImpedanceConfiguration& config = systemData.configurationData.impedance;

	kp = static_cast<float>(config.kp) * 1e-3f;
	kd = static_cast<float>(config.kd) * 1e-6f;
	torqueLimit = static_cast<float>(config.torqueLimit) * 1e-3f;

	const float kt = static_cast<float>(config.torqueConstant) * 1e-6f;
	const float efficiency = static_cast<float>(config.gearEfficiency) * 1e-3f;
	currentUnitsPerNm = AnalogProcessor::CURRENT_UNITS_PER_AMP / (GEAR_RATIO * efficiency * kt);

	watchdogCycles = static_cast<uint32_t>(config.watchdogMs) * static_cast<uint32_t>(CONTROL_RATE_HZ / 1000.0f);
}

void ImpedanceController::ResetEstimator(int32_t multiturnCounts)
{
	pllPosition = static_cast<double>(multiturnCounts);
	pllVelocity = 0.0;
	estimatorInitialized = true;
}

float ImpedanceController::EstimateVelocity(int32_t multiturnCounts)
{
	if (!estimatorInitialized)
	{
		ResetEstimator(multiturnCounts);
	}

	pllPosition += CONTROL_PERIOD_S * pllVelocity;
	const double error = static_cast<double>(multiturnCounts) - pllPosition;
	pllPosition += CONTROL_PERIOD_S * PLL_KP * error;
	pllVelocity += CONTROL_PERIOD_S * PLL_KI * error;

	return static_cast<float>(pllVelocity) * JOINT_RAD_PER_COUNT;
}

float ImpedanceController::Update(int32_t multiturnCounts, bool active, bool& requestDisarm)
{
	requestDisarm = false;
	const float velocity = EstimateVelocity(multiturnCounts);
	jointVelocityMradPerSec = RoundToInt(velocity * 1000.0f);

	if (!active)
	{
		if (wasActive)
		{
			kp = static_cast<float>(systemData.configurationData.impedance.kp) * 1e-3f;
			kd = static_cast<float>(systemData.configurationData.impedance.kd) * 1e-6f;
		}
		taskENTER_CRITICAL();
		pendingFlags = 0U;
		lastCommandSequence = commandSequence;
		taskEXIT_CRITICAL();
		wasActive = false;
		jointTorqueMilliNm = 0;
		if (status != Status::WATCHDOG_DISARMED)
		{
			status = Status::INACTIVE;
		}
		return 0.0f;
	}

	if (!wasActive)
	{
		// Bumpless start: hold the current position with no feedforward.
		taskENTER_CRITICAL();
		// A complete compact command received after arming must survive the first active cycle.
		if ((pendingFlags & PENDING_GAINS) == 0U)
		{
			pendingFlags = 0U;
			lastCommandSequence = commandSequence;
		}
		taskEXIT_CRITICAL();

		targetCounts = multiturnCounts;
		targetVelocity = 0.0f;
		feedforwardTorque = 0.0f;
		cyclesSinceCommand = 0U;
		dampingCycles = 0U;
		status = Status::ACTIVE;
		wasActive = true;
	}

	if (commandSequence != lastCommandSequence)
	{
		taskENTER_CRITICAL();
		const uint32_t flags = pendingFlags;
		const int32_t position = pendingTargetCounts;
		const int32_t velocityCmd = pendingVelocity;
		const int32_t torqueCmd = pendingTorque;
		const int32_t kpCmd = pendingKp;
		const int32_t kdCmd = pendingKd;
		pendingFlags = 0U;
		lastCommandSequence = commandSequence;
		taskEXIT_CRITICAL();

		if (flags & PENDING_POSITION)
		{
			int32_t target = position;
			const auto& motor = systemData.configurationData.motor;
			if (motor.positionHomeMax > motor.positionHomeMin)
			{
				target = target > motor.positionHomeMax ? motor.positionHomeMax :
						(target < motor.positionHomeMin ? motor.positionHomeMin : target);
			}
			targetCounts = target;
		}
		if (flags & PENDING_VELOCITY)
		{
			targetVelocity = static_cast<float>(velocityCmd) * 1e-3f;
		}
		if (flags & PENDING_TORQUE)
		{
			feedforwardTorque = static_cast<float>(torqueCmd) * 1e-3f;
		}
		if (flags & PENDING_GAINS)
		{
			kp = static_cast<float>(kpCmd) * 1e-3f;
			kd = static_cast<float>(kdCmd) * 1e-6f;
		}

		cyclesSinceCommand = 0U;
		dampingCycles = 0U;
		status = Status::ACTIVE;
	}
	else if (status == Status::ACTIVE && watchdogCycles != 0U && ++cyclesSinceCommand >= watchdogCycles)
	{
		status = Status::WATCHDOG_DAMPING;
	}

	float torque = 0.0f;
	if (status == Status::ACTIVE)
	{
		const float positionError = static_cast<float>(targetCounts - multiturnCounts) * JOINT_RAD_PER_COUNT;
		torque = kp * positionError + kd * (targetVelocity - velocity) + feedforwardTorque;
	}
	else if (status == Status::WATCHDOG_DAMPING)
	{
		torque = -kd * velocity;
		if (++dampingCycles >= WATCHDOG_DAMPING_CYCLES)
		{
			status = Status::WATCHDOG_DISARMED;
			requestDisarm = true;
			torque = 0.0f;
		}
	}

	torque = Clamp(torque, torqueLimit);
	jointTorqueMilliNm = RoundToInt(torque * 1000.0f);
	return torque * currentUnitsPerNm;
}

void ImpedanceController::OnMotionCommand(Common::CMD_TYPE command, int32_t value)
{
	taskENTER_CRITICAL();
	switch (command)
	{
	case Common::CMD_TYPE::MOTION_POS_COMMAND:
		pendingTargetCounts = value;
		pendingFlags = pendingFlags | PENDING_POSITION;
		break;
	case Common::CMD_TYPE::MOTION_SPEED_COMMAND:
		pendingVelocity = value;
		pendingFlags = pendingFlags | PENDING_VELOCITY;
		break;
	case Common::CMD_TYPE::MOTION_TORQUE_COMMAND:
		pendingTorque = value;
		pendingFlags = pendingFlags | PENDING_TORQUE;
		break;
	default:
		break;
	}
	commandSequence = commandSequence + 1U;
	taskEXIT_CRITICAL();
}

void ImpedanceController::OnImpedanceCommand(const ImpedanceControlCommunication::Command& command)
{
	taskENTER_CRITICAL();
	if (systemData.realtimeData.driverStatus.isArmed &&
		IsImpedanceMode(systemData.configurationData.controlMode))
	{
		pendingTargetCounts = command.positionCounts;
		pendingVelocity = command.velocityMradPerSec;
		pendingTorque = command.torqueMilliNm;
		pendingKp = command.kpMilliNmPerRad;
		pendingKd = command.kdMicroNmSecondsPerRad;
		systemData.realtimeData.position = command.positionCounts;
		systemData.realtimeData.speed = command.velocityMradPerSec;
		systemData.realtimeData.torque = command.torqueMilliNm;
		pendingFlags = PENDING_POSITION | PENDING_VELOCITY | PENDING_TORQUE | PENDING_GAINS;
		commandSequence = commandSequence + 1U;
	}
	taskEXIT_CRITICAL();
}

ImpedanceControlCommunication::Feedback ImpedanceController::GetCommunicationFeedback() const
{
	taskENTER_CRITICAL();
	const ImpedanceControlCommunication::Feedback feedback = {
		systemData.realtimeData.multiTurnEncoder, jointVelocityMradPerSec, jointTorqueMilliNm
	};
	taskEXIT_CRITICAL();
	return feedback;
}

bool ImpedanceController::WriteProperty(Common::PROPERTY property, uint32_t value)
{
	const int32_t v = static_cast<int32_t>(value);
	Common::ImpedanceConfiguration& config = systemData.configurationData.impedance;

	switch (property)
	{
	case Common::PROPERTY::IMPEDANCE_KP:
	case Common::PROPERTY::IMPEDANCE_KD:
	case Common::PROPERTY::IMPEDANCE_TORQUE_LIMIT:
	case Common::PROPERTY::IMPEDANCE_TORQUE_CONSTANT:
	case Common::PROPERTY::IMPEDANCE_GEAR_EFFICIENCY:
	case Common::PROPERTY::IMPEDANCE_WATCHDOG_MS:
		EnsureValidConfiguration();
		break;
	case Common::PROPERTY::IMPEDANCE_JOINT_VELOCITY:
	case Common::PROPERTY::IMPEDANCE_JOINT_TORQUE:
	case Common::PROPERTY::IMPEDANCE_STATUS:
		return true; // read-only
	default:
		return false;
	}

	// Out-of-range values are ignored; the host sees the unchanged value on read-back.
	switch (property)
	{
	case Common::PROPERTY::IMPEDANCE_KP:
		if (InRange(v, KP_RANGE)) config.kp = v;
		break;
	case Common::PROPERTY::IMPEDANCE_KD:
		if (InRange(v, KD_RANGE)) config.kd = v;
		break;
	case Common::PROPERTY::IMPEDANCE_TORQUE_LIMIT:
		if (InRange(v, TORQUE_LIMIT_RANGE)) config.torqueLimit = v;
		break;
	case Common::PROPERTY::IMPEDANCE_TORQUE_CONSTANT:
		if (InRange(v, KT_RANGE)) config.torqueConstant = v;
		break;
	case Common::PROPERTY::IMPEDANCE_GEAR_EFFICIENCY:
		if (InRange(v, EFFICIENCY_RANGE)) config.gearEfficiency = v;
		break;
	case Common::PROPERTY::IMPEDANCE_WATCHDOG_MS:
		if (InRange(v, WATCHDOG_RANGE)) config.watchdogMs = v;
		break;
	default:
		break;
	}
	return true;
}

bool ImpedanceController::ReadProperty(Common::PROPERTY property, uint32_t& value) const
{
	const Common::ImpedanceConfiguration& config = systemData.configurationData.impedance;
	int32_t result = 0;

	switch (property)
	{
	case Common::PROPERTY::IMPEDANCE_KP: result = config.kp; break;
	case Common::PROPERTY::IMPEDANCE_KD: result = config.kd; break;
	case Common::PROPERTY::IMPEDANCE_TORQUE_LIMIT: result = config.torqueLimit; break;
	case Common::PROPERTY::IMPEDANCE_TORQUE_CONSTANT: result = config.torqueConstant; break;
	case Common::PROPERTY::IMPEDANCE_GEAR_EFFICIENCY: result = config.gearEfficiency; break;
	case Common::PROPERTY::IMPEDANCE_WATCHDOG_MS: result = config.watchdogMs; break;
	case Common::PROPERTY::IMPEDANCE_JOINT_VELOCITY: result = jointVelocityMradPerSec; break;
	case Common::PROPERTY::IMPEDANCE_JOINT_TORQUE: result = jointTorqueMilliNm; break;
	case Common::PROPERTY::IMPEDANCE_STATUS: result = static_cast<int32_t>(status); break;
	default:
		return false;
	}

	value = static_cast<uint32_t>(result);
	return true;
}
