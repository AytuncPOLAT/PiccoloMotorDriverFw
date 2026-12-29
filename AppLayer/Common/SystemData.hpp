#ifndef SYSTEM_DATA_H
#define SYSTEM_DATA_H

#include <stdint.h>
#include <math.h>
#include "ErrorHandler.hpp"
#ifndef PICCOLO_GUI
#include "FreeRTOS.h"
#include "queue.h"
#endif

namespace Common
{
	const uint32_t FLASH_MAGIC_NUM = 0xBEEFBEEF;
	const uint32_t RS485_BAUD = 115200;
	const uint16_t PARAMETER_LEN = 32;
	const uint16_t MOTOR_POLES = 7;
	const uint16_t COUNT_PER_REV = 4095;
	const uint16_t MOTOR_PWM_MAX_CNT = 1000;
	constexpr uint16_t COGGING_MAP_SIZE = 4096U;
	constexpr uint16_t COGGING_MAP_CHUNK_SAMPLES = 64U;
	constexpr int32_t ENCODER_COUNTS_PER_REV = 16384;

	constexpr uint8_t ADC_RESOLUTION_IN_BITS = 12U;
    constexpr int16_t ADC_MAX = 4096;
	constexpr int16_t ADC_MID_POINT = ADC_MAX / 2U;
	constexpr float ADC_REF_IN_MILLI_VOLTS = 3300U;
	constexpr float MILLIVOLTS_PER_COUNT = ADC_REF_IN_MILLI_VOLTS / ADC_MAX;
	constexpr int32_t MOTOR_TEMPERATURE_UNAVAILABLE = INT32_MIN;

	enum class INTERFACE : uint8_t
	{
		NONE = 0,
		USB_CDC,
		RS485,
		CAN,
		CAN_IMPEDANCE
	};

	enum class CMD_TYPE : uint8_t
	{
	    PING = 0,
	    PING_RESPONSE,
	    READ_FROM_DEVICE,
	    WRITE_TO_DEVICE,
	    WRITE_TO_DEVICE_FLASH,
		READ_REALTIME,
		DRIVER_ARM,
		DRIVER_DISARM,
		POSITION_HOME,
	    CURR_1,
	    CURR_2,
		MOTION_POS_COMMAND,
		MOTION_SPEED_COMMAND,
		MOTION_TORQUE_COMMAND,
		// Feedforward torque (data, joint mNm) for the impedance controller. The node replies with
		// one frame per IMPEDANCE_STATE_PROPERTIES entry (same command, registerAddress = property),
		// so a host cycle needs a single round trip.
		IMPEDANCE_COMMAND
	};

	struct __attribute__((packed)) CANBusFrame
	{
		uint8_t messageID;
		uint8_t sourceID;
		uint8_t registerAddress;
		CMD_TYPE command;
		uint8_t flags;
		uint8_t data[4];
	};

	#pragma pack(push, 1)
	struct __attribute__((packed)) SerialFrame
	{
		CANBusFrame canFrame;
		uint16_t checksum;
	};
	#pragma pack(pop)

	struct __attribute__((packed)) CommPacket
	{
		INTERFACE interface;
		SerialFrame frame;
	};

#ifndef PICCOLO_GUI
	extern QueueHandle_t packetQueue;
#endif

	enum class CONTROLLER_TYPE : uint8_t
	{
		ELEC_ANGLE = 0,
		TORQUE,
		SPEED,
		POSITION,
		COGGING_CALIBRATION = 6,
		IMPEDANCE = 7
	};

	enum class COGGING_CALIBRATION_STATUS : int32_t
	{
		IDLE = 0,
		RUNNING = 1,
		COMPLETE = 2,
		FAILED = 3
	};

	enum class COGGING_CALIBRATION_ERROR : int32_t
	{
		NONE = 0,
		TRAVEL_LIMIT = 1,
		POSITION_TIMEOUT = 2,
		ZERO_SPEED_COMMAND = 3,
		INTERRUPTED = 4
	};

	enum class ADC_CHANNELS : uint8_t
	{
		PHASE_A_CURRENT = 0,
		PHASE_B_CURRENT = 1,
		PHASE_C_CURRENT = 2,
		EXT1 = 3,
		DC_BUS_VOLTAGE = 4,
		EXT0 = 5,
	};

	enum class DATA_TYPE : uint8_t
	{
		U_INTEGER = 0,
		S_INTEGER,
		FLOATING
	};

	enum class PROPERTY : uint8_t
	{
		FLASH_MAGIC = 0,
		SERIAL_NO,
		FW_VERSION,
		DEV_ADDRESS,
		DEV_CONTROL_MODE,

		PID_DQ_KP,
		PID_DQ_KI,
		PID_DQ_KD,
		PID_DQ_MAX_INTEGRAL_WU,
		PID_DQ_SAT,

		PID_SPD_KP,
		PID_SPD_KI,
		PID_SPD_KD,
		PID_SPD_MAX_INTEGRAL_WU,
		PID_SPD_SAT,

		PID_POS_KP,
		PID_POS_KI,
		PID_POS_KD,
		PID_POS_MAX_INTEGRAL_WU,
		PID_POS_SAT,

		MOTOR_ENCODER_OFFSET,
        MOTOR_POLES,
        DC_BUS_VOLTAGE,
        MULTI_TURN_ENCODER,
        CURRENT_AMPLIFIER_GAIN,
        POSITION_HOME_MIN,
        POSITION_HOME_MAX,
		COGGING_CALIBRATION_STATUS,
		COGGING_CALIBRATION_PROGRESS,
		COGGING_MAP_SAMPLE,
		COGGING_CALIBRATION_ERROR,
		COGGING_CALIBRATION_FAILED_SAMPLE,
		COGGING_CALIBRATION_POSITION_ERROR,
		INVERSE_TORQUE,
		GATE_HS_SOURCE,
		GATE_HS_SINK,
		GATE_LS_SOURCE,
		GATE_LS_SINK,
		GATE_DRIVE_TIME,
		GATE_DRIVER_TYPE,
		GATE_CONFIG_STATUS,
		MOTION_SPEED = 42, // 41 is retired.
		MOTION_TORQUE,
		MOTION_SPEED_SETPOINT,
		COGGING_MAP_MEAN,
		COGGING_MAP_CHUNK,
		ANTI_COGGING_TORQUE_PERCENTAGE,
		IMPEDANCE_KP,                // joint mNm/rad
		IMPEDANCE_KD,                // joint uNm*s/rad
		IMPEDANCE_TORQUE_LIMIT,      // joint mNm
		IMPEDANCE_TORQUE_CONSTANT,   // motor uNm/A
		IMPEDANCE_GEAR_EFFICIENCY,   // per mille
		IMPEDANCE_WATCHDOG_MS,       // ms, 0 disables
		IMPEDANCE_JOINT_VELOCITY,    // read-only, joint mrad/s
		IMPEDANCE_JOINT_TORQUE,      // read-only, commanded joint mNm
		IMPEDANCE_STATUS,            // read-only, ImpedanceController::Status
		MOTOR_CURRENT,
		MOTOR_TEMPERATURE,
		ERROR_CODE,
		IS_ARMED,
	};

	// State returned, in this order, for every IMPEDANCE_COMMAND.
	constexpr PROPERTY IMPEDANCE_STATE_PROPERTIES[] = {
		PROPERTY::MULTI_TURN_ENCODER,
		PROPERTY::IMPEDANCE_JOINT_TORQUE,
		PROPERTY::IMPEDANCE_JOINT_VELOCITY,
		PROPERTY::IMPEDANCE_STATUS,
	};

	constexpr uint8_t COGGING_MAP_CHUNK_MARKER = 0xC7U;
	#pragma pack(push, 1)
	struct CoggingMapChunkFrame
	{
		uint8_t marker;
		uint8_t messageID;
		uint8_t registerAddress;
		uint8_t command;
		uint16_t firstIndex;
		uint16_t sampleCount;
		int32_t samples[COGGING_MAP_CHUNK_SAMPLES];
		uint16_t checksum;
	};
	#pragma pack(pop)

	static_assert(sizeof(CoggingMapChunkFrame) == 266, "Unexpected cogging-map chunk frame size");

	constexpr uint32_t GATE_CONFIG_MAGIC = 0x47415431U;

	enum class GateConfigStatus : int32_t
	{
		OK = 0,
		UNSUPPORTED = 1,
		INVALID_VALUE = 2,
		SPI_ERROR = 3,
	};

	inline bool IsGateDriverSetting(PROPERTY property)
	{
		return property == PROPERTY::CURRENT_AMPLIFIER_GAIN ||
				(property >= PROPERTY::GATE_HS_SOURCE && property <= PROPERTY::GATE_DRIVE_TIME);
	}

	inline bool IsValidCsaGain(uint32_t gain)
	{
		return gain == 5U || gain == 10U || gain == 20U || gain == 40U;
	}

	struct __attribute__((packed)) GateDriverConfiguration
	{
		uint32_t highSideSource;
		uint32_t highSideSink;
		uint32_t lowSideSource;
		uint32_t lowSideSink;
		uint32_t driveTime;
	};

	constexpr GateDriverConfiguration DEFAULT_GATE_CONFIG = {1U, 1U, 1U, 1U, 3U};

	inline bool IsValidGateConfiguration(const GateDriverConfiguration& config)
	{
		return config.highSideSource >= 1U && config.highSideSource <= 15U &&
				config.highSideSink >= 1U && config.highSideSink <= 15U &&
				config.lowSideSource >= 1U && config.lowSideSource <= 15U &&
				config.lowSideSink >= 1U && config.lowSideSink <= 15U &&
				config.driveTime <= 3U;
	}

	constexpr uint32_t IMPEDANCE_CONFIG_MAGIC = 0x494D5031U; // "IMP1"

	// Persistent impedance-controller parameters; validated by AppLayer::ImpedanceController.
	struct __attribute__((packed)) ImpedanceConfiguration
	{
		uint32_t magic;
		int32_t kp;
		int32_t kd;
		int32_t torqueLimit;
		int32_t torqueConstant;
		int32_t gearEfficiency;
		int32_t watchdogMs;
	};

	static_assert(sizeof(ImpedanceConfiguration) == 7 * sizeof(uint32_t), "Impedance config must fill the former padding");

	struct __attribute__((packed)) ConfigurationData
	{
		uint32_t flashMagicNumber;
		uint32_t deviceSerialNo;
		uint32_t fwVersion;
		uint32_t deviceAddress;
		uint32_t controlMode;

		int adcPhase_A_Offset;
		int adcPhase_A_Gain;
		int adcPhase_B_Offset;
		int adcPhase_B_Gain;
		int adcPhase_C_Offset;
		int adcPhase_C_Gain;

		struct __attribute__((packed)) SpeedController
		{
			int kp;
			int ki;
			int kd;
			int maxIWindUp;
			int saturation;
		}speedController;

		struct __attribute__((packed)) DqController //Torque
		{
			int kp;
			int ki;
			int kd;
			int maxIWindUp;
			int saturation;
		}dqController;

		struct __attribute__((packed)) PositionController
		{
			int kp;
			int ki;
			int kd;
			int maxIWindUp;
			int saturation;
		}positionController;

		struct __attribute__((packed)) Motor
		{
			int motorEncoderOffset;
			int motorPoles;
			int currentAmplifierGain;
			int positionHomeMin;
			int positionHomeMax;
		} motor;

		uint32_t inverseTorque;
		uint32_t gateConfigMagic;
		GateDriverConfiguration gateDriver;
		uint32_t reservedEncoderWord; // Preserve saved configuration offsets and CRC.
		ImpedanceConfiguration impedance;
		uint32_t antiCoggingTorquePercentage;
		uint16_t padding16[1];
		uint16_t crc16;
	};

	static_assert(sizeof(ConfigurationData) % 32 == 0, "Configuration data struct alignment error"
			", Configuration data must be aligned to 32 bytes");

	struct DriverStatus
	{
		int32_t busVoltage = 0; // mV
		int32_t motorCurrent = 0; // signed d-axis current in mA
		int32_t motorTemperature = MOTOR_TEMPERATURE_UNAVAILABLE; // degrees Celsius when valid
		ErrorType errorCode = ErrorType::OK;
		bool isArmed = false;
	};

	struct RealtimeData
	{
		int elecAngle = 0;
		int torque = 0;
		int torqueGet = 0;
		int speed = 0;
		int speedGet = 0;
		int position = 0;
		DriverStatus driverStatus;
		bool isConfigChanged = false;
		int multiTurnEncoder = 0;
		GateConfigStatus gateConfigStatus = GateConfigStatus::OK;
		COGGING_CALIBRATION_STATUS coggingCalibrationStatus = COGGING_CALIBRATION_STATUS::IDLE;
		int32_t coggingCalibrationProgress = 0;
		COGGING_CALIBRATION_ERROR coggingCalibrationError = COGGING_CALIBRATION_ERROR::NONE;
		int32_t coggingCalibrationFailedSample = 0;
		int32_t coggingCalibrationPositionError = 0;
		int32_t coggingMap[COGGING_MAP_SIZE] = {};
	};

	class SystemData
	{
	public:
		SystemData();
		void DefaultInitialization();

		ConfigurationData configurationData;
		RealtimeData realtimeData;
	private:
	};
}
#endif // SYSTEM_DATA_H
