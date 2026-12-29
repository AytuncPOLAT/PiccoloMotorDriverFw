#ifndef IMPEDANCE_CONTROL_COMMUNICATION_HPP
#define IMPEDANCE_CONTROL_COMMUNICATION_HPP

#include <array>
#include <cstdint>

namespace AppLayer
{
	class ImpedanceControlCommunication
	{
	public:
		static constexpr uint16_t COMMAND_ID_BASE = 0x100U;
		static constexpr uint16_t FEEDBACK_ID_BASE = 0x200U;
		static constexpr uint32_t MAX_NODE_ID = 0xFFU;

		using CommandFrame = std::array<uint8_t, 8>;
		using FeedbackFrame = std::array<uint8_t, 6>;

		struct Command
		{
			int32_t positionCounts;
			int32_t velocityMradPerSec;
			int32_t kpMilliNmPerRad;
			int32_t kdMicroNmSecondsPerRad;
			int32_t torqueMilliNm;
		};

		struct Feedback
		{
			int32_t positionCounts;
			int32_t velocityMradPerSec;
			int32_t torqueMilliNm;
		};

		static bool DecodeCommand(const CommandFrame& frame, uint32_t countsPerOutputTurn,
								Command& command);
		static bool EncodeFeedback(uint8_t nodeId, const Feedback& feedback,
								uint32_t countsPerOutputTurn, FeedbackFrame& frame);
	};
}

#endif
