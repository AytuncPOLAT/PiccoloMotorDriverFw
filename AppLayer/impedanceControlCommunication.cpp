#include "impedanceControlCommunication.hpp"
#include <limits>

using namespace AppLayer;

namespace
{
	constexpr int32_t FIELD_MAX = 4095;
	constexpr int32_t VELOCITY_LIMIT = 45000;
	constexpr int32_t TORQUE_LIMIT = 18000;

	int64_t DivideRounded(int64_t numerator, int64_t denominator)
	{
		return numerator >= 0 ? (numerator + denominator / 2) / denominator :
								-((-numerator + denominator / 2) / denominator);
	}

	int32_t DecodeSigned(uint16_t raw, int32_t limit)
	{
		return static_cast<int32_t>(DivideRounded(
			(static_cast<int64_t>(raw) * 2 - FIELD_MAX) * limit, FIELD_MAX));
	}

	uint16_t EncodeSigned(int32_t value, int32_t limit)
	{
		const int32_t clamped = value > limit ? limit : (value < -limit ? -limit : value);
		return static_cast<uint16_t>(DivideRounded(
			(static_cast<int64_t>(clamped) + limit) * FIELD_MAX, 2 * limit));
	}

	bool ValidCountsPerTurn(uint32_t counts)
	{
		return counts > 0U && counts <= static_cast<uint32_t>(std::numeric_limits<int32_t>::max());
	}
}

bool ImpedanceControlCommunication::DecodeCommand(const CommandFrame& frame,
												 uint32_t countsPerOutputTurn, Command& command)
{
	if (!ValidCountsPerTurn(countsPerOutputTurn))
	{
		return false;
	}
	bool special = true;
	for (unsigned i = 0; i < 7U; ++i)
	{
		special = special && frame[i] == 0xFFU;
	}
	// Legacy MIT arm/disarm/zero packets must not become maximum-gain motion commands.
	if (special && frame[7] >= 0xFCU && frame[7] <= 0xFEU)
	{
		return false;
	}

	const uint16_t position = (static_cast<uint16_t>(frame[0]) << 8U) | frame[1];
	const uint16_t velocity = (static_cast<uint16_t>(frame[2]) << 4U) | (frame[3] >> 4U);
	const uint16_t kp = (static_cast<uint16_t>(frame[3] & 0x0FU) << 8U) | frame[4];
	const uint16_t kd = (static_cast<uint16_t>(frame[5]) << 4U) | (frame[6] >> 4U);
	const uint16_t torque = (static_cast<uint16_t>(frame[6] & 0x0FU) << 8U) | frame[7];

	const int64_t decodedPosition = DivideRounded(
		(static_cast<int64_t>(position) - 32768) * countsPerOutputTurn, 65536);
	const int64_t minimumPosition = -static_cast<int64_t>(countsPerOutputTurn / 2U);
	const int64_t maximumPosition = (countsPerOutputTurn - 1U) / 2U;
	command.positionCounts = static_cast<int32_t>(
		decodedPosition < minimumPosition ? minimumPosition :
		(decodedPosition > maximumPosition ? maximumPosition : decodedPosition));
	command.velocityMradPerSec = DecodeSigned(velocity, VELOCITY_LIMIT);
	command.kpMilliNmPerRad = static_cast<int32_t>(DivideRounded(
		static_cast<int64_t>(kp) * 500000, FIELD_MAX));
	command.kdMicroNmSecondsPerRad = static_cast<int32_t>(DivideRounded(
		static_cast<int64_t>(kd) * 5000000, FIELD_MAX));
	command.torqueMilliNm = DecodeSigned(torque, TORQUE_LIMIT);
	return true;
}

bool ImpedanceControlCommunication::EncodeFeedback(uint8_t nodeId, const Feedback& feedback,
												  uint32_t countsPerOutputTurn, FeedbackFrame& frame)
{
	if (!ValidCountsPerTurn(countsPerOutputTurn))
	{
		return false;
	}

	// Report a centered single turn even when the internal encoder is multi-turn.
	const int64_t phase = static_cast<int64_t>(feedback.positionCounts) % countsPerOutputTurn;
	int64_t position = (DivideRounded(phase * 65536, countsPerOutputTurn) + 32768) % 65536;
	if (position < 0)
	{
		position += 65536;
	}
	const uint16_t velocity = EncodeSigned(feedback.velocityMradPerSec, VELOCITY_LIMIT);
	const uint16_t torque = EncodeSigned(feedback.torqueMilliNm, TORQUE_LIMIT);

	frame[0] = nodeId;
	frame[1] = static_cast<uint8_t>(position >> 8U);
	frame[2] = static_cast<uint8_t>(position);
	frame[3] = static_cast<uint8_t>(velocity >> 4U);
	frame[4] = static_cast<uint8_t>((velocity << 4U) | (torque >> 8U));
	frame[5] = static_cast<uint8_t>(torque);
	return true;
}
