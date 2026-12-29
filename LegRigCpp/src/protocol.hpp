#pragma once
#include "rig.hpp"
#include <array>
#include <deque>
#include <vector>
namespace leg {
using Bytes = std::vector<uint8_t>;
struct Packet { uint8_t kind; uint16_t sequence; Bytes data; };
struct CanFrame { uint32_t id; uint8_t flags; Bytes data; };
struct MotorState { int32_t counts = 0; double torque = 0, velocity = 0; int status = 0; };
uint16_t crc16(const uint8_t* data, size_t size);
void put16(Bytes& b, uint16_t value);
void put32(Bytes& b, uint32_t value);
uint16_t get16(const uint8_t* b);
uint32_t get32(const uint8_t* b);
Bytes raw_packet(uint8_t kind, uint16_t sequence, const Bytes& payload = {});
bool pop_packet(Bytes& buffer, Packet& out);
Bytes serial_frame(int address, uint8_t command, uint8_t property = 0, int32_t value = 0);
bool pop_serial(Bytes& buffer, Bytes& out);
Bytes compact_command(int32_t counts, double gear, double kp, double kd);
MotorState compact_feedback(const Bytes& data, int address, double gear);
}
