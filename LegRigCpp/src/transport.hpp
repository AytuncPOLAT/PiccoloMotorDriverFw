#pragma once
#include "protocol.hpp"
#include "timing.hpp"
#include <chrono>
#include <functional>
#include <memory>
#include <stdexcept>
namespace leg {
struct Timeout : std::runtime_error { using std::runtime_error::runtime_error; };
struct Cancelled : std::runtime_error { Cancelled() : std::runtime_error("Operation cancelled by STOP.") {} };
class BytePort {
public:
    virtual ~BytePort() = default;
    virtual void open(const std::string& port, int baud) = 0;
    virtual void close() noexcept = 0;
    virtual void write(const Bytes& data) = 0;
    virtual Bytes read() = 0;
};
std::unique_ptr<BytePort> native_port();
std::vector<std::string> available_ports();
class Transport {
public:
    explicit Transport(std::unique_ptr<BytePort> port = native_port());
    ~Transport();
    void connect(const std::string& name, int baud);
    void disconnect() noexcept;
    bool connected() const { return connected_; }
    bool raw_bridge() const { return raw_; }
    std::function<bool()> cancelled;
    int32_t read_property(int address, uint8_t prop, bool realtime = false, int timeout_ms = 200);
    void write_property(int address, uint8_t prop, int32_t value);
    void command(int address, uint8_t command, int32_t value = 0);
    double ping(int address);
    MotorState update(const Actuator& motor, int32_t counts, const Control& control);
private:
    using Clock = std::chrono::steady_clock;
    std::unique_ptr<BytePort> port_;
    WakeTimer wait_;
    bool connected_ = false, raw_ = false;
    uint16_t sequence_ = 0;
    Bytes input_;
    std::deque<CanFrame> received_;
    std::array<Clock::time_point,256> status_time_{};
    std::array<int,256> status_{};
    uint16_t next_sequence();
    std::vector<Packet> pump();
    Packet raw_request(uint8_t kind, const Bytes& data = {}, int timeout_ms = 200);
    void send_can(uint32_t id, const Bytes& data);
    CanFrame receive_can(const std::function<bool(const CanFrame&)>& match, int timeout_ms);
    void send_motor(int address, uint8_t command, uint8_t property, int32_t value);
    Bytes receive_motor(const std::function<bool(const Bytes&)>& match, int timeout_ms);
    void discard_motor_replies();
    void check_cancel() const;
};
}
