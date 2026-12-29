#pragma once
#include "transport.hpp"
#include <atomic>
#include <mutex>
#include <thread>

namespace leg {
enum class Action { RefreshPorts, Connect, Disconnect, Arm, Stream, SyncPose, CaptureZero, Home };
struct Input {
    Config config;
    Vec target{0,0,-225};
    Vec manual_q{};
    bool joint_mode = false, pattern_running = false, gamepad = false;
    int pattern_kind = 0;
    double period = 1.5, amplitude = 40, lift = 40, gamepad_speed = 80;
    uint64_t revision = 0;
};
struct Snapshot {
    bool connected = false, bridge = false, armed = false, streaming = false, busy = false, reachable = true;
    bool gamepad_connected = false;
    Vec q{}, measured_q{}, target{0,0,-225}, centre{0,0,-225};
    std::array<MotorState,3> motors{};
    std::array<double,3> feedback_time{};
    double sample_time = 0, cycle_ms = 0, actual_hz = 0, worker_ms = 0;
    uint64_t missed_deadlines = 0, mapping_revision = 0, stop_revision = 0, completed_cycles = 0;
    Config captured_config;
    std::vector<std::string> ports;
    std::deque<std::string> messages;
    std::string error;
};
class Controller {
public:
    explicit Controller(const Config& cfg, std::unique_ptr<BytePort> port = native_port());
    ~Controller();
    void set_input(const Input& input);
    Snapshot snapshot() const;
    void request(Action action);
    void stop();
private:
    mutable std::mutex mutex_;
    WakeTimer wake_;
    Input input_;
    Snapshot output_;
    std::deque<Action> actions_;
    std::atomic<bool> quit_{false}, stop_{false};
    std::unique_ptr<BytePort> port_;
    std::thread thread_;
    void run();
};
}
