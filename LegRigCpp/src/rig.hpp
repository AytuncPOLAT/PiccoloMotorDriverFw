#pragma once
#include <array>
#include <cstdint>
#include <string>

namespace leg {
constexpr double pi = 3.14159265358979323846;
using Vec = std::array<double, 3>;
double radians(double degrees);
double degrees(double radians);
Vec add(Vec a, Vec b);
Vec subtract(Vec a, Vec b);
Vec scale(Vec a, double s);
double norm(Vec a);
struct Geometry { double hip_offset = 0, thigh = 150, shank = 150; bool knee_backward = true; };
struct Actuator {
    int address = 1, direction = 1;
    double gear_ratio = 16, reference_deg = 0;
    int32_t zero_counts = 0;
    double min_deg = -90, max_deg = 90;
};
struct Control {
    bool compact_can = false;
    double stream_rate_hz = 50, kp_nm_per_rad = 15, kd_nm_s_per_rad = .4;
    double torque_limit_nm = 3, foot_load_n = 25;
    int watchdog_ms = 200;
};
struct Config {
    Geometry geometry;
    bool knee_motor_at_hip = true;
    double motor_diameter = 71, motor_height = 60, motor_peak_torque = 3.5;
    std::array<Actuator, 3> actuators;
    Control control;
    std::string port;
    int baud = 115200;
    Config();
    void validate() const;
    Vec home() const;
};
struct Pose { Vec hip_plane, knee, foot; };
struct Ik { Vec q, foot; bool reachable; };
Pose forward(Vec q, const Geometry& g);
Ik inverse(Vec target, const Geometry& g);
Vec joint_to_actuator(Vec q, bool coupled);
Vec actuator_to_joint(Vec a, bool coupled);
Vec clamp_joints(Vec q, const Config& cfg);
bool within_limits(Vec q, const Config& cfg);
std::array<int32_t, 3> to_counts(Vec q, const Config& cfg);
Vec from_counts(std::array<int32_t, 3> counts, const Config& cfg);
Vec actuator_torques(Vec q, const Config& cfg);
Vec pattern(int kind, double time, double period, double amplitude, double lift);
Config load_config(const std::string& path);
void save_config(const std::string& path, const Config& cfg);
}
