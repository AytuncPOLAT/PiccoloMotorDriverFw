#include "rig.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <set>
#include <stdexcept>
#ifdef _WIN32
#include <windows.h>
#endif

namespace leg {
using nlohmann::json;
double radians(double d) { return d * pi / 180; }
double degrees(double r) { return r * 180 / pi; }
Vec add(Vec a, Vec b) { for (int i = 0; i < 3; ++i) a[i] += b[i]; return a; }
Vec subtract(Vec a, Vec b) { return add(a, scale(b, -1)); }
Vec scale(Vec a, double s) { for (auto& v : a) v *= s; return a; }
double norm(Vec a) { return std::sqrt(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]); }
static Vec rx(Vec v, double q) { return {v[0], std::cos(q)*v[1]-std::sin(q)*v[2], std::sin(q)*v[1]+std::cos(q)*v[2]}; }
Config::Config() {
    actuators[0].address = 1; actuators[0].min_deg = -35; actuators[0].max_deg = 35;
    actuators[1].address = 2;
    actuators[2].address = 3; actuators[2].min_deg = -160; actuators[2].max_deg = -10;
}
static void require(bool b, const char* message) { if (!b) throw std::runtime_error(message); }
static bool positive(double v) { return std::isfinite(v) && v > 0; }
void Config::validate() const {
    require(std::isfinite(geometry.hip_offset) && positive(geometry.thigh) && positive(geometry.shank),
            "Link lengths must be finite and positive.");
    require(positive(motor_diameter) && positive(motor_height) && positive(motor_peak_torque), "Invalid motor body.");
    require(baud > 0, "Invalid baud rate.");
    std::set<int> addresses;
    for (const auto& a : actuators) {
        require(a.address >= 0 && a.address <= 255 && a.address != 254 && addresses.insert(a.address).second,
                "Use three unique motor addresses 0..255, excluding host address 254.");
        require((a.direction == 1 || a.direction == -1) && positive(a.gear_ratio) &&
                std::floor(a.gear_ratio * 16384) == a.gear_ratio * 16384 &&
                a.gear_ratio * 16384 <= std::numeric_limits<int32_t>::max(), "Invalid direction or gearbox ratio.");
        require(std::isfinite(a.reference_deg) && std::isfinite(a.min_deg) && std::isfinite(a.max_deg) &&
                a.min_deg < a.max_deg, "Invalid joint limits or reference angle.");
    }
    const auto& c = control;
    require(std::isfinite(c.stream_rate_hz) && c.stream_rate_hz >= 1 && c.stream_rate_hz <= 1000, "Stream rate must be 1..1000 Hz.");
    require(std::isfinite(c.kp_nm_per_rad) && c.kp_nm_per_rad >= 0 && c.kp_nm_per_rad <= 500 &&
            std::isfinite(c.kd_nm_s_per_rad) && c.kd_nm_s_per_rad >= 0 && c.kd_nm_s_per_rad <= 5, "Kp must be 0..500; Kd 0..5.");
    require(positive(c.torque_limit_nm) && c.torque_limit_nm <= 18 && c.watchdog_ms >= 20 &&
            c.watchdog_ms <= 5000 && std::isfinite(c.foot_load_n), "Use torque limit (0,18] Nm and watchdog 20..5000 ms.");
}
Vec Config::home() const { return {0, geometry.hip_offset, -.75*(geometry.thigh+geometry.shank)}; }
Pose forward(Vec q, const Geometry& g) {
    Vec h{0,g.hip_offset,0};
    Vec k = add(h, {-g.thigh*std::sin(q[1]),0,-g.thigh*std::cos(q[1])});
    Vec f = add(k, {-g.shank*std::sin(q[1]+q[2]),0,-g.shank*std::cos(q[1]+q[2])});
    return {rx(h,q[0]),rx(k,q[0]),rx(f,q[0])};
}
Ik inverse(Vec t, const Geometry& g) {
    bool reachable = true;
    double yz = t[1]*t[1]+t[2]*t[2], d = g.hip_offset;
    if (yz < d*d+1e-9) { yz = d*d+1e-6; reachable = false; }
    double z = -std::sqrt(yz-d*d);
    double q1 = t[1]*t[1]+t[2]*t[2] > 1e-12 ? std::atan2(t[2],t[1])-std::atan2(z,d) : 0;
    q1 = std::atan2(std::sin(q1),std::cos(q1));
    double u = -t[0], v = -z, distance = std::hypot(u,v);
    double lo = std::abs(g.thigh-g.shank)+1e-6, hi = g.thigh+g.shank-1e-6;
    if (distance < lo || distance > hi) {
        reachable = false;
        if (distance > 1e-9) { double s = std::clamp(distance,lo,hi)/distance; u *= s; v *= s; }
        else { u = 0; v = lo; }
    }
    double c = (u*u+v*v-g.thigh*g.thigh-g.shank*g.shank)/(2*g.thigh*g.shank);
    double q3 = std::acos(std::clamp(c,-1.0,1.0))*(g.knee_backward ? -1 : 1);
    Vec q{q1,std::atan2(u,v)-std::atan2(g.shank*std::sin(q3),g.thigh+g.shank*std::cos(q3)),q3};
    Vec foot = forward(q,g).foot;
    return {q,foot,reachable && norm(subtract(t,foot)) <= 1e-3};
}
Vec joint_to_actuator(Vec q, bool coupled) { if (coupled) q[2] += q[1]; return q; }
Vec actuator_to_joint(Vec a, bool coupled) { if (coupled) a[2] -= a[1]; return a; }
Vec clamp_joints(Vec q, const Config& cfg) {
    for (int i = 0; i < 3; ++i) q[i] = std::clamp(q[i],radians(cfg.actuators[i].min_deg),radians(cfg.actuators[i].max_deg));
    return q;
}
bool within_limits(Vec q, const Config& cfg) { return norm(subtract(q,clamp_joints(q,cfg))) < 1e-8; }
std::array<int32_t,3> to_counts(Vec q, const Config& cfg) {
    auto a = joint_to_actuator(q,cfg.knee_motor_at_hip);
    std::array<int32_t,3> result{};
    for (int i = 0; i < 3; ++i) {
        const auto& m = cfg.actuators[i];
        double value = m.zero_counts + m.direction*m.gear_ratio*(a[i]-radians(m.reference_deg))*16384/(2*pi);
        require(std::isfinite(value) && value >= INT32_MIN && value <= INT32_MAX, "Encoder target exceeds int32 range.");
        result[i] = static_cast<int32_t>(std::llround(value));
    }
    return result;
}
Vec from_counts(std::array<int32_t,3> counts, const Config& cfg) {
    Vec a{};
    for (int i = 0; i < 3; ++i) {
        const auto& m = cfg.actuators[i];
        a[i] = radians(m.reference_deg)+(double(counts[i])-m.zero_counts)*2*pi/(16384*m.gear_ratio*m.direction);
    }
    return actuator_to_joint(a,cfg.knee_motor_at_hip);
}
Vec actuator_torques(Vec q, const Config& cfg) {
    Vec tau{};
    for (int i = 0; i < 3; ++i) {
        auto p=q, m=q; p[i]+=1e-6; m[i]-=1e-6;
        tau[i]=(forward(p,cfg.geometry).foot[2]-forward(m,cfg.geometry).foot[2])*cfg.control.foot_load_n/.002;
    }
    if (cfg.knee_motor_at_hip) tau[1] -= tau[2];
    return tau;
}
Vec pattern(int kind, double t, double period, double amplitude, double lift) {
    double phase=std::fmod(std::max(t,0.0)/std::max(period,.2),1.0), w=2*pi*phase;
    if (kind==2) return {amplitude*std::cos(w),0,amplitude*std::sin(w)};
    if (kind==3) return {0,0,amplitude*std::sin(w)};
    if (kind==4) return {0,amplitude*std::sin(w),0};
    if (kind==1) {
        if (phase<.6) return {amplitude*(.5-phase/.6),0,0};
        double s=(phase-.6)/.4;
        return {amplitude*(-.5+(1-std::cos(pi*s))/2),0,lift*std::sin(pi*s)};
    }
    return {0,0,0};
}
Config load_config(const std::string& path) {
    std::ifstream file(std::filesystem::u8path(path));
    if (!file) throw std::runtime_error("Cannot open configuration: "+path);
    json j; file >> j; Config c;
    const auto g=j.value("geometry",json::object()), m=j.value("motor",json::object()), t=j.value("control",json::object());
    c.geometry={g.value("hip_offset",0.0),g.value("thigh",150.0),g.value("shank",150.0),g.value("knee_backward",true)};
    c.knee_motor_at_hip=j.value("knee_motor_at_hip",true);
    c.motor_diameter=m.value("diameter",71.0); c.motor_height=m.value("height",60.0); c.motor_peak_torque=m.value("peak_torque_nm",3.5);
    c.control={t.value("compact_can",false),t.value("stream_rate_hz",50.0),t.value("kp_nm_per_rad",15.0),
        t.value("kd_nm_s_per_rad",.4),t.value("torque_limit_nm",3.0),t.value("foot_load_n",25.0),t.value("watchdog_ms",200)};
    c.port=j.value("port",std::string{}); c.baud=j.value("baud",115200);
    if (j.contains("actuators")) {
        require(j["actuators"].is_array() && j["actuators"].size()<=3,"Expected up to three actuator mappings.");
        for (size_t i=0;i<j["actuators"].size();++i) {
            auto& a=c.actuators[i]; const auto& v=j["actuators"][i];
            a.address=v.value("address",a.address); a.direction=v.value("direction",a.direction);
            a.gear_ratio=v.value("gear_ratio",a.gear_ratio); a.reference_deg=v.value("reference_deg",a.reference_deg);
            a.zero_counts=v.value("zero_counts",a.zero_counts); a.min_deg=v.value("min_deg",a.min_deg); a.max_deg=v.value("max_deg",a.max_deg);
        }
    }
    c.validate(); return c;
}
void save_config(const std::string& path, const Config& c) {
    c.validate();
    json j={{"geometry",{{"hip_offset",c.geometry.hip_offset},{"thigh",c.geometry.thigh},{"shank",c.geometry.shank},{"knee_backward",c.geometry.knee_backward}}},
        {"knee_motor_at_hip",c.knee_motor_at_hip},
        {"motor",{{"diameter",c.motor_diameter},{"height",c.motor_height},{"peak_torque_nm",c.motor_peak_torque}}},
        {"control",{{"compact_can",c.control.compact_can},{"stream_rate_hz",c.control.stream_rate_hz},{"kp_nm_per_rad",c.control.kp_nm_per_rad},
            {"kd_nm_s_per_rad",c.control.kd_nm_s_per_rad},{"torque_limit_nm",c.control.torque_limit_nm},{"watchdog_ms",c.control.watchdog_ms},{"foot_load_n",c.control.foot_load_n}}},
        {"port",c.port},{"baud",c.baud},{"actuators",json::array()}};
    for (const auto& a:c.actuators) j["actuators"].push_back({{"address",a.address},{"direction",a.direction},{"gear_ratio",a.gear_ratio},
        {"reference_deg",a.reference_deg},{"zero_counts",a.zero_counts},{"min_deg",a.min_deg},{"max_deg",a.max_deg}});
    auto destination=std::filesystem::u8path(path), temporary=destination; temporary += ".tmp";
    { std::ofstream file(temporary); file.exceptions(std::ios::failbit|std::ios::badbit); file << j.dump(2) << '\n'; file.close(); }
#ifdef _WIN32
    if (!MoveFileExW(temporary.c_str(),destination.c_str(),MOVEFILE_REPLACE_EXISTING|MOVEFILE_WRITE_THROUGH))
        throw std::runtime_error("Cannot replace configuration file.");
#else
    std::filesystem::rename(temporary,destination);
#endif
}
}
