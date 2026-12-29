#include "controller.hpp"
#include <algorithm>
#include <cmath>
#include <sstream>
#ifdef _WIN32
#include <windows.h>
#include <Xinput.h>
#endif

namespace leg {
namespace {
using Clock=std::chrono::steady_clock;
double seconds(Clock::time_point t) { return std::chrono::duration<double>(t.time_since_epoch()).count(); }
struct Pad {
    bool connected=false, stop=false, home=false;
    double lx=0,ly=0,lt=0,rt=0;
};
class Gamepad {
#ifdef _WIN32
    HMODULE library_=LoadLibraryW(L"xinput1_4.dll");
    using GetState=DWORD(WINAPI*)(DWORD,XINPUT_STATE*);
    GetState get_=nullptr;
    int slot_=-1;
    Clock::time_point next_{};
    WORD buttons_=0;
#endif
public:
    Gamepad() {
#ifdef _WIN32
        if(!library_) library_=LoadLibraryW(L"xinput9_1_0.dll");
        if(library_) get_=reinterpret_cast<GetState>(GetProcAddress(library_,"XInputGetState"));
#endif
    }
    ~Gamepad() {
#ifdef _WIN32
        if(library_) FreeLibrary(library_);
#endif
    }
    Pad poll() {
        Pad p;
#ifdef _WIN32
        if(!get_) return p;
        auto now=Clock::now();
        if(slot_<0 && now<next_) return p;
        XINPUT_STATE s{};
        if(slot_>=0 && get_(DWORD(slot_),&s)!=ERROR_SUCCESS) { slot_=-1; buttons_=0; }
        if(slot_<0) {
            next_=now+std::chrono::seconds(1);
            for(DWORD i=0;i<4;++i) if(get_(i,&s)==ERROR_SUCCESS) { slot_=int(i); break; }
        }
        if(slot_<0) return p;
        auto axis=[](SHORT v) { double a=v/(v>=0?32767.0:32768.0); return std::abs(a)<=.12?0.0:std::copysign((std::abs(a)-.12)/.88,a); };
        auto trigger=[](BYTE v) { return std::max(0.0,(v/255.0-.05)/.95); };
        p.connected=true; p.lx=axis(s.Gamepad.sThumbLX); p.ly=axis(s.Gamepad.sThumbLY);
        p.lt=trigger(s.Gamepad.bLeftTrigger); p.rt=trigger(s.Gamepad.bRightTrigger);
        p.stop=(s.Gamepad.wButtons&XINPUT_GAMEPAD_B)!=0;
        p.home=(s.Gamepad.wButtons&XINPUT_GAMEPAD_Y)!=0 && (buttons_&XINPUT_GAMEPAD_Y)==0;
        buttons_=s.Gamepad.wButtons;
#endif
        return p;
    }
};
bool same_gains(const Control& a,const Control& b) {
    return a.kp_nm_per_rad==b.kp_nm_per_rad && a.kd_nm_s_per_rad==b.kd_nm_s_per_rad &&
           a.torque_limit_nm==b.torque_limit_nm && a.watchdog_ms==b.watchdog_ms;
}
bool same_mapping(const Config& a,const Config& b) {
    if(a.geometry.hip_offset!=b.geometry.hip_offset || a.geometry.thigh!=b.geometry.thigh ||
       a.geometry.shank!=b.geometry.shank || a.geometry.knee_backward!=b.geometry.knee_backward ||
       a.knee_motor_at_hip!=b.knee_motor_at_hip || a.control.compact_can!=b.control.compact_can) return false;
    for(int i=0;i<3;++i) {
        const auto& x=a.actuators[i]; const auto& y=b.actuators[i];
        if(x.address!=y.address || x.direction!=y.direction || x.gear_ratio!=y.gear_ratio ||
           x.reference_deg!=y.reference_deg || x.zero_counts!=y.zero_counts ||
           x.min_deg!=y.min_deg || x.max_deg!=y.max_deg) return false;
    }
    return true;
}
}
Controller::Controller(const Config& cfg,std::unique_ptr<BytePort> port):port_(std::move(port)) {
    input_.config=cfg; input_.target=cfg.home(); output_.captured_config=cfg;
    thread_=std::thread(&Controller::run,this);
}
Controller::~Controller() { quit_=true; stop_=true; wake_.notify(); if(thread_.joinable()) thread_.join(); }
void Controller::set_input(const Input& input) { std::lock_guard<std::mutex> g(mutex_); input_=input; }
Snapshot Controller::snapshot() const { std::lock_guard<std::mutex> g(mutex_); return output_; }
void Controller::request(Action a) {
    std::lock_guard<std::mutex> g(mutex_);
    if(actions_.size()>=16) throw std::runtime_error("Worker command queue full.");
    actions_.push_back(a); wake_.notify();
}
void Controller::stop() { stop_=true; wake_.notify(); }
void Controller::run() {
    Transport transport(std::move(port_));
    transport.cancelled=[&]{return stop_.load()||quit_.load();};
    Gamepad gamepad;
    Snapshot s; Config active; Control lastGains;
    Input initial;
    { std::lock_guard<std::mutex> g(mutex_); initial=input_; }
    Vec goal=initial.target, q=clamp_joints(inverse(goal,initial.config.geometry).q,initial.config);
    Vec measured=q, centre=goal;
    auto last=Clock::now(), nextTx=last, patternStart=last, lastSuccess=Clock::time_point{};
    bool runningPattern=false, patternBlocked=false, feedbackTimeout=false;
    uint64_t revision=UINT64_MAX;
    std::array<int,3> failures{};
    auto publish=[&] {
        s.q=q; s.target=goal; s.measured_q=measured; s.centre=centre;
        s.connected=transport.connected(); s.bridge=transport.raw_bridge();
        std::lock_guard<std::mutex> lock(mutex_); output_=s;
    };
    auto log=[&](const std::string& text) {
        s.messages.push_back(text); if(s.messages.size()>200) s.messages.pop_front();
    };
    auto disarm=[&](const Config& cfg) {
        transport.cancelled={};
        std::string failure;
        if(transport.connected()) for(const auto& m:cfg.actuators) {
            try { transport.command(m.address,7); }
            catch(const std::exception& e) {
                failure="DISARM "+std::to_string(m.address)+" failed: "+e.what(); log(failure);
            }
        }
        if(!failure.empty()) s.error=failure+" Disarm unconfirmed; motor watchdog is the fallback.";
        transport.cancelled=[&]{return stop_.load()||quit_.load();};
        s.armed=s.streaming=false; s.actual_hz=0; runningPattern=false; patternBlocked=true;
        ++s.stop_revision; failures.fill(0);
    };
    auto readCounts=[&](const Config& cfg) {
        std::array<int32_t,3> counts{};
        for(int i=0;i<3;++i) counts[i]=transport.read_property(cfg.actuators[i].address,23);
        return counts;
    };
    auto gains=[&](const Config& cfg) {
        for(const auto& m:cfg.actuators) {
            if(!cfg.control.compact_can) {
                transport.write_property(m.address,48,int32_t(std::llround(cfg.control.kp_nm_per_rad*1e3)));
                transport.write_property(m.address,49,int32_t(std::llround(cfg.control.kd_nm_s_per_rad*1e6)));
            }
            transport.write_property(m.address,50,int32_t(std::llround(cfg.control.torque_limit_nm*1e3)));
            transport.write_property(m.address,53,cfg.control.watchdog_ms);
        }
        lastGains=cfg.control;
    };
    auto validateTargets=[&](const Config& cfg) {
        auto counts=to_counts(q,cfg);
        if(cfg.control.compact_can) for(int i=0;i<3;++i)
            compact_command(counts[i],cfg.actuators[i].gear_ratio,cfg.control.kp_nm_per_rad,cfg.control.kd_nm_s_per_rad);
        return counts;
    };
    while(!quit_) {
        auto begin=Clock::now(); double dt=std::clamp(std::chrono::duration<double>(begin-last).count(),0.0,.1); last=begin;
        Input in; std::deque<Action> commands;
        { std::lock_guard<std::mutex> g(mutex_); in=input_; commands.swap(actions_); }
        if(stop_.exchange(false)) {
            commands.clear(); disarm(s.streaming||s.armed?active:in.config);
            log("STOP: streaming stopped; disarm requested for all motors.");
        }
        try {
            in.config.validate();
            Config cfg=(s.streaming||s.armed)?active:in.config;
            if(s.streaming||s.armed) {
                if(!same_mapping(active,in.config)) throw std::runtime_error("STOP before changing geometry, mapping, limits or CAN protocol.");
                cfg.control=in.config.control;
            }
            cfg.validate();
            if(!std::isfinite(in.period)||in.period<.2||!std::isfinite(in.amplitude)||!std::isfinite(in.lift)||
               !std::isfinite(in.gamepad_speed)||in.gamepad_speed<0 ||
               !std::all_of(in.target.begin(),in.target.end(),[](double x){return std::isfinite(x);}) ||
               !std::all_of(in.manual_q.begin(),in.manual_q.end(),[](double x){return std::isfinite(x);}))
                throw std::runtime_error("Invalid motion input.");
            if(in.revision!=revision) {
                revision=in.revision;
                if(in.joint_mode) { q=clamp_joints(in.manual_q,cfg); goal=forward(q,cfg.geometry).foot; }
                else goal=in.target;
                centre=goal;
            }
            auto pad=in.gamepad?gamepad.poll():Pad{};
            s.gamepad_connected=pad.connected;
            if(pad.stop) { disarm(cfg); commands.clear(); log("Gamepad STOP."); }
            if(pad.home) { goal=cfg.home(); centre=goal; }
            if(in.gamepad && pad.connected) {
                Vec delta{pad.ly*in.gamepad_speed*dt,-pad.lx*in.gamepad_speed*dt,(pad.lt-pad.rt)*in.gamepad_speed*dt};
                Vec candidate=add(in.pattern_running?centre:goal,delta);
                auto ik=inverse(candidate,cfg.geometry);
                if(ik.reachable && within_limits(ik.q,cfg)) {
                    if(in.pattern_running) centre=candidate; else goal=candidate;
                }
            }
            if(!in.pattern_running) patternBlocked=false;
            if(in.pattern_running && !patternBlocked && !runningPattern) { centre=goal; patternStart=begin; runningPattern=true; }
            if(!in.pattern_running) runningPattern=false;
            if(runningPattern) goal=add(centre,pattern(in.pattern_kind,seconds(begin)-seconds(patternStart),in.period,in.amplitude,in.lift));
            auto ik=inverse(goal,cfg.geometry); q=clamp_joints(ik.q,cfg);
            s.reachable=ik.reachable && norm(subtract(q,ik.q))<1e-8;
            for(Action action:commands) {
                if(stop_||quit_) throw Cancelled();
                s.error.clear();
                s.busy=true; publish();
                if(action==Action::RefreshPorts) s.ports=available_ports();
                if(action==Action::Connect) {
                    if(s.streaming||s.armed) throw std::runtime_error("Stop/disarm before connecting.");
                    transport.connect(cfg.port,cfg.baud); s.feedback_time.fill(0);
                    log(transport.raw_bridge()?"Connected: generic CAN bridge v2.":"Connected: direct legacy USB.");
                    for(const auto& m:cfg.actuators) {
                        try { log("Node "+std::to_string(m.address)+" ping "+std::to_string(transport.ping(m.address))+" ms"); }
                        catch(const Timeout& e) { log("Node "+std::to_string(m.address)+": "+e.what()); }
                    }
                }
                if(action==Action::Disconnect) { disarm(cfg); transport.disconnect(); log("Disconnected."); }
                if(action==Action::Home) { goal=cfg.home(); centre=goal; q=clamp_joints(inverse(goal,cfg.geometry).q,cfg); }
                if(action==Action::SyncPose || action==Action::CaptureZero) {
                    if(s.armed||s.streaming) throw std::runtime_error("Stop/disarm before changing the reference.");
                    if(!transport.connected()) throw std::runtime_error("Connect hardware to read encoders.");
                    auto counts=readCounts(cfg);
                    if(action==Action::SyncPose) {
                        auto pose=from_counts(counts,cfg);
                        if(!within_limits(pose,cfg)) throw std::runtime_error("Measured pose exceeds configured joint limits.");
                        q=pose; goal=forward(q,cfg.geometry).foot; centre=goal;
                    } else {
                        auto angles=joint_to_actuator(q,cfg.knee_motor_at_hip);
                        for(int i=0;i<3;++i) { cfg.actuators[i].zero_counts=counts[i]; cfg.actuators[i].reference_deg=degrees(angles[i]); }
                        s.captured_config=cfg; ++s.mapping_revision; log("Encoder zero/reference captured; save configuration.");
                    }
                }
                if(action==Action::Arm || action==Action::Stream) {
                    if(s.streaming||s.armed) throw std::runtime_error("Already streaming; use STOP first.");
                    if(cfg.control.compact_can && transport.connected()&&!transport.raw_bridge())
                        throw std::runtime_error("Compact mode requires the generic CAN bridge v2.");
                    validateTargets(cfg);
                    if(transport.connected() && action==Action::Arm) {
                        auto pose=from_counts(readCounts(cfg),cfg);
                        double difference=0;
                        for(int i=0;i<3;++i) difference=std::max(difference,std::abs(degrees(pose[i]-q[i])));
                        if(difference>10) throw std::runtime_error("ARM refused: measured/commanded pose differs by >10 degrees. Use measured pose, then ARM.");
                        for(const auto& m:cfg.actuators) {
                            int error=transport.read_property(m.address,59,true);
                            if(error) throw std::runtime_error("Motor "+std::to_string(m.address)+" error "+std::to_string(error));
                        }
                        gains(cfg);
                        for(const auto& m:cfg.actuators) transport.write_property(m.address,4,7);
                        s.armed=true; // Ensures partial arm failures are followed by disarm attempts.
                        active=cfg;
                        for(const auto& m:cfg.actuators) {
                            transport.command(m.address,6);
                            if(transport.read_property(m.address,60,true)!=1) throw std::runtime_error("Driver refused to arm.");
                        }
                    } else if(action==Action::Arm) s.armed=true;
                    active=cfg; lastGains=cfg.control; failures.fill(0);
                    s.streaming=true; nextTx=Clock::now(); lastSuccess={};
                    s.feedback_time.fill(0); feedbackTimeout=false;
                    log(transport.connected()?"Streaming started.":"Simulation streaming started (no hardware).");
                }
                s.busy=false;
            }
            if(s.streaming && Clock::now()>=nextTx) {
                auto cycleStart=Clock::now();
                auto counts=validateTargets(cfg);
                bool complete=true;
                if(transport.connected()) {
                    if(!same_gains(cfg.control,lastGains)) gains(cfg);
                    for(int i=0;i<3;++i) {
                        if(stop_||quit_) throw Cancelled();
                        try {
                            s.motors[i]=transport.update(cfg.actuators[i],counts[i],cfg.control); failures[i]=0;
                            s.feedback_time[i]=seconds(Clock::now());
                            if(s.motors[i].status==3) throw std::runtime_error("Motor watchdog disarmed node "+std::to_string(cfg.actuators[i].address));
                        } catch(const Timeout& e) {
                            complete=false;
                            if(!feedbackTimeout) log("Node "+std::to_string(cfg.actuators[i].address)+": "+e.what());
                            feedbackTimeout=true; s.error="Feedback timeout; displayed samples may be stale.";
                            if(++failures[i]>=5) throw;
                        }
                    }
                    auto measuredCounts=to_counts(measured,cfg);
                    for(int i=0;i<3;++i) if(s.feedback_time[i]>0) measuredCounts[i]=s.motors[i].counts;
                    measured=from_counts(measuredCounts,cfg);
                } else {
                    double simDt=lastSuccess.time_since_epoch().count()?seconds(cycleStart)-seconds(lastSuccess):1/cfg.control.stream_rate_hz;
                    for(int i=0;i<3;++i) measured[i]+=(q[i]-measured[i])*(1-std::exp(-simDt/.08));
                    auto simCounts=to_counts(measured,cfg); auto torques=actuator_torques(q,cfg);
                    for(int i=0;i<3;++i) s.motors[i]={simCounts[i],torques[i],0,s.armed?1:0};
                    s.feedback_time.fill(seconds(Clock::now()));
                }
                auto end=Clock::now();
                s.cycle_ms=std::chrono::duration<double,std::milli>(end-cycleStart).count();
                if(complete) {
                    ++s.completed_cycles;
                    if(feedbackTimeout) { log("Feedback recovered."); s.error.clear(); feedbackTimeout=false; }
                    if(lastSuccess.time_since_epoch().count()) s.actual_hz=1/std::chrono::duration<double>(end-lastSuccess).count();
                    lastSuccess=end; s.sample_time=seconds(end);
                }
                auto period=std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1/cfg.control.stream_rate_hz));
                nextTx+=period;
                if(nextTx<end) { ++s.missed_deadlines; nextTx=end+period; }
            }
        } catch(const std::exception& e) {
            std::string error=e.what();
            if(s.error!=error) log(error);
            s.error=error;
            if(s.armed||s.streaming) disarm(active);
            s.busy=false;
        }
        s.worker_ms=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();
        publish();
        auto delay=std::chrono::duration_cast<Clock::duration>(std::chrono::milliseconds(2));
        if(s.streaming) delay=std::min(delay,nextTx-Clock::now());
        try { wake_.wait_for(delay); }
        catch(const std::exception& e) {
            if(s.armed||s.streaming) disarm(active);
            s.error=e.what(); log(s.error); transport.disconnect(); publish();
            return;
        }
    }
    if(s.armed||s.streaming) disarm(active);
    transport.disconnect();
}
}
