#include "controller.hpp"
#include <cmath>
#include <filesystem>
#include <iostream>
#include <thread>

using namespace leg;
static void check(bool b,const char* message) {if(!b) throw std::runtime_error(message);}
template<typename F> static void rejects(F f,const char* message) {bool failed=false;try{f();}catch(const std::runtime_error&){failed=true;}check(failed,message);}
class FakePort final : public BytePort {
public:
    Bytes rx;
    std::vector<Bytes> writes;
    bool opened=false,raw=true,drop_tx=false,bridge_fault=false;
    std::chrono::microseconds response_delay{0};
    std::chrono::steady_clock::time_point ready_at{};
    void open(const std::string&,int) override {opened=true;}
    void close() noexcept override {opened=false;rx.clear();}
    void write(const Bytes& data) override {
        ready_at=std::chrono::steady_clock::now()+response_delay;
        writes.push_back(data);
        if(data.size()==16 && data[0]==0xc9) {
            if(!raw) return;
            Bytes reply=data;reply[6]=2;reply[7]=0;reply[8]=64;reply[9]=8;
            reply[14]=0;reply[15]=0;auto crc=crc16(reply.data(),14);reply[14]=uint8_t(crc);reply[15]=uint8_t(crc>>8);
            rx.insert(rx.end(),reply.begin(),reply.end());return;
        }
        Bytes buffer=data;Packet packet{};
        if(pop_packet(buffer,packet)) {
            if(packet.kind==0) {
                Bytes caps{2,0,64,8,63,0,80,0};put32(caps,1000000);put32(caps,10000000);
                append(raw_packet(0,packet.sequence,caps));
            } else if(packet.kind==0x20) {
                if(drop_tx) return;
                if(bridge_fault) {append(raw_packet(0x7f,packet.sequence,{12}));return;}
                check(packet.data.size()>=6,"TX CAN packet");
                auto id=get32(packet.data.data());Bytes bytes(packet.data.begin()+6,packet.data.end());
                if(id>=1 && id<=3 && bytes.size()==8) {
                    check(bytes[0]==254&&bytes[3]==1,"Host routing belongs in transport");
                    uint8_t cmd=bytes[2]==0?1:bytes[2];
                    Bytes feedback;put32(feedback,254);feedback.push_back(0);feedback.push_back(8);
                    feedback.insert(feedback.end(),{uint8_t(id),bytes[1],cmd,2});put32(feedback,bytes[1]==59?0:bytes[1]==56?1:42);
                    append(raw_packet(0x21,0,feedback));
                } else if(id>=0x101 && id<=0x103 && bytes.size()==8) {
                    Bytes feedback;put32(feedback,id+0x100);feedback.insert(feedback.end(),{0,6,uint8_t(id-0x100),0x40,0,0x55,0x5a,0xaa});
                    append(raw_packet(0x21,0,feedback));
                }
                append(raw_packet(0x22,packet.sequence));
            } else append(raw_packet(packet.kind,packet.sequence));
        } else if(!raw && data.size()==11) {
            auto reply=serial_frame(data[0],data[3]==0?1:data[3],data[2],42);append(reply);
        }
    }
    void append(const Bytes& b) {rx.insert(rx.end(),b.begin(),b.end());}
    Bytes read() override {
        if(std::chrono::steady_clock::now()<ready_at) return {};
        auto result=rx;rx.clear();return result;
    }
};
static void test_math_config() {
    Config c;c.validate();
    for(double d:{-40.,0.,60.}) for(bool backwards:{false,true}) {
        Geometry g;g.hip_offset=d;g.knee_backward=backwards;
        for(Vec q:{Vec{.1,.3,backwards?-1.0:1.0},Vec{-.3,.5,backwards?-1.3:1.3}}) {
            auto p=forward(q,g);auto ik=inverse(p.foot,g);
            check(ik.reachable&&norm(subtract(q,ik.q))<1e-6,"IK/FK round trip");
        }
    }
    check(!inverse({0,0,-800},c.geometry).reachable,"Unreachable target");
    auto p=joint_to_actuator({.1,.3,-1},true);
    check(norm(subtract(actuator_to_joint(p,true),{.1,.3,-1}))<1e-9,"Coupled knee mapping");
    c.actuators[0].direction=-1;c.actuators[1].zero_counts=-4321;c.actuators[2].reference_deg=17;
    Vec q{.1,.3,-1};check(norm(subtract(from_counts(to_counts(q,c),c),q))<1e-4,"Encoder mapping");
    auto path=std::filesystem::temp_directory_path()/("piccolo-leg-test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count())+".json");
    save_config(path.u8string(),c);auto loaded=load_config(path.u8string());std::filesystem::remove(path);
    check(loaded.actuators[1].zero_counts==-4321&&loaded.actuators[0].direction==-1,"Python-compatible configuration round trip");
    c.actuators[1].address=c.actuators[0].address;rejects([&]{c.validate();},"Duplicate addresses rejected");
    check(norm(subtract(pattern(1,0,1,40,20),{20,0,0}))<1e-9,"Step trajectory starts at forward stance");
}
static void test_codec_transport() {
    const uint8_t text[]={'1','2','3','4','5','6','7','8','9'};
    check(crc16(text,9)==0x31c3,"Firmware CRC vector");
    for(int raw=0;raw<65536;++raw) {
        auto command=compact_command((raw-32768)*4,16,15,.4);
        check(((command[0]<<8)|command[1])==raw,"Exhaustive compact position encoding");
    }
    rejects([]{compact_command(131072,16,15,.4);},"Compact must reject turn overflow");
    rejects([]{compact_command(0,16,501,.4);},"Compact must reject invalid gains");
    auto feedback=compact_feedback({2,0x40,0,0x55,0x5a,0xaa},2,16);
    check(feedback.counts==-65536&&std::abs(feedback.torque-6)<1e-9,"Firmware feedback vector");
    Bytes good=raw_packet(0x22,7),bad=good;bad.back()^=0xff;
    Bytes stream{0,1,2};stream.insert(stream.end(),bad.begin(),bad.end());stream.insert(stream.end(),good.begin(),good.begin()+4);
    Packet packet{};check(!pop_packet(stream,packet),"Partial packet preserved");
    stream.insert(stream.end(),good.begin()+4,good.end());check(pop_packet(stream,packet)&&packet.sequence==7,"CRC resynchronization");
    auto owned=std::make_unique<FakePort>();auto* fake=owned.get();Transport transport(std::move(owned));
    transport.connect("FAKE",115200);check(transport.raw_bridge(),"Bridge discovery");
    check(transport.read_property(2,23)==42,"Raw CAN register response arriving before TX completion");
    check(transport.ping(2)>=0,"Raw bridge ping");
    fake->bridge_fault=true;
    rejects([&]{transport.read_property(2,23);},"Bridge controller faults surface explicitly");
    fake->bridge_fault=false;fake->drop_tx=true;
    bool uncertain=false;
    try {transport.read_property(2,23);}catch(const Timeout&){throw std::runtime_error("Uncertain TX must not be a retryable motor timeout");}
    catch(const std::runtime_error&){uncertain=true;}
    check(uncertain,"Missing TX completion fails closed");fake->drop_tx=false;
    Control compact;compact.compact_can=true;Actuator motor;motor.address=2;
    auto sample=transport.update(motor,-65536,compact);
    check(sample.counts==-65536&&sample.status==1&&std::abs(sample.torque-6)<1e-9,"Compact exchange includes actual status/error polling");
    transport.cancelled=[] {return true;};
    rejects([&]{transport.read_property(2,23);},"STOP cancels reads");
    transport.disconnect();check(!fake->opened,"Port closes on disconnect");
    auto direct=std::make_unique<FakePort>();direct->raw=false;Transport usb(std::move(direct));
    usb.connect("FAKE",115200);check(!usb.raw_bridge()&&usb.read_property(2,23)==42,"Direct motor USB preserved");
}
static void test_worker_simulation() {
    Config cfg;cfg.control.stream_rate_hz=100;
    Controller worker(cfg);Input input;input.config=cfg;input.target=cfg.home();
    input.pattern_running=true;input.pattern_kind=4;input.amplitude=10;
    worker.set_input(input);worker.request(Action::Stream);
    Snapshot s;
    for(int i=0;i<100;++i) {std::this_thread::sleep_for(std::chrono::milliseconds(5));s=worker.snapshot();if(s.sample_time>0)break;}
    check(s.streaming&&!s.connected&&s.sample_time>0,"Worker streams in simulation independently of UI");
    worker.stop();
    for(int i=0;i<100;++i) {std::this_thread::sleep_for(std::chrono::milliseconds(5));s=worker.snapshot();if(!s.streaming)break;}
    check(!s.streaming&&!s.armed,"STOP ends streaming without UI work");
    Vec stopped=s.target;
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    check(norm(subtract(worker.snapshot().target,stopped))<1e-8,"STOP latches trajectory off even when UI input is unchanged");
    input.pattern_running=false;worker.set_input(input);worker.request(Action::Stream);
    for(int i=0;i<100&&!worker.snapshot().streaming;++i) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    check(worker.snapshot().streaming,"Simulation can restart explicitly after STOP");
    input.config.actuators[0].address=4;worker.set_input(input);
    for(int i=0;i<100&&worker.snapshot().streaming;++i) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    s=worker.snapshot();
    check(!s.streaming&&!s.error.empty(),"Unsafe live mapping edits stop streaming and leave a visible error");
}
static void test_delayed_serial_timing() {
    auto port=std::make_unique<FakePort>();port->response_delay=std::chrono::microseconds(500);
    Transport transport(std::move(port));transport.connect("FAKE",115200);
    Config cfg;cfg.control.compact_can=true;
    auto cycle=[&] {for(const auto& motor:cfg.actuators) transport.update(motor,0,cfg.control);};
    cycle();
    auto begin=std::chrono::steady_clock::now();
    for(int i=0;i<30;++i) cycle();
    double mean=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count()/30;
    std::cout<<"Three-node compact cycle, 0.5 ms fake responses: "<<mean<<" ms mean.\n";
    check(mean<10,"Delayed serial responses must not incur Windows coarse-sleep latency");
    auto port2=std::make_unique<FakePort>();port2->response_delay=std::chrono::microseconds(500);
    cfg.port="FAKE";cfg.control.stream_rate_hz=100;
    Controller worker(cfg,std::move(port2));Input input;input.config=cfg;input.target=cfg.home();worker.set_input(input);
    worker.request(Action::Connect);worker.request(Action::Stream);
    for(int i=0;i<200 && worker.snapshot().completed_cycles<3;++i) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    auto first=worker.snapshot();begin=std::chrono::steady_clock::now();
    std::this_thread::sleep_for(std::chrono::seconds(1));
    auto last=worker.snapshot();
    double hz=(last.completed_cycles-first.completed_cycles)/std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();
    worker.stop();
    std::cout<<"100 Hz worker with three delayed compact nodes: "<<hz<<" Hz achieved.\n";
    check(last.error.empty()&&last.streaming&&hz>=80&&hz<=120,"Worker must sustain requested refresh independently of the UI");
}
static void test_arm_guard() {
    Config cfg;cfg.port="FAKE";
    auto port=std::make_unique<FakePort>();auto* fake=port.get();
    Controller worker(cfg,std::move(port));Input input;input.config=cfg;input.target=cfg.home();worker.set_input(input);
    check(!worker.snapshot().connected,"Launch never auto-connects");
    worker.request(Action::Connect);
    for(int i=0;i<200&&!worker.snapshot().connected;++i) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    check(worker.snapshot().connected,"Worker connects asynchronously");
    worker.request(Action::Arm);
    Snapshot s;
    for(int i=0;i<200;++i) {s=worker.snapshot();if(!s.error.empty()) break;std::this_thread::sleep_for(std::chrono::milliseconds(5));}
    check(!s.armed&&!s.streaming&&s.error.find("ARM refused")!=std::string::npos,"Arm rejects a pose jump before enabling motors");
    for(auto bytes:fake->writes) {
        Packet p{};
        if(pop_packet(bytes,p)&&p.kind==0x20) check(p.data[8]!=6,"No ARM command on pose mismatch");
    }
}
int main() {
    try {test_math_config();test_codec_transport();test_worker_simulation();test_arm_guard();test_delayed_serial_timing();std::cout<<"Leg Rig math, codecs, transport and worker tests passed.\n";return 0;}
    catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
