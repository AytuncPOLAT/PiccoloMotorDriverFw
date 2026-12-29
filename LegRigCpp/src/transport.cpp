#include "transport.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <thread>
#ifdef _WIN32
#include <windows.h>
#else
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace leg {
namespace {
#ifdef _WIN32
class NativePort final : public BytePort {
    HANDLE handle_ = INVALID_HANDLE_VALUE;
    static std::runtime_error error(const char* operation) {
        return std::runtime_error(std::string(operation)+" failed (Windows error "+std::to_string(GetLastError())+").");
    }
public:
    ~NativePort() override { close(); }
    void open(const std::string& name,int baud) override {
        close();
        handle_=CreateFileA(("\\\\.\\"+name).c_str(),GENERIC_READ|GENERIC_WRITE,0,nullptr,OPEN_EXISTING,0,nullptr);
        if(handle_==INVALID_HANDLE_VALUE) throw error("Opening serial port");
        DCB d{}; d.DCBlength=sizeof(d);
        if(!GetCommState(handle_,&d)) { auto e=error("GetCommState"); close(); throw e; }
        d.BaudRate=DWORD(baud); d.ByteSize=8; d.Parity=NOPARITY; d.StopBits=ONESTOPBIT; d.fBinary=TRUE;
        d.fParity=FALSE; d.fOutxCtsFlow=FALSE; d.fOutxDsrFlow=FALSE; d.fDtrControl=DTR_CONTROL_ENABLE;
        d.fRtsControl=RTS_CONTROL_DISABLE; d.fOutX=FALSE; d.fInX=FALSE; d.fDsrSensitivity=FALSE;
        d.fAbortOnError=FALSE; d.fNull=FALSE; d.fErrorChar=FALSE; d.fTXContinueOnXoff=TRUE;
        COMMTIMEOUTS t{}; t.ReadIntervalTimeout=MAXDWORD; t.WriteTotalTimeoutConstant=100;
        if(!SetCommState(handle_,&d)||!SetCommTimeouts(handle_,&t)||
           !EscapeCommFunction(handle_,SETDTR)||!PurgeComm(handle_,PURGE_RXCLEAR|PURGE_TXCLEAR)) {
            auto e=error("Configuring serial port"); close(); throw e;
        }
    }
    void close() noexcept override {
        if(handle_!=INVALID_HANDLE_VALUE) { EscapeCommFunction(handle_,CLRDTR); CloseHandle(handle_); handle_=INVALID_HANDLE_VALUE; }
    }
    void write(const Bytes& data) override {
        DWORD written=0;
        if(!WriteFile(handle_,data.data(),DWORD(data.size()),&written,nullptr)) throw error("Serial write");
        if(written!=data.size()) throw std::runtime_error("Short serial write; transmission is uncertain.");
    }
    Bytes read() override {
        uint8_t buffer[4096]; DWORD count=0;
        if(!ReadFile(handle_,buffer,sizeof(buffer),&count,nullptr)) throw error("Serial read");
        return Bytes(buffer,buffer+count);
    }
};
#else
class NativePort final : public BytePort {
    int fd_=-1;
    static std::runtime_error error(const char* op) { return std::runtime_error(std::string(op)+": "+std::strerror(errno)); }
public:
    ~NativePort() override { close(); }
    void open(const std::string& name,int baud) override {
        close();
        if(baud!=115200) throw std::runtime_error("POSIX serial currently supports 115200 baud; USB CDC ignores baud.");
        fd_=::open(name.c_str(),O_RDWR|O_NOCTTY|O_NONBLOCK);
        if(fd_<0) throw error("Opening serial port");
        termios t{};
        if(tcgetattr(fd_,&t)<0) { auto e=error("tcgetattr"); close(); throw e; }
        cfmakeraw(&t); cfsetispeed(&t,B115200); cfsetospeed(&t,B115200);
        t.c_cflag|=CLOCAL|CREAD; t.c_cflag&=~CRTSCTS;
        int bits=TIOCM_DTR;
        if(tcsetattr(fd_,TCSANOW,&t)<0||ioctl(fd_,TIOCMBIS,&bits)<0||tcflush(fd_,TCIOFLUSH)<0) {
            auto e=error("Configuring serial port"); close(); throw e;
        }
    }
    void close() noexcept override { if(fd_>=0) { int bits=TIOCM_DTR; ioctl(fd_,TIOCMBIC,&bits); ::close(fd_); fd_=-1; } }
    void write(const Bytes& data) override {
        auto deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(100);
        size_t offset=0;
        while(offset<data.size()) {
            auto n=::write(fd_,data.data()+offset,data.size()-offset);
            if(n>0) offset+=size_t(n);
            else if(n<0 && errno!=EAGAIN && errno!=EINTR) throw error("Serial write");
            else if(std::chrono::steady_clock::now()>deadline) throw std::runtime_error("Serial write timeout; transmission is uncertain.");
            else std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
    }
    Bytes read() override {
        uint8_t b[4096]; auto n=::read(fd_,b,sizeof(b));
        if(n<0) { if(errno==EAGAIN||errno==EINTR) return {}; throw error("Serial read"); }
        return Bytes(b,b+n);
    }
};
#endif
std::runtime_error bridge_error(const Bytes& data) {
    if(data.size()!=1) return std::runtime_error("Malformed bridge error.");
    static const char* names[]={"OK","unsupported USB version","unsupported operation","invalid request","invalid channel state"};
    std::string message=data[0]<5?names[data[0]]:"CAN error "+std::to_string(data[0]);
    if(data[0]>=8) message+="; correct the cause and disconnect/reconnect";
    return std::runtime_error("Bridge: "+message);
}
}
std::unique_ptr<BytePort> native_port() { return std::make_unique<NativePort>(); }
std::vector<std::string> available_ports() {
    std::vector<std::string> ports;
#ifdef _WIN32
    std::array<char,65536> buffer{};
    if(!QueryDosDeviceA(nullptr,buffer.data(),DWORD(buffer.size()))) throw std::runtime_error("Serial port enumeration failed.");
    for(const char* p=buffer.data();*p;p+=std::char_traits<char>::length(p)+1) {
        std::string s=p;
        if(s.size()>3 && s.substr(0,3)=="COM" && s.find_first_not_of("0123456789",3)==std::string::npos) ports.push_back(s);
    }
#else
    for(const auto& item:std::filesystem::directory_iterator("/dev")) {
        auto s=item.path().string();
        if(s.find("/dev/ttyACM")==0||s.find("/dev/ttyUSB")==0) ports.push_back(s);
    }
#endif
    std::sort(ports.begin(),ports.end()); return ports;
}
Transport::Transport(std::unique_ptr<BytePort> port):port_(std::move(port)) {}
Transport::~Transport() { disconnect(); }
void Transport::disconnect() noexcept {
    port_->close(); connected_=raw_=false; input_.clear(); received_.clear(); status_time_.fill({});
}
uint16_t Transport::next_sequence() { if(++sequence_==0) ++sequence_; return sequence_; }
void Transport::check_cancel() const { if(cancelled && cancelled()) throw Cancelled(); }
void Transport::connect(const std::string& name,int baud) {
    disconnect(); port_->open(name,baud); connected_=true;
    try {
        uint16_t seq=next_sequence();
        Bytes probe{0xc9,0x5a,0,0}; put16(probe,seq); probe.resize(14,0); put16(probe,crc16(probe.data(),probe.size()));
        port_->write(probe);
        auto deadline=Clock::now()+std::chrono::milliseconds(150);
        while(Clock::now()<deadline) {
            check_cancel();
            auto data=port_->read(); input_.insert(input_.end(),data.begin(),data.end());
            for(size_t i=0;i+16<=input_.size();++i) {
                const auto* b=input_.data()+i;
                if(b[0]!=0xc9||b[1]!=0x5a||get16(b+4)!=seq||crc16(b,14)!=get16(b+14)) continue;
                if(b[2]!=0||b[6]!=2||b[7]!=0) throw std::runtime_error("Unsupported/faulted bridge; use generic v2 firmware and reconnect.");
                raw_=true; input_.clear();
                auto caps=raw_request(0).data;
                if(caps.size()<16||caps[0]!=2||caps[1]!=0||(caps[4]&31)!=31||get16(caps.data()+6)<70)
                    throw std::runtime_error("Raw CAN bridge capabilities are incompatible.");
                raw_request(0x13);
                Bytes config; put32(config,1000000); put32(config,2000000); config.push_back(0);
                raw_request(0x10,config);
                auto filter=[&](uint8_t slot,uint8_t flags,uint32_t id,uint32_t mask) {
                    Bytes v{slot,flags}; put32(v,id); put32(v,mask); raw_request(0x11,v);
                };
                filter(0,2,254,0x7ff); filter(1,2,0x200,0x700); filter(0,1,0,0);
                raw_request(0x12); return;
            }
            if(input_.size()>4096) throw std::runtime_error("Unexpected serial data during bridge discovery.");
            wait_.wait_for(std::chrono::microseconds(200));
        }
        input_.clear(); // A direct motor USB endpoint does not answer the bridge discovery probe.
    } catch(...) { disconnect(); throw; }
}
std::vector<Packet> Transport::pump() {
    auto b=port_->read(); input_.insert(input_.end(),b.begin(),b.end());
    if(input_.size()>16384) throw std::runtime_error("Host serial receive overflow.");
    std::vector<Packet> packets; Packet packet{};
    while(pop_packet(input_,packet)) {
        if(packet.kind==0x7f) throw bridge_error(packet.data);
        if(packet.kind==0x21) {
            if(packet.data.size()<6||packet.data[5]>64) throw std::runtime_error("Malformed CAN receive event.");
            uint8_t flags=packet.data[4],length=packet.data[5];
            if(packet.data.size()!=6U+((flags&2)?0U:length)) throw std::runtime_error("Malformed CAN payload length.");
            if(received_.size()>=256) throw std::runtime_error("Host CAN receive overflow; stop and reconnect.");
            received_.push_back({get32(packet.data.data()),flags,Bytes(packet.data.begin()+6,packet.data.end())});
        } else packets.push_back(packet);
    }
    return packets;
}
Packet Transport::raw_request(uint8_t kind,const Bytes& data,int timeout_ms) {
    check_cancel();
    uint16_t seq=next_sequence(); port_->write(raw_packet(kind,seq,data));
    auto deadline=Clock::now()+std::chrono::milliseconds(timeout_ms);
    while(Clock::now()<deadline) {
        check_cancel();
        for(auto& packet:pump()) if(packet.sequence==seq && packet.kind==(kind==0x20?0x22:kind)) return packet;
        wait_.wait_for(std::chrono::microseconds(100));
    }
    throw std::runtime_error("USB bridge operation timed out; transmission may be uncertain. Stop and reconnect.");
}
void Transport::send_can(uint32_t id,const Bytes& data) {
    Bytes payload; put32(payload,id); payload.push_back(0); payload.push_back(uint8_t(data.size()));
    payload.insert(payload.end(),data.begin(),data.end()); raw_request(0x20,payload,50);
}
CanFrame Transport::receive_can(const std::function<bool(const CanFrame&)>& match,int timeout_ms) {
    auto deadline=Clock::now()+std::chrono::milliseconds(timeout_ms);
    while(Clock::now()<deadline) {
        check_cancel(); pump();
        for(auto i=received_.begin();i!=received_.end();++i) if(match(*i)) {
            auto result=*i; received_.erase(i); return result;
        }
        wait_.wait_for(std::chrono::microseconds(100));
    }
    throw Timeout("Motor CAN response timeout.");
}
void Transport::discard_motor_replies() {
    if(raw_) {
        pump();
        received_.erase(std::remove_if(received_.begin(),received_.end(),[](const CanFrame& f){return f.id==254;}),received_.end());
    } else { port_->read(); input_.clear(); }
}
void Transport::send_motor(int address,uint8_t cmd,uint8_t prop,int32_t value) {
    check_cancel();
    if(!connected_) throw std::runtime_error("No serial connection.");
    if(raw_) {
        Bytes data{254,prop,cmd,1}; put32(data,uint32_t(value)); send_can(uint32_t(address),data);
    } else port_->write(serial_frame(address,cmd,prop,value));
}
Bytes Transport::receive_motor(const std::function<bool(const Bytes&)>& match,int timeout_ms) {
    if(raw_) {
        auto frame=receive_can([&](const CanFrame& f){
            if(f.id!=254||f.flags!=0||f.data.size()!=8||f.data[3]!=2) return false;
            Bytes serial{f.data[0]}; serial.insert(serial.end(),f.data.begin(),f.data.end()); return match(serial);
        },timeout_ms);
        Bytes result{frame.data[0]}; result.insert(result.end(),frame.data.begin(),frame.data.end()); return result;
    }
    auto deadline=Clock::now()+std::chrono::milliseconds(timeout_ms);
    while(Clock::now()<deadline) {
        check_cancel();
        auto data=port_->read(); input_.insert(input_.end(),data.begin(),data.end()); Bytes frame;
        while(pop_serial(input_,frame)) if(match(frame)) return frame;
        if(input_.size()>4096) throw std::runtime_error("Legacy USB receive overflow.");
        wait_.wait_for(std::chrono::microseconds(100));
    }
    throw Timeout("Motor USB response timeout.");
}
int32_t Transport::read_property(int address,uint8_t prop,bool realtime,int timeout_ms) {
    discard_motor_replies(); uint8_t cmd=realtime?5:2; send_motor(address,cmd,prop,0);
    auto b=receive_motor([&](const Bytes& f){return f[0]==address&&f[2]==prop&&f[3]==cmd;},timeout_ms);
    return int32_t(get32(b.data()+5));
}
void Transport::write_property(int a,uint8_t p,int32_t v) { send_motor(a,3,p,v); }
void Transport::command(int a,uint8_t cmd,int32_t value) { send_motor(a,cmd,0,value); }
double Transport::ping(int a) {
    discard_motor_replies(); auto start=Clock::now(); send_motor(a,0,0,0);
    receive_motor([&](const Bytes& f){return f[0]==a&&f[3]==1;},200);
    return std::chrono::duration<double,std::milli>(Clock::now()-start).count();
}
MotorState Transport::update(const Actuator& m,int32_t counts,const Control& c) {
    MotorState state;
    if(c.compact_can) {
        if(!raw_) throw std::runtime_error("Compact CAN requires the generic v2 bridge.");
        auto data=compact_command(counts,m.gear_ratio,c.kp_nm_per_rad,c.kd_nm_s_per_rad);
        pump();
        received_.erase(std::remove_if(received_.begin(),received_.end(),[&](const CanFrame& f){return f.id==0x200U+m.address;}),received_.end());
        send_can(0x100U+m.address,data);
        auto f=receive_can([&](const CanFrame& v){return v.id==0x200U+m.address&&v.flags==0&&v.data.size()==6&&v.data[0]==m.address;},50);
        state=compact_feedback(f.data,m.address,m.gear_ratio);
    } else {
        discard_motor_replies(); send_motor(m.address,11,0,counts); send_motor(m.address,14,0,0);
        std::array<bool,4> found{}; const std::array<int,4> props{23,55,54,56};
        auto deadline=Clock::now()+std::chrono::milliseconds(50);
        for(int remaining=4;remaining>0;) {
            int ms=int(std::chrono::duration_cast<std::chrono::milliseconds>(deadline-Clock::now()).count());
            if(ms<=0) throw Timeout("Incomplete impedance feedback.");
            auto b=receive_motor([&](const Bytes& f){
                auto p=std::find(props.begin(),props.end(),f[2]);
                return f[0]==m.address&&f[3]==14&&p!=props.end()&&!found[size_t(p-props.begin())];
            },ms);
            auto index=size_t(std::find(props.begin(),props.end(),b[2])-props.begin());
            found[index]=true; --remaining; int32_t value=int32_t(get32(b.data()+5));
            if(index==0) state.counts=value;
            if(index==1) state.torque=value/1000.0;
            if(index==2) state.velocity=value/1000.0;
            if(index==3) state.status=value;
        }
    }
    auto now=Clock::now();
    if(status_time_[m.address].time_since_epoch().count()==0 || now-status_time_[m.address]>=std::chrono::milliseconds(200)) {
        if(c.compact_can) status_[m.address]=read_property(m.address,56,false,50);
        auto error=read_property(m.address,59,true,50);
        if(error) throw std::runtime_error("Motor "+std::to_string(m.address)+" system error "+std::to_string(error));
        status_time_[m.address]=now;
    }
    if(c.compact_can) state.status=status_[m.address];
    if(state.status<0||state.status>3) throw std::runtime_error("Invalid impedance status.");
    return state;
}
}
