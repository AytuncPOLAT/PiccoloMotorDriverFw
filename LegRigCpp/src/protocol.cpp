#include "protocol.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace leg {
uint16_t crc16(const uint8_t* data, size_t size) {
    uint16_t crc=0;
    for (size_t i=0;i<size;++i) {
        crc^=uint16_t(data[i])<<8;
        for(int bit=0;bit<8;++bit) crc=uint16_t((crc&0x8000)?(crc<<1)^0x1021:crc<<1);
    }
    return crc;
}
void put16(Bytes& b,uint16_t v) { b.push_back(uint8_t(v)); b.push_back(uint8_t(v>>8)); }
void put32(Bytes& b,uint32_t v) { put16(b,uint16_t(v)); put16(b,uint16_t(v>>16)); }
uint16_t get16(const uint8_t* b) { return uint16_t(b[0])|(uint16_t(b[1])<<8); }
uint32_t get32(const uint8_t* b) { return get16(b)|(uint32_t(get16(b+2))<<16); }
static void checksum(Bytes& b) { put16(b,crc16(b.data(),b.size())); }
Bytes raw_packet(uint8_t kind,uint16_t sequence,const Bytes& payload) {
    if(payload.size()>80) throw std::runtime_error("Raw USB payload exceeds 80 bytes.");
    Bytes b{0xc9,0x5b,2,kind}; put16(b,sequence); put16(b,uint16_t(payload.size()));
    b.insert(b.end(),payload.begin(),payload.end()); checksum(b); return b;
}
bool pop_packet(Bytes& b,Packet& out) {
    while(b.size()>=2) {
        if(b[0]!=0xc9||b[1]!=0x5b) { b.erase(b.begin()); continue; }
        if(b.size()<8) return false;
        size_t length=get16(b.data()+6), size=length+10;
        if(length>80) { b.erase(b.begin()); continue; }
        if(b.size()<size) return false;
        if(crc16(b.data(),size-2)!=get16(b.data()+size-2)) { b.erase(b.begin()); continue; }
        if(b[2]!=2) throw std::runtime_error("Unsupported raw bridge USB version.");
        out={b[3],get16(b.data()+4),Bytes(b.begin()+8,b.begin()+size-2)};
        b.erase(b.begin(),b.begin()+size); return true;
    }
    return false;
}
Bytes serial_frame(int address,uint8_t command,uint8_t property,int32_t value) {
    Bytes b{uint8_t(address),1,property,command,0}; put32(b,uint32_t(value)); checksum(b); return b;
}
bool pop_serial(Bytes& b,Bytes& out) {
    while(b.size()>=11) {
        if(crc16(b.data(),9)==get16(b.data()+9)) {
            out.assign(b.begin(),b.begin()+11); b.erase(b.begin(),b.begin()+11); return true;
        }
        b.erase(b.begin());
    }
    return false;
}
Bytes compact_command(int32_t counts,double gear,double kp,double kd) {
    double turn=16384*gear;
    if(!std::isfinite(turn)||turn<=0||std::floor(turn)!=turn||turn>INT32_MAX||
       counts < -turn/2 || counts >= turn/2)
        throw std::runtime_error("Compact target must be within the absolute centered output turn (-180 to below +180 degrees).");
    if(!std::isfinite(kp)||!std::isfinite(kd)||kp<0||kp>500||kd<0||kd>5)
        throw std::runtime_error("Compact gains out of range.");
    auto position=std::clamp(int(std::llround(counts*65536.0/turn))+32768,0,65535);
    int p=int(std::llround(kp*4095/500)),d=int(std::llround(kd*4095/5)),v=2048,t=2048;
    return {uint8_t(position>>8),uint8_t(position),uint8_t(v>>4),uint8_t(((v&15)<<4)|(p>>8)),
            uint8_t(p),uint8_t(d>>4),uint8_t(((d&15)<<4)|(t>>8)),uint8_t(t)};
}
MotorState compact_feedback(const Bytes& b,int address,double gear) {
    if(b.size()!=6||b[0]!=address||!std::isfinite(gear)||gear<=0) throw std::runtime_error("Invalid compact feedback.");
    int p=(b[1]<<8)|b[2],v=(b[3]<<4)|(b[4]>>4),t=((b[4]&15)<<8)|b[5];
    return {int32_t(std::llround((p-32768)*16384*gear/65536)),
            (2*t-4095)*18.0/4095,(2*v-4095)*45.0/4095,0};
}
}
