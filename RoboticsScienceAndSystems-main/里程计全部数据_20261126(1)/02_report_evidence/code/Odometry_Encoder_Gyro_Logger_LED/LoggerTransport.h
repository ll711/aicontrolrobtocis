#ifndef RSS_LOGGER_TRANSPORT_H
#define RSS_LOGGER_TRANSPORT_H
#include <stdint.h>
#include <stddef.h>
#include <string.h>

namespace logger {
// Restricted derivative of PilotTransport.h / course packed protocol. This
// adapter deliberately has no interface accepting motor values or motion goals.
template<class Bus> class Bottom {
 public:
  explicit Bottom(Bus& bus): wire(bus) {}
  bool zeroMotors() {
    if(!select(0x06)) return false;
    const uint8_t zero[4]={0,0,0,0};
    wire.beginTransmission(0x08);
    const size_t n=wire.write(zero,sizeof(zero));
    const uint8_t ack=wire.endTransmission();
    return n==sizeof(zero) && ack==0;
  }
  bool encoders(int32_t& left,int32_t& right) {
    if(!select(0x03)) return false;
    uint8_t b[8];
    const size_t n=wire.requestFrom(uint8_t(0x08),sizeof(b));
    if(n!=sizeof(b) || wire.available()!=int(sizeof(b))) { drain(); return false; }
    for(size_t i=0;i<sizeof(b);++i) {
      const int v=wire.read(); if(v<0) { drain(); return false; } b[i]=uint8_t(v);
    }
    // Protocol is little-endian; decode explicitly, independent of host ABI.
    uint32_t l=0,r=0;
    for(unsigned i=0;i<4;++i) { l|=uint32_t(b[i])<<(8*i); r|=uint32_t(b[i+4])<<(8*i); }
    memcpy(&left,&l,4); memcpy(&right,&r,4);
    return true;
  }
 private:
  Bus& wire;
  void drain() { while(wire.available()) wire.read(); }
  bool select(uint8_t reg) {
    wire.beginTransmission(0x08);
    const size_t n=wire.write(&reg,1);
    const uint8_t ack=wire.endTransmission();
    return n==1 && ack==0;
  }
};

enum class GyroResult : uint8_t { INACTIVE, NOT_READY, OK, FAULT };
struct GyroSample { int16_t x=0,y=0,z=0; uint8_t status=0xff; bool statusOk=false,ready=false; };

template<class Bus> class Gyro {
 public:
  explicit Gyro(Bus& bus): wire(bus) {}
  uint8_t address=0,initError=0; // 1=no unique DS33; 2=write; 3=readback
  bool configured=false;
  bool begin() {
    configured=false; address=0; initError=0;
    unsigned found=0;
    for(uint8_t a=0x6a;a<=0x6b;++a) {
      uint8_t id=0;
      if(readAt(a,0x0f,&id,1) && id==0x69) { address=a; ++found; }
    }
    if(found!=1) { initError=1; return false; }
    // ST LSM6DS33 DocID027423 Rev4: gyro 104 Hz, +/-245 dps,
    // BDU and auto-increment, little-endian, native axes, no self-test/HPF.
    // Accelerometer and FIFO are off. No magnetometer transactions.
    const uint8_t regs[]={0x01,0x0a,0x0b,0x10,0x11,0x12,0x13,0x14,0x15,0x16,0x17,0x18,0x19};
    const uint8_t vals[]={0x00,0x00,0x00,0x00,0x40,0x44,0x00,0x00,0x00,0x00,0x00,0x38,0x38};
    for(size_t i=0;i<sizeof(regs);++i) {
      if(!writeReg(regs[i],vals[i])) { initError=2; return false; }
    }
    if(!verify()) { initError=3; return false; }
    configured=true; return true;
  }
  GyroResult poll(GyroSample& out) {
    out=GyroSample{}; // An invalid row never contains an old axis sample.
    if(!configured) return GyroResult::INACTIVE;
    // Every poll verifies identity, scale, BDU/endian, axes and filters. A
    // reset/configuration/read failure latches off; no silent reinitialisation.
    if(!verify()) return fault();
    if(!readAt(address,0x1e,&out.status,1)) return fault();
    out.statusOk=true; out.ready=(out.status&0x02)!=0;
    if(out.status&0xf8) return fault(); // EV_BOOT or reserved bits: reject.
    if(!out.ready) return GyroResult::NOT_READY;
    uint8_t b[6];
    if(!readAt(address,0x22,b,sizeof(b))) return fault();
    out.x=axis(b); out.y=axis(b+2); out.z=axis(b+4);
    return GyroResult::OK;
  }
 private:
  Bus& wire;
  GyroResult fault() { configured=false; return GyroResult::FAULT; }
  static int16_t axis(const uint8_t* b) {
    const uint16_t u=uint16_t(b[0]) | (uint16_t(b[1])<<8);
    int16_t v; memcpy(&v,&u,2); return v;
  }
  void drain() { while(wire.available()) wire.read(); }
  bool writeReg(uint8_t reg,uint8_t value) {
    const uint8_t b[2]={reg,value};
    wire.beginTransmission(address);
    const size_t n=wire.write(b,2); const uint8_t ack=wire.endTransmission();
    return n==2 && ack==0;
  }
  bool readAt(uint8_t addr,uint8_t reg,uint8_t* dst,size_t length) {
    wire.beginTransmission(addr);
    const size_t wrote=wire.write(&reg,1);
    const uint8_t ack=wire.endTransmission();
    if(wrote!=1 || ack!=0) return false;
    const size_t received=wire.requestFrom(addr,length);
    if(received!=length || wire.available()!=int(length)) { drain(); return false; }
    for(size_t i=0;i<length;++i) {
      const int b=wire.read(); if(b<0) { drain(); return false; } dst[i]=uint8_t(b);
    }
    return true;
  }
  bool verify() {
    // Read individually so even disabled IF_INC cannot make readback ambiguous.
    const uint8_t regs[]={0x01,0x0a,0x0b,0x0f,0x10,0x11,0x12,0x13,0x14,0x15,0x16,0x17,0x18,0x19};
    const uint8_t vals[]={0x00,0x00,0x00,0x69,0x00,0x40,0x44,0x00,0x00,0x00,0x00,0x00,0x38,0x38};
    for(size_t i=0;i<sizeof(regs);++i) {
      uint8_t actual=0;
      if(!readAt(address,regs[i],&actual,1) || actual!=vals[i]) return false;
    }
    return true;
  }
};
}
#endif
