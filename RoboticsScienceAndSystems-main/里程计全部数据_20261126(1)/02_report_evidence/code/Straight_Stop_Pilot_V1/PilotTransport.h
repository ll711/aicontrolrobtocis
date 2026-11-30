#ifndef RSS_PILOT_TRANSPORT_H
#define RSS_PILOT_TRANSPORT_H
#include <stdint.h>
#include <stddef.h>
#include "i2c_datatypes.h"

namespace pilot {
static_assert(sizeof(RobotRegister_t)==1 && sizeof(RobotEncoders_t)==8 &&
              sizeof(RobotMotors_t)==4,"Course I2C packet layout changed");
enum class WriteResult { ACK, IO_ERROR, VETO };
enum class ReadResult { OK, IO_ERROR, VETO };

// Same packed protocol as course Robot.cpp. A separate small adapter avoids its
// unbounded LED setup and allows a second safety check before motor payload.
template<class Bus> class Transport {
 public:
  explicit Transport(Bus& bus): wire(bus) {}
  bool select(RobotRegister_t reg) {
    wire.beginTransmission(ROBOT_I2C_ADDR);
    const size_t n=wire.write(reinterpret_cast<const uint8_t*>(&reg),sizeof(reg));
    const uint8_t e=wire.endTransmission();
    return n==sizeof(reg) && e==0;
  }
  template<class Continue> ReadResult encoders(int32_t& left,int32_t& right,Continue proceed) {
    if(!proceed()) return ReadResult::VETO;
    if(!select(REGISTER_GET_ENCODERS)) return ReadResult::IO_ERROR;
    if(!proceed()) return ReadResult::VETO;
    RobotEncoders_t fresh;
    const size_t received=wire.requestFrom(uint8_t(ROBOT_I2C_ADDR),sizeof(fresh));
    if(!proceed()) {
      while(wire.available()) wire.read();
      return ReadResult::VETO;
    }
    if(received!=sizeof(fresh)) {
      while(wire.available()) wire.read();
      return ReadResult::IO_ERROR;
    }
    if(wire.readBytes(reinterpret_cast<char*>(&fresh),sizeof(fresh))!=sizeof(fresh)) return ReadResult::IO_ERROR;
    if(!proceed()) return ReadResult::VETO;
    left=fresh.count[0]; right=fresh.count[1];
    return ReadResult::OK;
  }
  template<class Permit> WriteResult motor(int16_t left,int16_t right,Permit permit) {
    const bool nonzero=left!=0 || right!=0;
    if(nonzero && !permit()) return WriteResult::VETO;
    if(!select(REGISTER_SET_MOTORS)) return WriteResult::IO_ERROR;
    if(nonzero && !permit()) return WriteResult::VETO;
    RobotMotors_t request={{left,right}};
    wire.beginTransmission(ROBOT_I2C_ADDR);
    const size_t n=wire.write(reinterpret_cast<const uint8_t*>(&request),sizeof(request));
    const uint8_t e=wire.endTransmission();
    return n==sizeof(request) && e==0 ? WriteResult::ACK : WriteResult::IO_ERROR;
  }
 private:
  Bus& wire;
};
}
#endif
