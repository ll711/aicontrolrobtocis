#ifndef RSS_PILOT_CONTROL_H
#define RSS_PILOT_CONTROL_H
#include <stdint.h>

namespace pilot {
enum class State : uint8_t { BOOT_RELEASE, READY, PRESS_HELD, DELAY, RUNNING, STOPPED };
enum class Reason : uint8_t { NONE, BUTTON, TIME_LIMIT, COUNT_LIMIT, ENCODER_IO,
  MOTOR_IO, SAMPLE_OLD, LOOP_LATE, STALL_OR_FROZEN, REVERSE, ASYMMETRY,
  COUNT_JUMP, MOVED_DURING_DELAY, LOG_FULL };
constexpr int PWM = 35;
constexpr uint32_t DEBOUNCE_MS=40, DELAY_MS=2000, MAX_RUN_MS=1000;
constexpr uint32_t MAX_SAMPLE_AGE_MS=30, MAX_LOOP_GAP_MS=50, STALL_MS=300;
constexpr int64_t MAX_WHEEL_COUNTS=120, MAX_STEP_COUNTS=40, MAX_MISMATCH_COUNTS=25;
inline uint32_t elapsed(uint32_t now,uint32_t then) { return now-then; }
inline int64_t magnitude(int64_t v) { return v<0 ? -v : v; }
inline int64_t difference(int32_t value,int32_t previous) {
  int64_t d=int64_t(value)-int64_t(previous);
  if(d>INT32_MAX) d-=int64_t(1)<<32;
  if(d<INT32_MIN) d+=int64_t(1)<<32;
  return d;
}

// One run per boot. STOPPED is terminal, even after a button release or I/O recovery.
class Controller {
 public:
  State state=State::BOOT_RELEASE;
  Reason reason=Reason::NONE;
  bool haveSample=false;
  int32_t left=0,right=0;
  int64_t leftTravel=0,rightTravel=0,leftNet=0,rightNet=0;
  uint32_t sampleBegin=0,sampleReceipt=0,runStart=0;

  void begin(uint32_t now,bool down) {
    *this=Controller{};
    rawDown=stableDown=down;
    rawChanged=lastService=now;
  }
  void stop(Reason why) {
    if(state==State::STOPPED) return;
    state=State::STOPPED; reason=why;
  }
  bool active() const { return state==State::DELAY || state==State::RUNNING; }

  // Called before and after every potentially blocking transaction. Raw press stops
  // immediately; only START uses a stable complete press-and-release gesture.
  void service(uint32_t now,bool down) {
    if(state==State::STOPPED) return;
    if(active() && down) { stop(Reason::BUTTON); return; }
    if(state==State::RUNNING && elapsed(now,lastService)>MAX_LOOP_GAP_MS) {
      stop(Reason::LOOP_LATE); return;
    }
    lastService=now;
    if(state==State::RUNNING && elapsed(now,runStart)>=MAX_RUN_MS) {
      stop(Reason::TIME_LIMIT); return;
    }
    if(down!=rawDown) { rawDown=down; rawChanged=now; }
    if(elapsed(now,rawChanged)<DEBOUNCE_MS) return;
    stableDown=rawDown;
    if(state==State::BOOT_RELEASE) {
      if(!stableDown && haveSample) state=State::READY;
    } else if(state==State::READY && stableDown) {
      state=State::PRESS_HELD;
    } else if(state==State::PRESS_HELD && !stableDown) {
      if(!haveSample || elapsed(now,sampleBegin)>MAX_SAMPLE_AGE_MS) {
        stop(Reason::SAMPLE_OLD); return;
      }
      state=State::DELAY; delayStart=now; delayTravelL=delayTravelR=0;
    }
  }

  void acceptSample(uint32_t began,uint32_t received,int32_t l,int32_t r) {
    const bool hadSample=haveSample;
    const int64_t dl=hadSample ? difference(l,left) : 0;
    const int64_t dr=hadSample ? difference(r,right) : 0;
    left=l; right=r; sampleBegin=began; sampleReceipt=received; haveSample=true;
    if(state==State::STOPPED) return;
    if(elapsed(received,began)>MAX_SAMPLE_AGE_MS) { stop(Reason::SAMPLE_OLD); return; }
    if(!active()) return;
    if(magnitude(dl)>MAX_STEP_COUNTS || magnitude(dr)>MAX_STEP_COUNTS) {
      stop(Reason::COUNT_JUMP); return;
    }
    if(state==State::DELAY) {
      delayTravelL+=magnitude(dl); delayTravelR+=magnitude(dr);
      if(delayTravelL>3 || delayTravelR>3) stop(Reason::MOVED_DURING_DELAY);
      return;
    }
    leftNet+=dl; rightNet+=dr;
    leftTravel+=magnitude(dl); rightTravel+=magnitude(dr);
    if(dl<0) reverseL-=dl;
    if(dr<0) reverseR-=dr;
    if(dl>0) lastProgressL=received;
    if(dr>0) lastProgressR=received;
    if(leftTravel>=MAX_WHEEL_COUNTS || rightTravel>=MAX_WHEEL_COUNTS) stop(Reason::COUNT_LIMIT);
    else if(reverseL>3 || reverseR>3) stop(Reason::REVERSE);
    else if(magnitude(leftNet-rightNet)>MAX_MISMATCH_COUNTS) stop(Reason::ASYMMETRY);
  }

  // Called only after a successful fresh sample, not by the payload guard.
  void advance(uint32_t now,bool down) {
    service(now,down);
    if(state==State::DELAY && elapsed(now,delayStart)>=DELAY_MS) {
      if(!haveSample || elapsed(now,sampleBegin)>MAX_SAMPLE_AGE_MS) {
        stop(Reason::SAMPLE_OLD); return;
      }
      state=State::RUNNING; runStart=lastProgressL=lastProgressR=now;
      leftTravel=rightTravel=leftNet=rightNet=reverseL=reverseR=0;
    }
  }

  // Last-moment permission, repeated between register selection and payload.
  bool permit(uint32_t now,bool down) {
    service(now,down);
    if(state!=State::RUNNING) return false;
    if(!haveSample || elapsed(now,sampleBegin)>MAX_SAMPLE_AGE_MS) stop(Reason::SAMPLE_OLD);
    else if(elapsed(now,lastProgressL)>=STALL_MS || elapsed(now,lastProgressR)>=STALL_MS)
      stop(Reason::STALL_OR_FROZEN);
    return state==State::RUNNING;
  }
 private:
  bool rawDown=false,stableDown=false;
  uint32_t rawChanged=0,lastService=0,delayStart=0,lastProgressL=0,lastProgressR=0;
  int64_t delayTravelL=0,delayTravelR=0,reverseL=0,reverseR=0;
};
}
#endif
