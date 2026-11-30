// OFFLINE CANDIDATE. A short, one-shot equal-PWM pilot, not validated straight tracking.
// Hardware deployment requires separate authorisation. Physical battery switch is
// the emergency stop; serial disconnect is NOT a stop mechanism.
#include <Arduino.h>
#include <Wire.h>
#include "PilotControl.h"
#include "PilotTransport.h"

pilot::Controller control;
pilot::Transport<TwoWire> io(Wire);
constexpr uint8_t BUTTON_PIN=3;
constexpr uint32_t SAMPLE_MS=10;
uint32_t lastCycle=0,lastCommand=0,motorFailures=0,encoderFailures=0,droppedRows=0;
uint32_t nonzeroSequence=0,lastNonzeroAttempt=0,lastZeroAttempt=0;
unsigned lastNonzeroResult=3; // 0=ACK,1=I/O error,2=veto before payload,3=none yet.
int requestedLeft=0,requestedRight=0;
bool motorAck=false;

bool buttonDown() { return digitalRead(BUTTON_PIN)==LOW; }
bool permitMotion() { return control.permit(millis(),buttonDown()); }
bool continueAcquisition() {
  control.service(millis(),buttonDown());
  // Abort between I2C transactions so the caller can send zero without waiting
  // for the rest of an encoder acquisition. Stopped/coasting samples still log.
  return control.state!=pilot::State::STOPPED || !(requestedLeft || requestedRight);
}

bool requestMotor(int16_t left,int16_t right) {
  lastCommand=millis(); requestedLeft=left; requestedRight=right;
  const bool nonzero=left!=0 || right!=0;
  if(nonzero) { ++nonzeroSequence; lastNonzeroAttempt=lastCommand; }
  else lastZeroAttempt=lastCommand;
  const pilot::WriteResult result=io.motor(left,right,permitMotion);
  if(nonzero) lastNonzeroResult=unsigned(result);
  motorAck=result==pilot::WriteResult::ACK;
  if(result==pilot::WriteResult::IO_ERROR) {
    ++motorFailures; control.stop(pilot::Reason::MOTOR_IO);
  }
  // Button/deadline can change during the payload transaction itself. A zero
  // follows immediately; I2C cannot promise an instantaneous physical stop.
  control.service(millis(),buttonDown());
  if(nonzero) {
    if(!motorAck || !permitMotion()) {
      control.stop(pilot::Reason::MOTOR_IO); // Preserves an earlier specific reason.
      requestMotor(0,0);
      return false;
    }
  }
  return motorAck;
}

void recordSample(bool encoderOk) {
  // All fields are snapshots. Counts with encoder_ok=0 are cached, NOT fresh.
  // Retained nonzero-attempt fields survive an immediate subsequent zero. A
  // VETO means no nonzero payload; I/O error means physical acceptance unknown.
  char row[240];
  const int n=snprintf(row,sizeof(row),"%lu,%lu,%ld,%ld,%u,%u,%d,%d,%u,%u,%lu,%lu,%lu,%lu,%lu,%u,%lu\n",
    (unsigned long)control.sampleReceipt,(unsigned long)lastCommand,
    (long)control.left,(long)control.right,unsigned(control.state),unsigned(control.reason),
    requestedLeft,requestedRight,unsigned(motorAck),unsigned(encoderOk),
    (unsigned long)motorFailures,(unsigned long)encoderFailures,(unsigned long)droppedRows,
    (unsigned long)nonzeroSequence,(unsigned long)lastNonzeroAttempt,lastNonzeroResult,
    (unsigned long)lastZeroAttempt);
  if(n<=0 || n>=int(sizeof(row)) || Serial.availableForWrite()<n ||
     Serial.write(reinterpret_cast<const uint8_t*>(row),size_t(n))!=size_t(n)) {
    ++droppedRows; control.stop(pilot::Reason::LOG_FULL); requestMotor(0,0);
  }
}

void setup() {
  pinMode(BUTTON_PIN,INPUT_PULLUP);
  control.begin(millis(),buttonDown());
  Wire.begin(); Wire.setClock(400000);
  Wire.setTimeOut(10); Wire.setTimeout(10);
  requestMotor(0,0); // Before Serial banners. No LED, buzzer, WiFi or motion helper.
  Serial.setTxBufferSize(4096); Serial.begin(115200);
  Serial.println("# RSS_STRAIGHT_STOP_PILOT_V1; OFFLINE_CANDIDATE; one_run_per_boot");
  Serial.println("# start=GPIO3_stable_press_release; stop=raw_press; delay_ms=2000; PWM=35; max_run_ms=1000; max_abs_counts_per_wheel=120");
  Serial.println("# geometry_for_offline_analysis_ONLY: rL=16.85,rR=16.85,B=90,CPR=358.3; no geometry writes");
  Serial.println("# state:0=BOOT_RELEASE,1=READY,2=PRESS_HELD,3=DELAY,4=RUNNING,5=STOPPED");
  Serial.println("# reason:0=NONE,1=BUTTON,2=TIME_LIMIT,3=COUNT_LIMIT,4=ENCODER_IO,5=MOTOR_IO,6=SAMPLE_OLD,7=LOOP_LATE,8=STALL_OR_FROZEN,9=REVERSE,10=ASYMMETRY,11=COUNT_JUMP,12=MOVED_DURING_DELAY,13=LOG_FULL");
  Serial.println("# nz_result:0=ACK,1=IO_ERROR_acceptance_unknown,2=VETO_no_payload,3=NONE; commands_and_ACKs_are_not_measured_speed");
  Serial.println("sample_ms,command_ms,left_count,right_count,state,reason,left_request,right_request,motor_ack,encoder_ok,motor_fail,encoder_fail,dropped_rows,nz_seq,nz_attempt_ms,nz_result,zero_attempt_ms");
  lastCycle=millis();
}

void loop() {
  control.service(millis(),buttonDown());
  // An urgent stop is issued BEFORE starting another acquisition.
  if(control.state==pilot::State::STOPPED && (requestedLeft || requestedRight)) requestMotor(0,0);
  const uint32_t now=millis();
  if(pilot::elapsed(now,lastCycle)<SAMPLE_MS) { delay(1); return; }
  lastCycle=now;
  if(control.state!=pilot::State::RUNNING) requestMotor(0,0);
  control.service(millis(),buttonDown());
  const uint32_t began=millis();
  int32_t left=control.left,right=control.right;
  const pilot::ReadResult readResult=io.encoders(left,right,continueAcquisition);
  const bool encoderOk=readResult==pilot::ReadResult::OK;
  const uint32_t received=millis();
  control.service(received,buttonDown());
  if(encoderOk) control.acceptSample(began,received,left,right);
  else if(readResult==pilot::ReadResult::IO_ERROR) { ++encoderFailures; control.stop(pilot::Reason::ENCODER_IO); }
  if(encoderOk) control.advance(millis(),buttonDown());
  if(control.permit(millis(),buttonDown())) requestMotor(pilot::PWM,pilot::PWM);
  else requestMotor(0,0);
  recordSample(encoderOk);
  delay(1);
}
