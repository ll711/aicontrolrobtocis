// OFFLINE ONLY: review and separate upload authorisation required.
// Intended for battery-OFF manual motion / stationary gyro records.
#include <Arduino.h>
#include <esp32-hal-rgb-led.h>
#include <Wire.h>
#include "LoggerTransport.h"

logger::Bottom<TwoWire> bottom(Wire);
logger::Gyro<TwoWire> gyro(Wire);
uint32_t lastCycleUs=0,rowSequence=0;
uint16_t zeroFailures=0,encoderFailures=0,gyroFailures=0,droppedRows=0;

void incrementSaturated(uint16_t& n) { if(n!=0xffff) ++n; }
uint16_t compactTime(uint32_t t,uint8_t& flags) {
  if(t>0xffff) { flags|=0x40; return 0xffff; }
  return uint16_t(t);
}

void setup() {
  Wire.begin(); Wire.setClock(400000);
  Wire.setTimeOut(10); Wire.setTimeout(10);
  if(!bottom.zeroMotors()) incrementSaturated(zeroFailures);
  // StampC3 top-panel RGB on GPIO2, set once to the course template's dim pink.
  rgbLedWriteOrdered(2, LED_COLOR_ORDER_GRB, 20, 10, 13);
  if(!gyro.begin()) incrementSaturated(gyroFailures);
  // Keep zero refresh independent of sensor success. Serial never arms motion.
  if(!bottom.zeroMotors()) incrementSaturated(zeroFailures);
  Serial.setTxBufferSize(4096); Serial.begin(115200);
  Serial.println("# RSS_ENCODER_GYRO_LOGGER_V1; LED_VARIANT=GPIO2_PINK; zero_output_only; battery_OFF_manual_test");
  Serial.println("# all_fields_HEX; 92_bytes_per_row; counts_signed32; gyro_signed16; times_us; seq_includes_drops");
  Serial.println("# DS33_expected_WHO=69; gyro_CTRL2=40; CTRL3=44; 104Hz; +/-245dps; raw*0.00875=dps; no_bias_correction");
  Serial.println("# accel_OFF; FIFO_OFF; native_XYZ; BDU; no_geometry_writes; no_mag; host_100Hz; missed_sensor_updates_UNKNOWN");
  Serial.println("# flags:01=config_ok,02=encoder_ok,04=gyro_ready,08=gyro_ok,10=zero_ACK,20=status_ok,40=time_clipped");
  Serial.println("# counters_u16_saturate_FFFF; failed_values_zero_INVALID; gyro_fault_latches_until_reboot; t0_wraps_2^32us");
  char meta[96];
  snprintf(meta,sizeof(meta),"# init:addr=%02x,config_ok=%u,error=%u; error:1=identity,2=write,3=readback",
    unsigned(gyro.address),unsigned(gyro.configured),unsigned(gyro.initError));
  Serial.println(meta);
  Serial.println("# seq,t0,enc_dt,g_off,g_dt,L,R,gx,gy,gz,flags,status,zfail,efail,gfail,drop");
  lastCycleUs=micros();
}

void loop() {
  const uint32_t now=micros();
  if(uint32_t(now-lastCycleUs)<10000) { delay(1); return; }
  lastCycleUs=now; ++rowSequence;
  uint8_t flags=0;
  if(bottom.zeroMotors()) flags|=0x10; else incrementSaturated(zeroFailures);
  const uint32_t encBegin=micros();
  int32_t left=0,right=0;
  if(bottom.encoders(left,right)) flags|=0x02;
  else incrementSaturated(encoderFailures);
  const uint32_t encEnd=micros();
  const uint32_t gyroBegin=micros();
  logger::GyroSample sample;
  const logger::GyroResult result=gyro.poll(sample);
  const uint32_t gyroEnd=micros();
  if(gyro.configured) flags|=0x01;
  if(sample.statusOk) flags|=0x20;
  if(sample.ready) flags|=0x04;
  if(result==logger::GyroResult::OK) flags|=0x08;
  if(result==logger::GyroResult::FAULT) incrementSaturated(gyroFailures);
  const uint16_t ed=compactTime(uint32_t(encEnd-encBegin),flags);
  const uint16_t go=compactTime(uint32_t(gyroBegin-encBegin),flags);
  const uint16_t gd=compactTime(uint32_t(gyroEnd-gyroBegin),flags);
  char row[96];
  const int n=snprintf(row,sizeof(row),
    "%08lx,%08lx,%04x,%04x,%04x,%08lx,%08lx,%04x,%04x,%04x,%02x,%02x,%04x,%04x,%04x,%04x\n",
    (unsigned long)rowSequence,(unsigned long)encBegin,unsigned(ed),unsigned(go),unsigned(gd),
    (unsigned long)uint32_t(left),(unsigned long)uint32_t(right),
    unsigned(uint16_t(sample.x)),unsigned(uint16_t(sample.y)),unsigned(uint16_t(sample.z)),
    unsigned(flags),unsigned(sample.status),unsigned(zeroFailures),unsigned(encoderFailures),
    unsigned(gyroFailures),unsigned(droppedRows));
  if(n!=92 || Serial.availableForWrite()<n ||
     Serial.write(reinterpret_cast<const uint8_t*>(row),size_t(n))!=size_t(n)) {
    incrementSaturated(droppedRows);
  }
}
