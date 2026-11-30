// Standalone interface diagnostic, NOT a movement experiment.
// Board: M5StampC3. USB CDC On Boot: Disabled. Serial: 115200, 8N1.
// Keep the robot's battery supply OFF for manual validation.
// Provisional common-radius candidate; independent validation is still needed.
// Uses unchanged course Robot/OdometryModel/TaskTimer implementations.

#include <Arduino.h>
#include "Robot.h"
#include "OdometryModel.h"
#include "TaskTimer.h"

Robot_c robot;
constexpr float kCandidateRadiusMm = 16.85f;
constexpr float kWheelSeparationMm = 90.0f;
constexpr float kCountsPerRevolution = 358.3f;
OdometryModel_c odometry(kCandidateRadiusMm, kWheelSeparationMm,
                        kCountsPerRevolution);
TaskTimer_c sampleTimer(10);  // Minimum scheduled interval; I2C can stretch it.
TaskTimer_c statusTimer(1000);

bool haveBaseline = false;
uint32_t stopFailures = 0;
uint32_t encoderFailures = 0;
uint32_t modelFailures = 0;
uint32_t droppedRows = 0;
char pendingHealth[144];
int pendingHealthLength = 0;

// Never wait for a host. Count any data row that cannot be queued in full.
// A run with non-zero dropped_rows is not a complete raw acquisition record.
bool tryWriteLine(const char *line, int length) {
  if (length <= 0 || Serial.availableForWrite() < length) return false;
  return Serial.write(reinterpret_cast<const uint8_t *>(line), length)
         == static_cast<size_t>(length);
}

void setup() {
  Serial.begin(115200);
  robot.initialise();
  if (!robot.setMotorPWM(0, 0)) ++stopFailures;
  odometry.reset();
  Serial.println("# RSS_ODOMETRY_RADIUS_CANDIDATE_V2");
  Serial.printf("# geometry,left_radius_mm=%.3f,right_radius_mm=%.3f,wheel_separation_mm=%.3f,counts_per_revolution=%.3f\n",
      odometry.leftWheelRadiusMm, odometry.rightWheelRadiusMm,
      odometry.wheelSeparationMm, odometry.encoderCountsPerRevolution);
  Serial.println("# Only zero motor requests; no movement helpers or self-test.");
  Serial.println("# First successful encoder read establishes the local baseline.");
  Serial.println("# sample_time_ms is captured immediately after a successful read.");
  Serial.println("sample_time_ms,left_encoder_count,right_encoder_count,odometry_x_mm,odometry_y_mm,odometry_theta_rad");
}

void loop() {
  // Drain diagnostic output between sampling cycles so a just-written data
  // row does not repeatedly crowd the health report out of the TX buffer.
  if (pendingHealthLength > 0
      && tryWriteLine(pendingHealth, pendingHealthLength)) {
    pendingHealthLength = 0;
  }
  const unsigned long now = millis();
  if (!sampleTimer.isReady(now)) return;
  sampleTimer.resetTimer(now);

  // This is the ONLY motor command in this loop. An ACK is communication
  // evidence, not an independent measurement that the physical wheels stopped.
  if (!robot.setMotorPWM(0, 0)) {
    ++stopFailures;
  } else if (!robot.getEncoders()) {
    // Failed I2C reads must never be logged as new cached measurements.
    ++encoderFailures;
  } else {
    const unsigned long sampleTimeMs = millis();
    const int32_t leftCount = robot.getLeftEncoderCount();
    const int32_t rightCount = robot.getRightEncoderCount();
    const bool poseUpdated = odometry.update(leftCount, rightCount);
    const bool firstBaseline = !haveBaseline;
    haveBaseline = true;

    if (poseUpdated || firstBaseline) {
      char row[144];
      const int length = snprintf(row, sizeof(row), "%lu,%ld,%ld,%.6f,%.6f,%.6f\n",
          sampleTimeMs, static_cast<long>(leftCount), static_cast<long>(rightCount),
          odometry.pose.x, odometry.pose.y, odometry.pose.theta);
      if (length <= 0 || length >= static_cast<int>(sizeof(row))
          || !tryWriteLine(row, length)) ++droppedRows;
    } else {
      ++modelFailures;
    }
  }

  if (statusTimer.isReady(now)) {
    statusTimer.resetTimer(now);
    const int length = snprintf(pendingHealth, sizeof(pendingHealth),
        "# health_ms=%lu,stop_fail=%lu,encoder_fail=%lu,model_fail=%lu,dropped_rows=%lu\n",
        now, static_cast<unsigned long>(stopFailures),
        static_cast<unsigned long>(encoderFailures),
        static_cast<unsigned long>(modelFailures),
        static_cast<unsigned long>(droppedRows));
    pendingHealthLength = length > 0
        && length < static_cast<int>(sizeof(pendingHealth)) ? length : 0;
  }
}
