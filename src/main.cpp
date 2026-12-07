#include <Arduino.h>
#include <LSM6DS3.h>
#include <Wire.h>
#include <mbed.h>
#include <chrono>

#include "motion_detector.h"

namespace {
using synapsense::Sample;
constexpr uint8_t imuAddress = 0x6A;
constexpr uint32_t samplePeriodUs = 1000000 / synapsense::sampleHz;
constexpr uint32_t idlePeriodUs = 40000;
constexpr uint32_t cooldownMs = 5000;

LSM6DS3 imu(I2C_MODE, imuAddress);
synapsense::MotionDetector detector;
Sample eventWindow[synapsense::windowSize];
synapsense::ActivityGate gate;
bool candidateMode = false;
bool verbose = false;
bool recording = false;
unsigned badSamples = 0;
uint32_t lastMotionMs = 0;
uint32_t lastFaultMs = 0;
bool faultReported = false;
bool imuReady = false;
bool haveEvent = false;
bool alertActive = false;
uint32_t nextSampleUs = 0;
uint32_t nextInitMs = 0;
uint32_t eventMs = 0;
std::size_t dumpIndex = synapsense::windowSize;

bool setSensorMode(bool active) {
  // LSM6DS3TR-C: accel +/-16 g at 26 Hz (low power) or 104 Hz;
  // gyro +/-1000 dps at 104 Hz in candidate mode, power-down at idle.
  const uint8_t accelControl = active ? 0x44 : 0x24;
  uint8_t readback = 0;
  return imu.writeRegister(LSM6DS3_ACC_GYRO_CTRL6_C, active ? 0x00 : 0x10) == IMU_SUCCESS &&
         imu.writeRegister(LSM6DS3_ACC_GYRO_CTRL1_XL, accelControl) == IMU_SUCCESS &&
         imu.writeRegister(LSM6DS3_ACC_GYRO_CTRL2_G, active ? 0x48 : 0x00) == IMU_SUCCESS &&
         imu.readRegister(&readback, LSM6DS3_ACC_GYRO_CTRL1_XL) == IMU_SUCCESS &&
         readback == accelControl;
}

void finishAlert(uint32_t now, bool interrupted) {
  if (!alertActive) return;
  alertActive = false;
  digitalWrite(LED_BUILTIN, HIGH);
  if (Serial) {
    Serial.print(interrupted ? "DEMO MOTION INTERRUPTED duration_ms=" :
                               "DEMO MOTION ENDED duration_ms=");
    Serial.println(now - eventMs);
  }
}

bool setMode(bool active) {
  if (!setSensorMode(active)) return false;
  if (!active) finishAlert(millis(), true);
  candidateMode = active;
  detector.reset();
  gate = synapsense::ActivityGate{};
  lastMotionMs = millis();
  nextSampleUs = micros() + 150000;  // Allow the restarted channels to settle.
  if (Serial) Serial.println(active ? "MODE candidate: 50 Hz, accel + gyro (+/-16 g)" :
                                    "MODE idle: 25 Hz, accel only (+/-16 g)");
  return true;
}

bool startImu() {
  imu.settings.accelRange = 16;
  imu.settings.gyroRange = 1000;
  imu.settings.accelSampleRate = 26;
  imu.settings.gyroEnabled = 0;
  return imu.begin() == IMU_SUCCESS &&
         imu.writeRegister(LSM6DS3_ACC_GYRO_CTRL3_C, 0x44) == IMU_SUCCESS &&
         setMode(false);
}

int16_t axisValue(const uint8_t* bytes) {
  return static_cast<int16_t>(bytes[0] | (static_cast<uint16_t>(bytes[1]) << 8));
}

enum class ReadStatus { ok, ioError, accelClipped, gyroClipped };

ReadStatus readSample(Sample& sample) {
  // Use the Sense's internal Wire1 bus. Check the full transfer length.
  uint8_t bytes[12];
  Wire1.beginTransmission(imuAddress);
  const std::size_t count = candidateMode ? 12 : 6;
  Wire1.write(candidateMode ? LSM6DS3_ACC_GYRO_OUTX_L_G : LSM6DS3_ACC_GYRO_OUTX_L_XL);
  if (Wire1.endTransmission(false) != 0 ||
      Wire1.requestFrom(imuAddress, count) != count) {
    while (Wire1.available()) Wire1.read();
    return ReadStatus::ioError;
  }

  for (std::size_t i = 0; i < count; ++i) bytes[i] = Wire1.read();
  sample.timeMs = millis();
  bool gyroClipped = false;
  for (unsigned axis = 0; axis < 3; ++axis) {
    const int16_t gyro = candidateMode ? axisValue(bytes + 2 * axis) : 0;
    const auto accel = axisValue(bytes + (candidateMode ? 6 : 0) + 2 * axis);
    if (accel <= -32760 || accel >= 32760) return ReadStatus::accelClipped;
    gyroClipped |= gyro <= -32760 || gyro >= 32760;
    sample.accel[axis] = imu.calcAccel(accel);
    sample.gyro[axis] = imu.calcGyro(gyro);
  }
  if (gyroClipped) {
    for (auto& value : sample.gyro) value = NAN;
    return ReadStatus::gyroClipped;
  }
  return ReadStatus::ok;
}

void logEvent(uint32_t now) {
  if (Serial && dumpIndex < synapsense::windowSize) Serial.println("Saved window dump interrupted by a new event.");
  dumpIndex = synapsense::windowSize;
  haveEvent = true;
  alertActive = true;
  eventMs = now;
  for (std::size_t i = 0; i < synapsense::windowSize; ++i) {
    eventWindow[i] = detector.sampleAt(i);
  }
  digitalWrite(LED_BUILTIN, LOW);
  if (Serial) {
    const auto& f = detector.features();
    Serial.print("DEMO MOTION EVENT ms=");
    Serial.print(now);
    Serial.print(" accel_rms_g=");
    Serial.print(f.accelRms, 3);
    Serial.print(" pulses=");
    Serial.print(f.pulses);
    Serial.print(" recent=");
    Serial.println(f.recentPulses);
  }
}

void printSample(const Sample& sample) {
  Serial.print(sample.timeMs);
  for (float value : sample.accel) {
    Serial.print(',');
    Serial.print(value, 3);
  }
  for (float value : sample.gyro) {
    Serial.print(',');
    Serial.print(value, 2);
  }
  Serial.println();
}

void serviceSerial(Sample sample, bool sampleValid, bool sampleWasActive) {
  if (!Serial) {
    dumpIndex = synapsense::windowSize;
    recording = false;
    return;
  }
  const int command = Serial.read();
  if (command == 'r') {
    recording = !recording;
    dumpIndex = synapsense::windowSize;
    Serial.println(recording ? "TRACE mode,ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps" :
                               "TRACE stopped.");
  }
  if (recording) {
    if (sampleValid) {
      Serial.print(sampleWasActive ? "TRACE candidate," : "TRACE idle,");
      if (!sampleWasActive) for (auto& value : sample.gyro) value = NAN;
      printSample(sample);
    }
    return;
  }
  if (command == 'v') {
    verbose = !verbose;
    Serial.println(verbose ? "Window diagnostics on." : "Window diagnostics off.");
  }
  if (command == 'm') {
    Serial.println(candidateMode ? "MODE candidate: 50 Hz, accel + gyro (+/-16 g)" :
                                   "MODE idle: 25 Hz, accel only (+/-16 g)");
  }
  if (command == 's' && dumpIndex == synapsense::windowSize) {
    if (sampleValid) {
      Serial.println("ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps");
      // NaN marks channels that were powered down for this live read.
      if (!sampleWasActive) for (auto& value : sample.gyro) value = NAN;
      printSample(sample);
    } else {
      Serial.println("No valid IMU sample.");
    }
  }
  if (command == 'd') {
    if (haveEvent) {
      dumpIndex = 0;
      Serial.println("ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps");
    } else {
      Serial.println("No demo motion event saved yet.");
    }
  }

  // Write one saved row per sample period so dumping does not pause acquisition.
  if (dumpIndex < synapsense::windowSize) printSample(eventWindow[dumpIndex++]);
}

void printWindowStatus() {
  const auto& f = detector.features();
  Serial.print("WINDOW accel_g=");
  Serial.print(f.accelRms, 3);
  Serial.print(" pulses=");
  Serial.print(f.pulses);
  Serial.print(" recent=");
  Serial.print(f.recentPulses);
  Serial.print(" span_ms=");
  Serial.println(f.spanMs);
}

void reportFault(const char* message) {
  const uint32_t now = millis();
  if (Serial && (!faultReported || now - lastFaultMs >= 2000)) {
    faultReported = true;
    lastFaultMs = now;
    Serial.print("IMU quality: ");
    Serial.println(message);
  }
}
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
}

void loop() {
  if (!imuReady) {
    finishAlert(millis(), true);
    if (static_cast<int32_t>(millis() - nextInitMs) >= 0) {
      imuReady = startImu();
      nextInitMs = millis() + 2000;
      if (!imuReady && Serial) Serial.println("IMU initialization failed; retrying.");
    }
    if (!imuReady) {
      rtos::ThisThread::sleep_for(std::chrono::milliseconds(20));
      return;
    }
  }

  const uint32_t timeUs = micros();
  const uint32_t period = candidateMode ? samplePeriodUs : idlePeriodUs;
  const int32_t remaining = static_cast<int32_t>(nextSampleUs - timeUs);
  if (remaining > 0) {
    rtos::ThisThread::sleep_for(std::chrono::milliseconds((remaining + 999) / 1000));
    return;
  }
  if (timeUs - nextSampleUs >= period) {
    detector.resetWindow();
    gate = synapsense::ActivityGate{};
    nextSampleUs = timeUs;
    reportFault("sampling gap");
  }
  nextSampleUs += period;

  Sample sample{};
  const bool sampleWasActive = candidateMode;
  const ReadStatus status = readSample(sample);
  const bool sampleValid = status == ReadStatus::ok || status == ReadStatus::gyroClipped;
  if (status == ReadStatus::gyroClipped) reportFault("gyro clipped; acceleration kept");
  if (!sampleValid) {
    detector.resetWindow();
    gate = synapsense::ActivityGate{};
    reportFault(status == ReadStatus::ioError ? "I2C read failed" : "accelerometer clipped at +/-16 g");
    if (status != ReadStatus::ioError) badSamples = 0;
    if (status == ReadStatus::ioError && ++badSamples >= 10) {
      imuReady = false;
      badSamples = 0;
      nextInitMs = millis() + 100;
    }
  } else {
    badSamples = 0;
    if (candidateMode) {
      detector.add(sample);
      if (detector.evaluated()) {
        if (!detector.eventActive()) finishAlert(sample.timeMs, false);
        // Stay awake while motion continues, even if its rhythm does not qualify.
        if (detector.features().accelRms >= synapsense::minAccelRms) {
          lastMotionMs = sample.timeMs;
        }
        if (Serial && (verbose || recording) && dumpIndex == synapsense::windowSize) printWindowStatus();
        // Recheck after cooldown. Announce a previously suppressed episode only
        // if the newest window still qualifies.
        if (!alertActive && detector.eventActive() && detector.sustainedMotion() &&
            (!haveEvent || sample.timeMs - eventMs >= cooldownMs)) {
          logEvent(sample.timeMs);
        }
      }
    } else if (gate.add(sample.accel)) {
      imuReady = setMode(true);
    }
  }
  if (imuReady && sampleWasActive && millis() - lastMotionMs >= 6000) {
    imuReady = setMode(false);
  }
  serviceSerial(sample, sampleValid, sampleWasActive);
}
