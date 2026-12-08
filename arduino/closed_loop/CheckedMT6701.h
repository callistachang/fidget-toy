#pragma once
#include <SimpleFOC.h>
#include <Wire.h>

class CheckedMT6701 : public Sensor {
 public:
  bool begin() {
    if (!Wire.begin(21, 22, 100000)) return false;
    Wire.setTimeOut(25);
    Wire.beginTransmission(MT6701_I2C.chip_address);
    if (Wire.endTransmission() != 0) return false;
    Sensor::init();
    return lastReadOK;
  }

  void update() override {
    const uint32_t now = micros();
    if (now - lastReadUs < 5000) return;
    lastReadUs = now;
    Sensor::update();
  }

  float getVelocity() override {
    const uint32_t now = angle_prev_ts;
    const uint32_t elapsed = now - lastSampleUs;
    if (sampleCount && elapsed < 10000) return estimatedVelocity;

    const float angle = getAngle();
    if (elapsed >= 50000) {
      // Discard pre-alignment or pre-fault history after a sampling gap.
      sampleCount = 0;
      nextSample = 0;
      estimatedVelocity = 0;
    }
    if (sampleCount == windowSamples) {
      const Sample& oldest = samples[nextSample];
      const uint32_t duration = now - oldest.timeUs;
      estimatedVelocity = (angle - oldest.angle) * (1000000.0f / duration);
    } else {
      ++sampleCount;
    }
    samples[nextSample] = {now, angle};
    nextSample = (nextSample + 1) % windowSamples;
    lastSampleUs = now;
    return estimatedVelocity;
  }

  uint32_t faults = 0;
  bool lastReadOK = false;
  void (*onFault)() = nullptr;

 protected:
  float getSensorAngle() override {
    int count = readAngleCount();
    if (count < 0) {
      // Retry the complete transaction after a brief bus settle.
      delayMicroseconds(200);
      count = readAngleCount();
    }
    lastReadOK = count >= 0;
    if (!lastReadOK) {
      ++faults;
      if (onFault) onFault();
      return -1; // Sensor::update retains the previous valid angle.
    }
    return count * (_2PI / 16384.0f);
  }

 private:
  int readAngleCount() {
    const int high = readRegister(MT6701_I2C.angle_register);
    if (high < 0) return -1;
    const int low = readRegister(MT6701_I2C.angle_register + 1);
    if (low < 0) return -1;
    return (uint16_t(high) << 6) | (low >> 2);
  }

  int readRegister(uint8_t address) {
    Wire.beginTransmission(MT6701_I2C.chip_address);
    Wire.write(address);
    if (Wire.endTransmission(false) != 0 ||
        Wire.requestFrom(MT6701_I2C.chip_address, size_t{1}) != 1) return -1;
    return Wire.read();
  }

  // Five previous positions sampled at roughly 10 ms intervals give a
  // 50 ms window. Identical angles produce zero speed once the window settles.
  static constexpr uint8_t windowSamples = 5;
  struct Sample { uint32_t timeUs; float angle; };
  Sample samples[windowSamples];
  uint32_t lastReadUs = 0;
  uint32_t lastSampleUs = 0;
  uint8_t sampleCount = 0;
  uint8_t nextSample = 0;
  float estimatedVelocity = 0;
};
