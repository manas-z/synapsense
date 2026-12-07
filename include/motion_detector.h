#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace synapsense {
constexpr unsigned sampleHz = 50;
constexpr std::size_t windowSize = 125;
constexpr std::size_t windowStep = 25;
constexpr float minAccelRms = 0.35f;
constexpr float minPulseG = 0.60f;
constexpr unsigned minPulses = 5;
constexpr unsigned minRecentPulses = 2;

struct Sample {
  uint32_t timeMs;
  float accel[3];
  float gyro[3];
};

struct Features {
  float accelRms;
  unsigned pulses;
  unsigned recentPulses;
  unsigned spanMs;
};

// Cheap wake gate at 25 reads/sec. A single impact affects at most two deltas.
class ActivityGate {
 public:
  bool add(const float (&accel)[3]) {
    float deltaSquared = 0;
    for (unsigned axis = 0; axis < 3; ++axis) {
      const float delta = accel[axis] - previous_[axis];
      deltaSquared += delta * delta;
      previous_[axis] = accel[axis];
    }
    history_ = ((history_ << 1) | (ready_ && deltaSquared >= 0.12f * 0.12f)) & 0xfff;
    ready_ = true;
    unsigned hits = 0;
    for (unsigned bits = history_; bits; bits &= bits - 1) ++hits;
    return hits >= 5;
  }

 private:
  float previous_[3]{};
  unsigned history_ = 0;
  bool ready_ = false;
};

class MotionDetector {
 public:
  void reset() {
    resetWindow();
    latched_ = false;
  }

  // A bad sample invalidates the analysis window, not the active episode.
  void resetWindow() {
    next_ = count_ = sinceEvaluation_ = quietChecks_ = 0;
    evaluated_ = false;
  }

  bool eventActive() const { return latched_; }

  bool add(const Sample& sample) {
    evaluated_ = false;
    samples_[next_] = sample;
    next_ = (next_ + 1) % windowSize;
    if (count_ < windowSize) {
      if (++count_ < windowSize) return false;
    } else if (++sinceEvaluation_ < windowStep) {
      return false;
    }
    sinceEvaluation_ = 0;
    features_ = analyze();
    evaluated_ = true;

    if (features_.recentPulses == 0) {
      if (latched_ && ++quietChecks_ >= 2) latched_ = false;
      return false;
    }
    quietChecks_ = 0;
    if (!sustainedMotion() || latched_) return false;
    latched_ = true;
    return true;
  }

  const Sample& sampleAt(std::size_t index) const {
    return samples_[(next_ + index) % windowSize];
  }

  const Features& features() const { return features_; }
  bool evaluated() const { return evaluated_; }

  bool sustainedMotion() const {
    return features_.accelRms >= minAccelRms &&
           features_.pulses >= minPulses &&
           features_.recentPulses >= minRecentPulses &&
           features_.spanMs >= 1250;
  }

 private:
  Features analyze() const {
    float center[3]{};
    for (const auto& sample : samples_) {
      for (unsigned axis = 0; axis < 3; ++axis) center[axis] += sample.accel[axis];
    }
    for (auto& value : center) value /= windowSize;

    // Smooth three adjacent samples before looking for distinct acceleration pulses.
    // Subtract the window average on each axis to remove a steady offset.
    float magnitudeSquared[windowSize - 2]{};
    float energy = 0;
    for (std::size_t i = 1; i + 1 < windowSize; ++i) {
      float squared = 0;
      for (unsigned axis = 0; axis < 3; ++axis) {
        const float value = (sampleAt(i - 1).accel[axis] + sampleAt(i).accel[axis] +
                             sampleAt(i + 1).accel[axis]) / 3 - center[axis];
        squared += value * value;
      }
      magnitudeSquared[i - 1] = squared;
      energy += squared;
    }

    Features result{};
    result.accelRms = std::sqrt(energy / (windowSize - 2));
    std::size_t first = 0;
    std::size_t last = 0;
    for (std::size_t i = 1; i + 1 < windowSize - 2; ++i) {
      const float peak = magnitudeSquared[i];
      if (peak < minPulseG * minPulseG || peak <= magnitudeSquared[i - 1] ||
          peak < magnitudeSquared[i + 1]) continue;
      if (result.pulses && i - last < 6) continue;  // Ignore rebounds within 120 ms.
      if (!result.pulses || i - last > 35) {  // A gap over 700 ms starts another sequence.
        result.pulses = result.recentPulses = 0;
        first = i;
      }
      ++result.pulses;
      if (i + 1 >= windowSize - sampleHz) ++result.recentPulses;
      last = i;
    }
    result.spanMs = static_cast<unsigned>((last - first) * 1000 / sampleHz);
    return result;
  }

  Sample samples_[windowSize]{};
  Features features_{};
  std::size_t next_ = 0;
  std::size_t count_ = 0;
  std::size_t sinceEvaluation_ = 0;
  unsigned quietChecks_ = 0;
  bool latched_ = false;
  bool evaluated_ = false;
};
}
