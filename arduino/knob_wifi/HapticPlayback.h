// WebHaptics patterns (https://haptics.lochie.me/), copied from
// ../closed_loop_i2c_haptics/HapticPlayback.h so this sketch stands alone.
#pragma once
#include <math.h>
#include <stdint.h>

enum class Preset { Success, Warning, Error, Light, Medium, Heavy, Soft, Rigid, Selection, Nudge, Buzz };

class HapticPlayback {
  struct Pulse {
    uint16_t startMs;
    uint16_t durationMs;
    float intensity;
  };
  const Pulse* pulses = nullptr;
  unsigned count = 0;
  uint32_t startUs = 0;

  template<unsigned N>
  void select(const Pulse (&pattern)[N]) {
    pulses = pattern;
    count = N;
  }

public:
  void start(Preset preset, uint32_t now) {
    // Pulse offsets include the silent gaps in the WebHaptics presets.
    static constexpr Pulse success[] = {{0, 30, .5f}, {90, 40, 1}};
    static constexpr Pulse warning[] = {{0, 40, .8f}, {140, 40, .6f}};
    static constexpr Pulse light[] = {{0, 15, .4f}};
    static constexpr Pulse medium[] = {{0, 25, .7f}};
    static constexpr Pulse heavy[] = {{0, 35, 1}};
    static constexpr Pulse soft[] = {{0, 40, .5f}};
    static constexpr Pulse rigid[] = {{0, 10, 1}};
    static constexpr Pulse selection[] = {{0, 8, .3f}};
    static constexpr Pulse nudge[] = {{0, 80, .8f}, {160, 50, .3f}};
    static constexpr Pulse error[] = {{0, 40, .7f}, {80, 40, .7f}, {160, 40, .9f}, {240, 50, .6f}};
    static constexpr Pulse buzz[] = {{0, 1000, 1}};
    switch (preset) {
      case Preset::Success: select(success); break;
      case Preset::Warning: select(warning); break;
      case Preset::Nudge: select(nudge); break;
      case Preset::Error: select(error); break;
      case Preset::Light: select(light); break;
      case Preset::Medium: select(medium); break;
      case Preset::Heavy: select(heavy); break;
      case Preset::Soft: select(soft); break;
      case Preset::Rigid: select(rigid); break;
      case Preset::Selection: select(selection); break;
      case Preset::Buzz: select(buzz); break;
    }
    startUs = now;
  }

  void cancel() { count = 0; }

  struct Sample {
    float amplitude; // signed instantaneous waveform
    float intensity; // peak amplitude of the current pulse
  };

  Sample sample(uint32_t now) {
    const uint32_t elapsed = now - startUs;
    constexpr uint32_t periodUs = 10000; // 100 Hz
    for (unsigned i = 0; i < count; ++i) {
      const Pulse& pulse = pulses[i];
      const uint32_t onset = pulse.startMs * 1000u;
      if (elapsed < onset) return {0, 0};
      const uint32_t phase = elapsed - onset;
      if (phase < pulse.durationMs * 1000u) {
        const float wave = sinf((phase % periodUs) * (6.28318530718f / periodUs));
        return {pulse.intensity * wave, pulse.intensity};
      }
    }
    cancel();
    return {0, 0};
  }
};
