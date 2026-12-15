#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

// Conditions 16 kHz mono AFE output for the local command recognizer.
class WakeWordLevel {
public:
    bool Process(std::vector<int16_t>& pcm, bool vad_speech) {
        if (pcm.empty()) {
            return false;
        }
        float energy = 0.0f;
        int peak = 0;
        for (int16_t& sample : pcm) {
            const float input = sample;
            // 120 Hz high-pass for DC, rumble and low-frequency speaker leakage.
            hp_output_ = 0.955f * (hp_output_ + input - hp_input_);
            hp_input_ = input;
            sample = static_cast<int16_t>(std::clamp(hp_output_, -32768.0f, 32767.0f));
            const int value = sample;
            peak = std::max(peak, std::abs(value));
            energy += static_cast<float>(value) * value;
        }

        const float rms = std::sqrt(energy / pcm.size());
        if (!initialized_) {
            // Cap the initial estimate so speech in the first frame can still open the window.
            floor_ = std::clamp(rms, kMinFloor, 64.0f);
            initialized_ = true;
        }
        // Independent signal powers add. A 6 dB weaker voice raises the combined
        // RMS by only about 12%, so measure energy above the residual floor.
        const float excess_power = std::max(0.0f, (rms - floor_) * (rms + floor_));
        const float min_excess = std::max(18.0f, 0.38f * floor_);
        const bool rise = excess_power >= min_excess * min_excess;
        successive_rises_ = rise ? std::min(2, successive_rises_ + 1) : 0;
        const bool active = vad_speech || successive_rises_ == 2;

        // Track every frame, including those retained only as pre-roll. Let a
        // persistent change in the room become the new floor.
        const float rate = rms < floor_ ? 0.30f : (vad_speech ? 0.006f : 0.02f);
        floor_ = std::max(kMinFloor, floor_ + rate * (rms - floor_));

        float target = 1.0f;
        if (rise || (vad_speech && rms >= kMinFloor)) {
            target = std::clamp(1800.0f / std::max(rms, 1.0f), 1.0f, 16.0f);
        }
        gain_ += (target - gain_) * (target > gain_ ? 0.45f : 0.65f);
        // A single loud sample must not clip when it follows a quiet syllable.
        const float applied = std::min(gain_, 30000.0f / std::max(peak, 1));
        for (int16_t& sample : pcm) {
            sample = static_cast<int16_t>(sample * applied);
        }
        return active;
    }

private:
    static constexpr float kMinFloor = 12.0f;
    float hp_input_ = 0.0f;
    float hp_output_ = 0.0f;
    float floor_ = kMinFloor;
    float gain_ = 1.0f;
    int successive_rises_ = 0;
    bool initialized_ = false;
};
