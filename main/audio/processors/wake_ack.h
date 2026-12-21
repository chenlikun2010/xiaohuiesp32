#pragma once

#include <algorithm>
#include <cstdint>
#include <vector>

namespace wake_ack {
// 60 ms Opus block, up to 90 ms of I2S DMA, then the 128 ms echo path.
// This is a reference-cancellation window, never a microphone mute.
constexpr int64_t kTailUs = 300000;
inline bool Active(bool speaking, int64_t now_us, int64_t until_us) {
    return speaking || now_us < until_us;
}

// Reduce only the spoken acknowledgement at higher volume. Do not adjust
// codec settings, the gain of the near-end voice or any other sound.
inline bool Prepare(std::vector<int16_t>& pcm, int volume) {
    const int reduction = std::clamp(volume - 30, 0, 70);
    const int gain = 32768 - std::min(16384, reduction * 820)
                           - std::max(0, reduction - 20) * 160;
    bool voiced = false;
    for (int16_t& sample : pcm) {
        const int32_t value = sample;
        voiced |= value > 64 || value < -64;
        sample = static_cast<int16_t>(value * gain / 32768);
    }
    return voiced;
}
}  // namespace wake_ack
