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

// Output drivers can queue PCM faster than it reaches the speaker. Advance a
// playback clock by the submitted PCM duration so reference cancellation stays
// enabled through the queued prompt, then retain the acoustic tail separately.
inline int64_t SchedulePlaybackEnd(int64_t now_us, int64_t previous_end_us,
                                   size_t samples, int sample_rate) {
    if (samples == 0 || sample_rate <= 0) {
        return std::max(now_us, previous_end_us);
    }
    const int64_t duration_us = static_cast<int64_t>(samples) * 1000000 / sample_rate;
    return std::max(now_us, previous_end_us) + duration_us;
}

inline bool EchoWindowActive(bool speaking, int64_t now_us, int64_t playback_end_us) {
    return Active(speaking, now_us, playback_end_us + kTailUs);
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
