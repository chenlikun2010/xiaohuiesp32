#pragma once

#include <algorithm>
#include <cstddef>

// The detector sees live PCM. The network can only consume the older,
// released prefix of the Opus queue. A second wake cancels its uncommitted
// suffix before the next listen/start. All access is under audio_queue_mutex_.
class WakeLookahead {
public:
    static constexpr size_t kWindow = 24;    // 1.44 s at 60 ms per packet
    static constexpr size_t kLead = 5;       // retain 300 ms for VAD onset lag

    void Reset(bool enabled) {
        enabled_ = enabled;
        Clear();
    }

    void Clear() {
        held_ = voice_ = quiet_ = release_ = 0;
    }

    // VAD already requires 400 ms of quiet. After two more quiet packets
    // release the completed phrase early, without cutting its first words.
    // If VAD misses soft speech entirely the bounded rolling window still
    // passes every packet. No reordering, no mute, no dependency on a timer.
    bool Push(bool speech) {
        if (!enabled_) return false;
        bool ended = false;
        if (speech) {
            voice_ = std::min<size_t>(voice_ + 1, 3);
            quiet_ = release_ = 0;
        } else if (voice_ && ++quiet_ >= 2) {
            if (voice_ >= 3) {
                release_ = 12;
                ended = true;
            }
            quiet_ = voice_ = 0;
        }
        held_ = std::min(held_ + 1, release_ ? kLead : kWindow);
        if (release_) --release_;
        return ended;
    }

    bool Ready(size_t queued) const { return queued > held_; }
    size_t Held() const { return held_; }

private:
    bool enabled_ = false;
    size_t held_ = 0, voice_ = 0, quiet_ = 0, release_ = 0;
};
