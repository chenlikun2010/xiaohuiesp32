#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <utility>
#include <vector>

// Accessed only under the audio queue mutex. Keep the newest samples when the
// model's feed size (usually 512 samples) differs from the Opus block (960).
class UplinkPreRoll {
public:
    using Chunk = std::vector<int16_t>;

    void Push(Chunk pcm, size_t maximum, int64_t end_us) {
        if (pcm.empty() || !maximum) return;
        size_ += pcm.size();
        chunks_.push_back({std::move(pcm), end_us});
        // Keep at most one partial chunk extra. Drain() trims the older end.
        while (!chunks_.empty() && size_ - chunks_.front().pcm.size() >= maximum) {
            size_ -= chunks_.front().pcm.size();
            chunks_.pop_front();
        }
    }

    // The cut is the detector timestamp, not the time the UI or network
    // worker runs. Preserve even a partial command block after that cut.
    static size_t After(size_t count, int64_t end_us, int64_t cut_us) {
        if (!cut_us) return count;
        if (end_us <= cut_us) return 0;
        return std::min(count, static_cast<size_t>(
            std::min<int64_t>(end_us - cut_us, 10000000) * 16 / 1000));
    }

    void DiscardBefore(int64_t cut_us) {
        while (!chunks_.empty()) {
            auto& b = chunks_.front();
            const size_t keep = After(b.pcm.size(), b.end_us, cut_us);
            size_ -= b.pcm.size() - keep;
            if (keep) {
                if (keep < b.pcm.size()) b.pcm.erase(b.pcm.begin(), b.pcm.end() - keep);
                break;
            }
            chunks_.pop_front();
        }
    }

    size_t Size() const { return size_; }

    void Clear() {
        chunks_.clear();
        size_ = 0;
    }

    template <class Emit>
    size_t Drain(size_t maximum, size_t block, Emit emit) {
        if (size_ == 0 || maximum == 0 || block == 0) {
            Clear();
            return 0;
        }
        const size_t keep = std::min(maximum, size_);
        size_t skip = size_ - keep;
        // Left-pad only the first block. Never discard the newest syllable.
        size_t pos = (block - keep % block) % block;
        Chunk frame;
        size_t frames = 0;
        while (!chunks_.empty()) {
            auto pcm = std::move(chunks_.front().pcm);
            chunks_.pop_front();
            if (skip >= pcm.size()) {
                skip -= pcm.size();
                continue;
            }
            if (!skip && !pos && pcm.size() == block) {
                emit(std::move(pcm));
                ++frames;
                continue;
            }
            size_t start = skip;
            skip = 0;
            while (start < pcm.size()) {
                if (frame.empty()) frame.resize(block, 0);
                const size_t take = std::min(block - pos, pcm.size() - start);
                std::copy_n(pcm.begin() + start, take, frame.begin() + pos);
                pos += take;
                start += take;
                if (pos == block) {
                    emit(std::move(frame));
                    frame.clear();
                    pos = 0;
                    ++frames;
                }
            }
        }
        size_ = 0;
        return frames;
    }

private:
    struct Block { Chunk pcm; int64_t end_us; };
    std::deque<Block> chunks_;
    size_t size_ = 0;
};
