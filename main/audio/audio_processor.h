#ifndef AUDIO_PROCESSOR_H
#define AUDIO_PROCESSOR_H

#include <string>
#include <vector>
#include <functional>

#include "audio_codec.h"

class AudioProcessor {
public:
    virtual ~AudioProcessor() = default;
    
    virtual void Initialize(AudioCodec* codec, int frame_duration_ms) = 0;
    virtual void Feed(std::vector<int16_t>&& data) = 0;
    virtual void Start() = 0;
    virtual void Stop() = 0;
    virtual bool IsRunning() = 0;
    /** Clear internal AFE/ring buffers so a stalled uplink can recover quickly. */
    virtual void ResetBuffer() {}
    virtual void OnOutput(std::function<void(std::vector<int16_t>&& data)> callback) = 0;
    virtual void OnVadStateChange(std::function<void(bool speaking)> callback) = 0;
    virtual size_t GetFeedSize() = 0;
    virtual void EnableDeviceAec(bool enable) = 0;
    virtual void EnablePromptAec() { EnableDeviceAec(true); }
    /** 关门、拍手这类短促冲击正在干扰 AEC 时为 true，这段时间不要当成人声打断。 */
    virtual bool ImpulseGuardActive() const { return false; }
};

#endif
