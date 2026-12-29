#ifndef WAKE_WORD_H
#define WAKE_WORD_H

#include <string>
#include <vector>
#include <functional>

#include "audio_codec.h"

enum class WakeWordMode { Standby, Listening, ReplyPlayback };

class WakeWord {
public:
    virtual ~WakeWord() = default;
    
    virtual bool Initialize(AudioCodec* codec) = 0;
    virtual void Feed(const std::vector<int16_t>& data) = 0;
    /** 已经是 16 kHz 单声道（例如 AEC 输出）时走这里，不再按咪头通道拆分。 */
    virtual void FeedMono(const std::vector<int16_t>& data) { (void)data; }
    /** 清掉当前识别状态，下一句从头检测。 */
    virtual void Reset() {}
    virtual void SetDetectionMode(WakeWordMode mode) { (void)mode; }
    virtual void OnWakeWordDetected(std::function<void(const std::string& wake_word)> callback) = 0;
    virtual void Start() = 0;
    virtual void Stop() = 0;
    virtual size_t GetFeedSize() = 0;
    virtual void EncodeWakeWordData() = 0;
    virtual bool GetWakeWordOpus(std::vector<uint8_t>& opus) = 0;
    virtual const std::string& GetLastDetectedWakeWord() const = 0;
};

#endif
