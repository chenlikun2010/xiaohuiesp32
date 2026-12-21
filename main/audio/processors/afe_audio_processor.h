#ifndef AFE_AUDIO_PROCESSOR_H
#define AFE_AUDIO_PROCESSOR_H

#include <esp_afe_sr_models.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/event_groups.h>

#include <atomic>
#include <string>
#include <vector>
#include <functional>

#include "audio_processor.h"
#include "audio_codec.h"

class AfeAudioProcessor : public AudioProcessor {
public:
    AfeAudioProcessor();
    ~AfeAudioProcessor();

    void Initialize(AudioCodec* codec, int frame_duration_ms) override;
    void Feed(std::vector<int16_t>&& data) override;
    void Start() override;
    void Stop() override;
    bool IsRunning() override;
    void ResetBuffer() override;
    void OnOutput(std::function<void(std::vector<int16_t>&& data)> callback) override;
    void OnVadStateChange(std::function<void(bool speaking)> callback) override;
    size_t GetFeedSize() override;
    void EnableDeviceAec(bool enable) override;
    void EnablePromptAec() override { ApplyAec(true, true); }
    bool ImpulseGuardActive() const override;

private:
    EventGroupHandle_t event_group_ = nullptr;
    esp_afe_sr_iface_t* afe_iface_ = nullptr;
    esp_afe_sr_data_t* afe_data_ = nullptr;
    std::function<void(std::vector<int16_t>&& data)> output_callback_;
    std::function<void(bool speaking)> vad_state_change_callback_;
    AudioCodec* codec_ = nullptr;
    int frame_samples_ = 0;
    bool is_speaking_ = false;
    bool ns_enabled_ = false;
    std::atomic<bool> aec_enabled_{false};
    std::atomic<int64_t> suppress_until_us_{0};
    std::atomic<int64_t> mute_until_us_{0};
    std::atomic<bool> recover_pending_{false};
    int32_t mic_envelope_ = 800;
    bool impulse_candidate_ = false;
    int32_t impulse_peak_ = 0;
    int32_t impulse_baseline_ = 0;
    int32_t impulse_ref_ = 0;
    int64_t impulse_candidate_us_ = 0;
    int64_t impulse_low_us_ = 0;
    std::vector<int16_t> output_buffer_;

    void ApplyAec(bool enable, bool preserve_vad);
    void WatchImpulse(const int16_t* data, size_t samples);
    void RecoverFromImpulse();
    void AudioProcessorTask();
};

#endif 