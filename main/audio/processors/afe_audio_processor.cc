#include "afe_audio_processor.h"
#include <esp_log.h>
#include <esp_timer.h>
#include <algorithm>

#define PROCESSOR_RUNNING 0x01

#define TAG "AfeAudioProcessor"

AfeAudioProcessor::AfeAudioProcessor()
    : afe_data_(nullptr) {
    event_group_ = xEventGroupCreate();
}

void AfeAudioProcessor::Initialize(AudioCodec* codec, int frame_duration_ms) {
    codec_ = codec;
    frame_samples_ = frame_duration_ms * 16000 / 1000;

    // Pre-allocate output buffer capacity
    output_buffer_.reserve(frame_samples_);

    int ref_num = codec_->input_reference() ? 1 : 0;

    std::string input_format;
    for (int i = 0; i < codec_->input_channels() - ref_num; i++) {
        input_format.push_back('M');
    }
    for (int i = 0; i < ref_num; i++) {
        input_format.push_back('R');
    }

    srmodel_list_t *models = esp_srmodel_init("model");
    char* ns_model_name = esp_srmodel_filter(models, ESP_NSNET_PREFIX, NULL);
    char* vad_model_name = esp_srmodel_filter(models, ESP_VADN_PREFIX, NULL);
    
    // VC 类型自带非线性抑制，双讲时把近端人声当回声压掉：咪头 25000 进去只剩 2000，
    // 播放中「小慧小慧」认不出。上行在播放时本来就不发，用识别类型只做线性 AEC。
    afe_config_t* afe_config = afe_config_init(input_format.c_str(), NULL, AFE_TYPE_SR, AFE_MODE_HIGH_PERF);
    afe_config->aec_mode = AEC_MODE_SR_HIGH_PERF;
    // 不做波束分离，固定用 MIC1。没有 WakeNet 选通道时 BSS 输出哪一路不确定。
    afe_config->se_init = false;
    afe_config->wakenet_init = false;
    afe_config->fixed_first_channel = true;
    ESP_LOGI(TAG, "AFE input format %s", input_format.c_str());
    afe_config->vad_mode = VAD_MODE_3;
    // 噪声很容易把 VAD 一直保持在说话。用最严格档，静音 400ms 就松开。
    afe_config->vad_min_noise_ms = 400;
    if (vad_model_name != nullptr) {
        afe_config->vad_model_name = vad_model_name;
    }

    if (ns_model_name != nullptr) {
        afe_config->ns_init = true;
        afe_config->ns_model_name = ns_model_name;
        afe_config->afe_ns_mode = AFE_NS_MODE_NET;
        ns_enabled_ = true;
    } else {
        afe_config->ns_init = false;
    }

    afe_config->afe_perferred_core = 1;
    // Internal AFE worker must stay ahead of mic feed (audio_input=8).
    // Was left at 1 for a long time (comment said 5 but value wasn't updated).
    afe_config->afe_perferred_priority = 6;
    afe_config->agc_init = false;
    afe_config->memory_alloc_mode = AFE_MEMORY_ALLOC_MORE_PSRAM;

    bool aec_available = false;
#if CONFIG_USE_DEVICE_AEC
    aec_available = codec_->input_reference();
#endif
    // Always keep VAD enabled by default so normal Listening ASR works.
    // Device AEC is initialized only as a capability and stays disabled until
    // Application explicitly enables it (bad/missing REF otherwise kills speech).
    if (aec_available) {
        afe_config->aec_init = true;
        afe_config->vad_init = true;
        // 4 * 32ms = 128ms，覆盖 I2S DMA 加声学回声的时延。
        afe_config->aec_filter_length = 4;
    } else {
        afe_config->aec_init = false;
        afe_config->vad_init = true;
    }

    afe_iface_ = esp_afe_handle_from_config(afe_config);
    afe_data_ = afe_iface_->create_from_config(afe_config);

    if (aec_available) {
        afe_iface_->disable_aec(afe_data_);
        afe_iface_->enable_vad(afe_data_);
        // 聆听识别不跑 NSNet，避免把轻声和辅音削掉。播放开 AEC 时再打开降噪。
        if (ns_enabled_) {
            afe_iface_->disable_ns(afe_data_);
        }
        ESP_LOGI(TAG, "AEC available, recognition path keeps speech (NS off until AEC)");
    }
    
    // Priority 7: just below audio_input(8), above opus_codec(6).
    // Fetch must keep draining or AFE FEED ringbuffer overflows while mic keeps feeding.
    xTaskCreate([](void* arg) {
        auto this_ = (AfeAudioProcessor*)arg;
        this_->AudioProcessorTask();
        vTaskDelete(NULL);
    }, "audio_communication", 4096, this, 7, NULL);
}

AfeAudioProcessor::~AfeAudioProcessor() {
    if (afe_data_ != nullptr) {
        afe_iface_->destroy(afe_data_);
    }
    vEventGroupDelete(event_group_);
}

size_t AfeAudioProcessor::GetFeedSize() {
    if (afe_data_ == nullptr) {
        return 0;
    }
    return afe_iface_->get_feed_chunksize(afe_data_);
}

void AfeAudioProcessor::WatchImpulse(const int16_t* data, size_t samples) {
    if (data == nullptr || codec_ == nullptr || samples == 0) {
        return;
    }
    const int channels = codec_->input_channels();
    if (channels < 1) {
        return;
    }
    int mic_channels = channels;
    if (codec_->input_reference() && channels >= 2) {
        mic_channels = channels - 1;
    }
    const size_t frames = samples / static_cast<size_t>(channels);
    int32_t mic = 0;
    int32_t ref = 0;
    for (size_t i = 0; i < frames; ++i) {
        for (int ch = 0; ch < mic_channels; ++ch) {
            const int32_t sample = data[i * channels + ch];
            mic = std::max(mic, sample >= 0 ? sample : -sample);
        }
        if (mic_channels < channels) {
            const int32_t sample = data[i * channels + (channels - 1)];
            ref = std::max(ref, sample >= 0 ? sample : -sample);
        }
    }

    const int64_t now = esp_timer_get_time();
    // 播放时咪头里已经有回声，包络会被抬高。拍手不一定到 3 倍，
    // 但会在当前回声上再跳几千。用增量认，避免整段播报都被当成冲击。
    const bool jump = mic >= 9000 && mic > mic_envelope_ + 5500;
    if (!impulse_candidate_ && !jump &&
        now >= suppress_until_us_.load(std::memory_order_relaxed)) {
        if (mic > mic_envelope_) {
            mic_envelope_ += (mic - mic_envelope_) / 4;
        } else {
            mic_envelope_ += (mic - mic_envelope_) / 16;
        }
        if (mic_envelope_ < 300) {
            mic_envelope_ = 300;
        }
    }

    if (!impulse_candidate_) {
        if (jump && now >= suppress_until_us_.load(std::memory_order_relaxed)) {
            impulse_candidate_ = true;
            impulse_peak_ = mic;
            impulse_baseline_ = mic_envelope_;
            impulse_ref_ = ref;
            impulse_candidate_us_ = now;
            impulse_low_us_ = 0;
            // 观察期间不挡打断。人声要能累计；只有确认已经掉回去才当拍手。
        }
        return;
    }

    impulse_peak_ = std::max(impulse_peak_, mic);
    impulse_ref_ = std::max(impulse_ref_, ref);
    const int64_t age_us = now - impulse_candidate_us_;
    // 必须回到起跳前的音量，并且比峰值低很多。话语音量只回落一截时仍是人声。
    const bool back_to_echo = mic <= impulse_baseline_ + 700 && impulse_peak_ >= mic * 4;
    // 喇叭回声会让咪头和参考通道一起变响。拍手是房间里的冲击，峰值要明显高于参考。
    const bool room_hit = impulse_peak_ > impulse_ref_ + 8000;
    const bool still_loud = mic >= 5000 && mic > impulse_baseline_ + 2500;

    if (back_to_echo && room_hit) {
        if (impulse_low_us_ == 0) {
            impulse_low_us_ = now;
        }
    } else {
        impulse_low_us_ = 0;
    }
    const bool clap = impulse_low_us_ != 0 && (now - impulse_low_us_) >= 100 * 1000 && age_us >= 80 * 1000;

    if (clap) {
        impulse_candidate_ = false;
        impulse_low_us_ = 0;
        if (is_speaking_) {
            // Loud transient inside detected speech: do not block barge-in in
            // a noisy room. Only move the envelope so the same word is not
            // reclassified as an impulse next frame.
            mic_envelope_ = std::max(mic_envelope_, mic);
            ESP_LOGI(TAG, "impulse during speech, keep barge-in (mic=%ld ref=%ld)",
                     static_cast<long>(mic), static_cast<long>(impulse_ref_));
            return;
        }
        // 只短暂挡住打断。不静音上行，也不复位 AEC/VAD，避免播报被掐断后通道关掉。
        suppress_until_us_.store(now + 250 * 1000, std::memory_order_relaxed);
        ESP_LOGW(TAG, "impulse mic=%ld peak=%ld base=%ld ref=%ld, skip barge-in",
                 static_cast<long>(mic), static_cast<long>(impulse_peak_),
                 static_cast<long>(impulse_baseline_), static_cast<long>(impulse_ref_));
        return;
    }

    // 响声还在，就是人声。包络抬到当前音量，避免同一句话反复被当成冲击。
    if ((still_loud && age_us >= 160 * 1000) || age_us >= 280 * 1000) {
        impulse_candidate_ = false;
        impulse_low_us_ = 0;
        mic_envelope_ = std::max(mic_envelope_, mic);
    }
}

void AfeAudioProcessor::RecoverFromImpulse() {
    if (afe_data_ == nullptr || afe_iface_ == nullptr) {
        return;
    }
    if (aec_enabled_.load(std::memory_order_relaxed)) {
        afe_iface_->disable_aec(afe_data_);
        afe_iface_->enable_aec(afe_data_);
    }
    if (ns_enabled_ && aec_enabled_.load(std::memory_order_relaxed)) {
        afe_iface_->disable_ns(afe_data_);
        afe_iface_->enable_ns(afe_data_);
    }
    afe_iface_->reset_vad(afe_data_);
    if (is_speaking_) {
        is_speaking_ = false;
        if (vad_state_change_callback_) {
            vad_state_change_callback_(false);
        }
    }
    ESP_LOGW(TAG, "impulse recovery: AEC/NS/VAD reset");
}

void AfeAudioProcessor::Feed(std::vector<int16_t>&& data) {
    if (afe_data_ == nullptr) {
        return;
    }
    WatchImpulse(data.data(), data.size());
    afe_iface_->feed(afe_data_, data.data());
}

bool AfeAudioProcessor::ImpulseGuardActive() const {
    return esp_timer_get_time() < suppress_until_us_.load(std::memory_order_relaxed);
}

void AfeAudioProcessor::ResetBuffer() {
    if (afe_data_ != nullptr) {
        afe_iface_->reset_buffer(afe_data_);
    }
    output_buffer_.clear();
}

void AfeAudioProcessor::Start() {
    xEventGroupSetBits(event_group_, PROCESSOR_RUNNING);
}

void AfeAudioProcessor::Stop() {
    xEventGroupClearBits(event_group_, PROCESSOR_RUNNING);
    ResetBuffer();
}

bool AfeAudioProcessor::IsRunning() {
    return xEventGroupGetBits(event_group_) & PROCESSOR_RUNNING;
}

void AfeAudioProcessor::OnOutput(std::function<void(std::vector<int16_t>&& data)> callback) {
    output_callback_ = callback;
}

void AfeAudioProcessor::OnVadStateChange(std::function<void(bool speaking)> callback) {
    vad_state_change_callback_ = callback;
}

void AfeAudioProcessor::AudioProcessorTask() {
    auto fetch_size = afe_iface_->get_fetch_chunksize(afe_data_);
    auto feed_size = afe_iface_->get_feed_chunksize(afe_data_);
    ESP_LOGI(TAG, "Audio communication task started, feed size: %d fetch size: %d",
        feed_size, fetch_size);

    while (true) {
        xEventGroupWaitBits(event_group_, PROCESSOR_RUNNING, pdFALSE, pdTRUE, portMAX_DELAY);

        auto res = afe_iface_->fetch_with_delay(afe_data_, portMAX_DELAY);
        if ((xEventGroupGetBits(event_group_) & PROCESSOR_RUNNING) == 0) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        if (res == nullptr || res->ret_value == ESP_FAIL) {
            if (res != nullptr) {
                ESP_LOGI(TAG, "Error code: %d", res->ret_value);
            }
            // A failing fetch can return immediately; never busy-spin on CPU1.
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }

        if (recover_pending_.exchange(false, std::memory_order_relaxed)) {
            RecoverFromImpulse();
        }

        const int64_t now_us = esp_timer_get_time();
        const bool suppress = now_us < suppress_until_us_.load(std::memory_order_relaxed);
        const bool mute = now_us < mute_until_us_.load(std::memory_order_relaxed);

        // VAD state change。冲击还没判定完时不要报人声，否则关门、拍手会把播报打断。
        if (suppress) {
            if (is_speaking_ && vad_state_change_callback_) {
                is_speaking_ = false;
                vad_state_change_callback_(false);
            }
        } else if (vad_state_change_callback_) {
            if (res->vad_state == VAD_SPEECH && !is_speaking_) {
                is_speaking_ = true;
                vad_state_change_callback_(true);
            } else if (res->vad_state == VAD_SILENCE && is_speaking_) {
                is_speaking_ = false;
                vad_state_change_callback_(false);
            }
        }

        if (output_callback_) {
            size_t samples = res->data_size / sizeof(int16_t);
            if (mute && aec_enabled_.load(std::memory_order_relaxed) &&
                samples > 0 && res->data != nullptr) {
                std::fill(res->data, res->data + samples, 0);
            } else if (!aec_enabled_.load(std::memory_order_relaxed) &&
                       samples > 0 && res->data != nullptr) {
                // 只抬高送去识别的人声。AEC 打开时不改电平，避免影响回声抵消。
                for (size_t i = 0; i < samples; ++i) {
                    int32_t sample = static_cast<int32_t>(res->data[i]) * 3 / 2;
                    if (sample > 32767) {
                        sample = 32767;
                    } else if (sample < -32768) {
                        sample = -32768;
                    }
                    res->data[i] = static_cast<int16_t>(sample);
                }
            }

            // Add data to buffer
            output_buffer_.insert(output_buffer_.end(), res->data, res->data + samples);
            
            // Output complete frames when buffer has enough data
            while (output_buffer_.size() >= frame_samples_) {
                if (output_buffer_.size() == frame_samples_) {
                    // If buffer size equals frame size, move the entire buffer
                    output_callback_(std::move(output_buffer_));
                    output_buffer_.clear();
                    output_buffer_.reserve(frame_samples_);
                } else {
                    // If buffer size exceeds frame size, copy one frame and remove it
                    output_callback_(std::vector<int16_t>(output_buffer_.begin(), output_buffer_.begin() + frame_samples_));
                    output_buffer_.erase(output_buffer_.begin(), output_buffer_.begin() + frame_samples_);
                }
            }
        }
        // fetch_with_delay returns immediately when the AFE feed ring has a
        // backlog. Without a yield this task monopolizes CPU1, IDLE1 never
        // runs and task_wdt fires (the UI looks frozen during network stalls).
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

void AfeAudioProcessor::EnableDeviceAec(bool enable) {
    ApplyAec(enable, false);
}

void AfeAudioProcessor::ApplyAec(bool enable, bool preserve_vad) {
    if (enable) {
#if CONFIG_USE_DEVICE_AEC
        if (!codec_ || !codec_->input_reference()) {
            ESP_LOGW(TAG, "Device AEC requested but no reference channel is configured");
            return;
        }
        // 打断要靠 VAD 看出“消完回声后还有人声”。关掉 VAD 就只剩服务器回传，
        // 本地不会停播。
        aec_enabled_.store(true, std::memory_order_relaxed);
        const int aec_ret = afe_iface_->enable_aec(afe_data_);
        const int vad_ret = afe_iface_->enable_vad(afe_data_);
        // 播放时不降噪。NSNet 会削掉「小」的声母，命令词就对不上。
        if (ns_enabled_) {
            afe_iface_->disable_ns(afe_data_);
        }
        // The user can already be speaking when the local cue starts.
        if (!preserve_vad) {
            is_speaking_ = false;
            afe_iface_->reset_vad(afe_data_);
        }
        ESP_LOGI(TAG, "Device AEC on (aec=%d vad=%d)", aec_ret, vad_ret);
#else
        ESP_LOGE(TAG, "Device AEC is not supported");
#endif
    } else {
        aec_enabled_.store(false, std::memory_order_relaxed);
        if (codec_ != nullptr && codec_->input_reference()) {
            afe_iface_->disable_aec(afe_data_);
        }
        afe_iface_->enable_vad(afe_data_);
        if (ns_enabled_) {
            afe_iface_->disable_ns(afe_data_);
        }
    }
}
