#include "audio_codec.h"
#include "board.h"
#include "settings.h"

#include <esp_log.h>
#include <esp_timer.h>
#include <cstring>
#include <driver/i2s_common.h>

#define TAG "AudioCodec"

AudioCodec::AudioCodec() {
}

AudioCodec::~AudioCodec() {
    if (volume_save_timer_ != nullptr) {
        esp_timer_stop(volume_save_timer_);
        esp_timer_delete(volume_save_timer_);
        volume_save_timer_ = nullptr;
    }
    if (volume_save_pending_) {
        PersistOutputVolume();
    }
}

void AudioCodec::PersistOutputVolume() {
    volume_save_pending_ = false;
    Settings settings("audio", true);
    settings.SetInt("output_volume", output_volume_);
}

void AudioCodec::OutputData(std::vector<int16_t>& data) {
    Write(data.data(), data.size());
}

bool AudioCodec::InputData(std::vector<int16_t>& data) {
    int samples = Read(data.data(), data.size());
    if (samples > 0) {
        return true;
    }
    return false;
}

void AudioCodec::Start() {
    Settings settings("audio", false);
    output_volume_ = settings.GetInt("output_volume", output_volume_);
    if (output_volume_ <= 0) {
        ESP_LOGW(TAG, "Output volume value (%d) is too small, setting to default (10)", output_volume_);
        output_volume_ = 10;
    }

    if (tx_handle_ != nullptr) {
        ESP_ERROR_CHECK(i2s_channel_enable(tx_handle_));
    }

    if (rx_handle_ != nullptr) {
        ESP_ERROR_CHECK(i2s_channel_enable(rx_handle_));
    }

    EnableInput(true);
    EnableOutput(true);
    ESP_LOGI(TAG, "Audio codec started");
}

void AudioCodec::SetOutputVolume(int volume) {
    output_volume_ = volume;
    ESP_LOGI(TAG, "Set output volume to %d", output_volume_);

    // 按住音量键会连续写入。等松手后再落 NVS，避免每档都擦写。
    if (volume_save_timer_ == nullptr) {
        const esp_timer_create_args_t args = {
            .callback = [](void* arg) {
                static_cast<AudioCodec*>(arg)->PersistOutputVolume();
            },
            .arg = this,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "vol_save",
            .skip_unhandled_events = true,
        };
        if (esp_timer_create(&args, &volume_save_timer_) != ESP_OK) {
            PersistOutputVolume();
            return;
        }
    }
    esp_timer_stop(volume_save_timer_);
    volume_save_pending_ = true;
    esp_timer_start_once(volume_save_timer_, 400 * 1000);
}

void AudioCodec::EnableInput(bool enable) {
    if (enable == input_enabled_) {
        return;
    }
    input_enabled_ = enable;
    ESP_LOGI(TAG, "Set input enable to %s", enable ? "true" : "false");
}

void AudioCodec::EnableOutput(bool enable) {
    if (enable == output_enabled_) {
        return;
    }
    output_enabled_ = enable;
    ESP_LOGI(TAG, "Set output enable to %s", enable ? "true" : "false");
}
