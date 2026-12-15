#include "box_audio_codec.h"
#include "application.h"
#include "config.h"

#include <esp_log.h>
#include <algorithm>
#include <driver/i2c_master.h>
#include <driver/i2s_tdm.h>
#include <inttypes.h>

#define TAG "BoxAudioCodec"

namespace {
// 按键、后台和音量条用的是用户音量。芯片和下面的咪头、参考增益仍按原来的刻度标定。
// 原来的 75 改作用户 50：0–50 均分芯片 0–75，50–100 均分芯片 75–100。
int CodecVolumeFor(int volume) {
    if (volume <= 0) {
        return 0;
    }
    if (volume >= 100) {
        return 100;
    }
    if (volume <= 50) {
        return 1 + ((volume - 1) * 74 * 2 + 49) / (49 * 2);
    }
    return 75 + (volume - 50) / 2;
}

// 喇叭音量大约每格 0.5dB。音量 90 对齐 30dB。
// 再往上只按 0.5dB/格收咪头，跟人声一起被削掉的部分不要比喇叭升得多。
// 原先每格收 1.2dB，音量拉满后人声小一截，「小慧小慧」就认不出。
float MicGainForVolume(int volume) {
    float gain = volume >= 90
        ? 30.f - (volume - 90) * 0.5f
        : 30.f + (90 - volume) * 0.4f;
    if (gain < 21.f) {
        gain = 21.f;
    }
    if (gain > 37.5f) {
        gain = 37.5f;
    }
    return gain;
}

// 回采取在音量之后。低音量把参考补上来，避免掉进底噪。
// 80 以上参考要跟着咪头，保持大约 18dB 差距。差距拉大时回声比参考响，高音量消不干净。
// 播放时砍 12dB（原先 18dB 太狠，人声被压到 AGC 门限以下，必须大声喊才能打断）。
// 音量 48 下回声余量比 70 大，先测 12dB；若 AEC 消不干净再回 14-15dB。
constexpr float kPlaybackMicCutDb = 12.f;
// 喇叭每格约 0.5dB。播报时固定低 6dB：回声比人声高 30dB，最响的字还会失真漏回声，
// 按人声动态压喇叭分不清，没人说话也会忽大忽小。
constexpr int kPlaybackDuckSteps = 12;

float RefGainForVolume(int volume) {
    float gain = static_cast<float>(AUDIO_AEC_REF_GAIN_DB);
    if (volume < 80) {
        gain += (90 - volume) * 1.0f;
    } else {
        gain = MicGainForVolume(volume) - 18.f;
    }
    if (gain < 0.f) {
        gain = 0.f;
    }
    if (gain > 18.f) {
        gain = 18.f;
    }
    return gain;
}
}

BoxAudioCodec::BoxAudioCodec(void* i2c_master_handle, int input_sample_rate, int output_sample_rate,
    gpio_num_t mclk, gpio_num_t bclk, gpio_num_t ws, gpio_num_t dout, gpio_num_t din,
    gpio_num_t pa_pin, uint8_t es8311_addr, uint8_t es7210_addr, bool input_reference) {
    duplex_ = true; // 是否双工
    input_reference_ = input_reference; // 是否使用参考输入，实现回声消除
    // 参考打开时三路：MIC1、MIC2、MIC3。AFE 由此排成 MMR。
    input_channels_ = input_reference_ ? 3 : 1;
    input_sample_rate_ = input_sample_rate;
    output_sample_rate_ = output_sample_rate;

    CreateDuplexChannels(mclk, bclk, ws, dout, din);

    // Do initialize of related interface: data_if, ctrl_if and gpio_if
    audio_codec_i2s_cfg_t i2s_cfg = {
        .port = I2S_NUM_0,
        .rx_handle = rx_handle_,
        .tx_handle = tx_handle_,
    };
    data_if_ = audio_codec_new_i2s_data(&i2s_cfg);
    assert(data_if_ != NULL);

    // Output
    audio_codec_i2c_cfg_t i2c_cfg = {
        .port = (i2c_port_t)1,
        .addr = es8311_addr,
        .bus_handle = i2c_master_handle,
    };
    out_ctrl_if_ = audio_codec_new_i2c_ctrl(&i2c_cfg);
    assert(out_ctrl_if_ != NULL);

    gpio_if_ = audio_codec_new_gpio();
    assert(gpio_if_ != NULL);

    es8311_codec_cfg_t es8311_cfg = {};
    es8311_cfg.ctrl_if = out_ctrl_if_;
    es8311_cfg.gpio_if = gpio_if_;
    es8311_cfg.codec_mode = ESP_CODEC_DEV_WORK_MODE_DAC;
    es8311_cfg.pa_pin = pa_pin;
    es8311_cfg.use_mclk = true;
    es8311_cfg.hw_gain.pa_voltage = 3.3;  //默认是5.0
    es8311_cfg.hw_gain.codec_dac_voltage = 3.3;
    out_codec_if_ = es8311_codec_new(&es8311_cfg);
    assert(out_codec_if_ != NULL);

    esp_codec_dev_cfg_t dev_cfg = {
        .dev_type = ESP_CODEC_DEV_TYPE_OUT,
        .codec_if = out_codec_if_,
        .data_if = data_if_,
    };
    output_dev_ = esp_codec_dev_new(&dev_cfg);
    assert(output_dev_ != NULL);

    // Input
    ESP_LOGI(TAG, "Initialize ES7210 input codec: addr=0x%02X sample_rate=%d mclk=%d bclk=%d ws=%d din=%d reference=%d",
             es7210_addr, input_sample_rate_, (int)mclk, (int)bclk, (int)ws, (int)din, input_reference_);
    i2c_cfg.addr = es7210_addr;
    in_ctrl_if_ = audio_codec_new_i2c_ctrl(&i2c_cfg);
    if (in_ctrl_if_ == NULL) {
        ESP_LOGE(TAG, "ES7210 I2C ctrl init failed (addr=0x%02X)", es7210_addr);
    } else {
        es7210_codec_cfg_t es7210_cfg = {};
        es7210_cfg.ctrl_if = in_ctrl_if_;
        es7210_cfg.master_mode = false;
        // 少于 3 路时 ES7210 停在立体声 I2S，MIC3 不会出现在数据线上。MIC4 悬空，不要开。
        es7210_cfg.mic_selected = input_reference_
            ? (ES7210_SEL_MIC1 | ES7210_SEL_MIC2 | ES7210_SEL_MIC3)
            : ES7210_SEL_MIC1;
        es7210_cfg.mclk_src = ES7210_MCLK_FROM_PAD;
        es7210_cfg.mclk_div = I2S_MCLK_MULTIPLE_256;
        ESP_LOGI(TAG, "ES7210 cfg: slave mode, mic=0x%02X, mclk from pad, mclk_div=%d",
                 es7210_cfg.mic_selected, es7210_cfg.mclk_div);
        in_codec_if_ = es7210_codec_new(&es7210_cfg);
        if (in_codec_if_ == NULL) {
            ESP_LOGE(TAG, "ES7210 codec open failed (addr=0x%02X), input disabled", es7210_addr);
            audio_codec_delete_ctrl_if(in_ctrl_if_);
            in_ctrl_if_ = NULL;
        } else {
            ESP_LOGI(TAG, "ES7210 codec interface created");
            dev_cfg.dev_type = ESP_CODEC_DEV_TYPE_IN;
            dev_cfg.codec_if = in_codec_if_;
            input_dev_ = esp_codec_dev_new(&dev_cfg);
            if (input_dev_ == NULL) {
                ESP_LOGE(TAG, "ES7210 input dev create failed, input disabled");
                audio_codec_delete_codec_if(in_codec_if_);
                audio_codec_delete_ctrl_if(in_ctrl_if_);
                in_codec_if_ = NULL;
                in_ctrl_if_ = NULL;
            }
        }
    }

    if (input_dev_ != NULL) {
        ESP_LOGI(TAG, "BoxAudioDevice initialized (duplex)");
    } else {
        ESP_LOGW(TAG, "BoxAudioDevice initialized (output only, ES7210 unavailable)");
    }
}

BoxAudioCodec::~BoxAudioCodec() {
    if (output_dev_ != nullptr) {
        ESP_ERROR_CHECK(esp_codec_dev_close(output_dev_));
        esp_codec_dev_delete(output_dev_);
    }
    if (input_dev_ != nullptr) {
        ESP_ERROR_CHECK(esp_codec_dev_close(input_dev_));
        esp_codec_dev_delete(input_dev_);
    }

    if (in_codec_if_ != nullptr) {
        audio_codec_delete_codec_if(in_codec_if_);
    }
    if (in_ctrl_if_ != nullptr) {
        audio_codec_delete_ctrl_if(in_ctrl_if_);
    }
    audio_codec_delete_codec_if(out_codec_if_);
    audio_codec_delete_ctrl_if(out_ctrl_if_);
    audio_codec_delete_gpio_if(gpio_if_);
    audio_codec_delete_data_if(data_if_);
}

void BoxAudioCodec::CreateDuplexChannels(gpio_num_t mclk, gpio_num_t bclk, gpio_num_t ws, gpio_num_t dout, gpio_num_t din) {
    assert(input_sample_rate_ == output_sample_rate_);

    i2s_chan_config_t chan_cfg = {
        .id = I2S_NUM_0,
        .role = I2S_ROLE_MASTER,
        .dma_desc_num = AUDIO_CODEC_DMA_DESC_NUM,
        .dma_frame_num = AUDIO_CODEC_DMA_FRAME_NUM,
        .auto_clear_after_cb = true,
        .auto_clear_before_cb = false,
        .intr_priority = 0,
    };
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &tx_handle_, &rx_handle_));

    i2s_std_config_t std_cfg = {
        .clk_cfg = {
            .sample_rate_hz = (uint32_t)output_sample_rate_,
            .clk_src = I2S_CLK_SRC_DEFAULT,
            .ext_clk_freq_hz = 0,
            .mclk_multiple = I2S_MCLK_MULTIPLE_256
        },
        .slot_cfg = {
            .data_bit_width = I2S_DATA_BIT_WIDTH_16BIT,
            .slot_bit_width = I2S_SLOT_BIT_WIDTH_AUTO,
            .slot_mode = I2S_SLOT_MODE_STEREO,
            .slot_mask = I2S_STD_SLOT_BOTH,
            .ws_width = I2S_DATA_BIT_WIDTH_16BIT,
            .ws_pol = false,
            .bit_shift = true,
            .left_align = true,
            .big_endian = false,
            .bit_order_lsb = false
        },
        .gpio_cfg = {
            .mclk = mclk,
            .bclk = bclk,
            .ws = ws,
            .dout = dout,
            .din = I2S_GPIO_UNUSED,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false
            }
        }
    };

    i2s_tdm_config_t tdm_cfg = {
        .clk_cfg = {
            .sample_rate_hz = (uint32_t)input_sample_rate_,
            .clk_src = I2S_CLK_SRC_DEFAULT,
            .ext_clk_freq_hz = 0,
            .mclk_multiple = I2S_MCLK_MULTIPLE_256,
            .bclk_div = 8,
        },
        .slot_cfg = {
            .data_bit_width = I2S_DATA_BIT_WIDTH_16BIT,
            .slot_bit_width = I2S_SLOT_BIT_WIDTH_AUTO,
            .slot_mode = I2S_SLOT_MODE_STEREO,
            .slot_mask = i2s_tdm_slot_mask_t(I2S_TDM_SLOT0 | I2S_TDM_SLOT1 | I2S_TDM_SLOT2 | I2S_TDM_SLOT3),
            .ws_width = I2S_TDM_AUTO_WS_WIDTH,
            .ws_pol = false,
            .bit_shift = true,
            .left_align = false,
            .big_endian = false,
            .bit_order_lsb = false,
            .skip_mask = false,
            .total_slot = I2S_TDM_AUTO_SLOT_NUM
        },
        .gpio_cfg = {
            .mclk = mclk,
            .bclk = bclk,
            .ws = ws,
            .dout = I2S_GPIO_UNUSED,
            .din = din,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false
            }
        }
    };

    ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx_handle_, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_init_tdm_mode(rx_handle_, &tdm_cfg));
    ESP_LOGI(TAG, "Duplex channels created");
}

bool BoxAudioCodec::ApplyCaptureGains() {
    if (input_dev_ == nullptr) {
        return false;
    }
    const int codec_volume = CodecVolumeFor(output_volume_);
    float mic_gain = MicGainForVolume(codec_volume);
    if (playback_capture_) {
        // 音量 70、38dB 时光回声就到两万多，一喊就削顶，AEC 消不掉，人声也没了。
        mic_gain = std::max(0.f, mic_gain - kPlaybackMicCutDb);
    }
    const float ref_gain = RefGainForVolume(codec_volume);
    int ret;
    if (input_reference_) {
        ret = esp_codec_dev_set_in_channel_gain(input_dev_, ES7210_SEL_MIC1, mic_gain);
        if (ret == ESP_CODEC_DEV_OK) {
            ret = esp_codec_dev_set_in_channel_gain(input_dev_, ES7210_SEL_MIC2, mic_gain);
        }
        if (ret == ESP_CODEC_DEV_OK) {
            ret = esp_codec_dev_set_in_channel_gain(input_dev_, ES7210_SEL_MIC3, ref_gain);
        }
    } else {
        ret = esp_codec_dev_set_in_channel_gain(input_dev_, ES7210_SEL_MIC1, mic_gain);
    }
    if (ret != ESP_CODEC_DEV_OK) {
        ESP_LOGW(TAG, "Capture gain update failed: ret=%d vol=%d", ret, output_volume_);
        return false;
    }
    ESP_LOGI(TAG, "Capture gain vol=%d codec=%d mic=%d dB ref=%d dB%s",
             output_volume_, codec_volume,
             static_cast<int>(mic_gain + 0.5f), static_cast<int>(ref_gain + 0.5f),
             playback_capture_ ? " (playback)" : "");
    return true;
}

void BoxAudioCodec::SetPlaybackCapture(bool active) {
    std::lock_guard<std::mutex> lock(data_if_mutex_);
    if (playback_capture_ == active) {
        return;
    }
    playback_capture_ = active;
    if (input_enabled_) {
        ApplyCaptureGains();
    }
}

int BoxAudioCodec::EffectiveOutputVolume() const {
    const int codec_volume = CodecVolumeFor(output_volume_);
    return playback_duck_.load(std::memory_order_relaxed)
        ? std::max(0, codec_volume - kPlaybackDuckSteps)
        : codec_volume;
}

void BoxAudioCodec::SetPlaybackDuck(bool duck) {
    if (output_dev_ == nullptr || playback_duck_.exchange(duck) == duck) {
        return;
    }
    if (output_enabled_) {
        esp_codec_dev_set_out_vol(output_dev_, EffectiveOutputVolume());
    }
    ESP_LOGI(TAG, "Playback volume %d%s", EffectiveOutputVolume(), duck ? " (speaking)" : "");
}

void BoxAudioCodec::SetOutputVolume(int volume) {
    {
        std::lock_guard<std::mutex> lock(data_if_mutex_);
        // 喇叭空闲后输出会关掉。这时再写寄存器会失败并复位，音量只先记下，
        // 下次 EnableOutput 会按 output_volume_ 重新设上。
        if (output_enabled_ && output_dev_ != nullptr) {
            const int codec_volume = CodecVolumeFor(volume);
            const int applied = playback_duck_.load(std::memory_order_relaxed)
                ? std::max(0, codec_volume - kPlaybackDuckSteps)
                : codec_volume;
            ESP_ERROR_CHECK(esp_codec_dev_set_out_vol(output_dev_, applied));
        }
        AudioCodec::SetOutputVolume(volume);
        if (input_enabled_) {
            ApplyCaptureGains();
        }
    }
    Application::GetInstance().GetAudioService().IgnoreBargeInAfterVolumeChange();
}

void BoxAudioCodec::EnableInput(bool enable) {
    if (input_dev_ == nullptr) {
        if (enable) {
            ESP_LOGW(TAG, "EnableInput ignored: ES7210 not available");
        }
        return;
    }
    std::lock_guard<std::mutex> lock(data_if_mutex_);
    if (enable == input_enabled_) {
        return;
    }
    if (enable) {
        // 4 slot 才能罩住 MIC3。掩码 MIC1|MIC2|MIC3，DMA 按槽序打成三路，对应 MMR。
        const uint16_t channel_mask = input_reference_
            ? (ES7210_SEL_MIC1 | ES7210_SEL_MIC2 | ES7210_SEL_MIC3)
            : ES7210_SEL_MIC1;
        esp_codec_dev_sample_info_t fs = {
            .bits_per_sample = 16,
            .channel = static_cast<uint8_t>(input_reference_ ? 4 : 1),
            .channel_mask = channel_mask,
            .sample_rate = (uint32_t)output_sample_rate_,
            .mclk_multiple = I2S_MCLK_MULTIPLE_256,
        };
        ESP_LOGI(TAG, "Opening ES7210 input: rate=%" PRIu32 " bits=%d channels=%d mask=0x%lx mclk_multiple=%d",
                 fs.sample_rate, fs.bits_per_sample, fs.channel, (unsigned long)fs.channel_mask,
                 fs.mclk_multiple);
        int ret = esp_codec_dev_open(input_dev_, &fs);
        if (ret != ESP_CODEC_DEV_OK) {
            ESP_LOGE(TAG, "ES7210 input open failed: ret=%d; MICBIAS will stay off", ret);
            esp_codec_dev_close(input_dev_);
            return;
        }
        if (!ApplyCaptureGains()) {
            esp_codec_dev_close(input_dev_);
            return;
        }
        ESP_LOGI(TAG, "ES7210 input enabled; MICBIAS should be present now");
    } else {
        int ret = esp_codec_dev_close(input_dev_);
        if (ret != ESP_CODEC_DEV_OK) {
            ESP_LOGW(TAG, "ES7210 input close returned %d", ret);
        } else {
            ESP_LOGI(TAG, "ES7210 input disabled");
        }
    }
    AudioCodec::EnableInput(enable);
}

void BoxAudioCodec::EnableOutput(bool enable) {
    std::lock_guard<std::mutex> lock(data_if_mutex_);
    if (enable == output_enabled_) {
        return;
    }
    if (enable) {
        // Play 16bit 1 channel
        esp_codec_dev_sample_info_t fs = {
            .bits_per_sample = 16,
            .channel = 1,
            .channel_mask = 0,
            .sample_rate = (uint32_t)output_sample_rate_,
            .mclk_multiple = 0,
        };
        const int ret = esp_codec_dev_open(output_dev_, &fs);
        if (ret != ESP_CODEC_DEV_OK) {
            ESP_LOGE(TAG, "ES8311 output open failed: %d", ret);
            esp_codec_dev_close(output_dev_);
            return;
        }
        ESP_ERROR_CHECK(esp_codec_dev_set_out_vol(output_dev_, EffectiveOutputVolume()));
    } else {
        ESP_ERROR_CHECK(esp_codec_dev_close(output_dev_));
    }
    AudioCodec::EnableOutput(enable);
}

int BoxAudioCodec::Read(int16_t* dest, int samples) {
    if (input_enabled_) {
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_codec_dev_read(input_dev_, (void*)dest, samples * sizeof(int16_t)));
    }
    return samples;
}

int BoxAudioCodec::Write(const int16_t* data, int samples) {
    std::lock_guard<std::mutex> lock(data_if_mutex_);
    if (output_enabled_) {
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_codec_dev_write(output_dev_, (void*)data, samples * sizeof(int16_t)));
    }
    return samples;
}