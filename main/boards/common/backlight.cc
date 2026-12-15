#include "backlight.h"
#include "settings.h"

#include <esp_log.h>
#include <driver/ledc.h>

#define TAG "Backlight"


Backlight::Backlight() {
    // 创建背光渐变定时器
    const esp_timer_create_args_t timer_args = {
        .callback = [](void* arg) {
            auto self = static_cast<Backlight*>(arg);
            self->OnTransitionTimer();
        },
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "backlight_timer",
        .skip_unhandled_events = true,
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &transition_timer_));
}

Backlight::~Backlight() {
    if (transition_timer_ != nullptr) {
        esp_timer_stop(transition_timer_);
        esp_timer_delete(transition_timer_);
    }
}

void Backlight::RestoreBrightness() {
    // Load brightness from settings
    Settings settings("display");  
    int saved_brightness = settings.GetInt("brightness", 75);
    
    // 检查亮度值是否为0或过小，设置默认值
    if (saved_brightness <= 5) {
        ESP_LOGW(TAG, "Brightness value (%d) is too small, setting to default (10)", saved_brightness);
        saved_brightness = 5;  // 设置一个较低的默认值
    }
    SetBrightness(saved_brightness);
}

void Backlight::SetBrightnessCeiling(uint8_t ceiling) {
    if (ceiling < 5) {
        ceiling = 5;
    }
    if (ceiling > 100) {
        ceiling = 100;
    }
    if (brightness_ceiling_ == ceiling) {
        return;
    }
    brightness_ceiling_ = ceiling;
    if (target_brightness_ > brightness_ceiling_) {
        SetBrightness(brightness_ceiling_, false);
    }
}

void Backlight::SetBrightness(uint8_t brightness, bool permanent, uint32_t transition_ms) {
    if (forced_off_) {
        return;
    }
    if (brightness > 100) {
        brightness = 100;
    }
    if (brightness > 0 && brightness < 5) {
        brightness = 5;
    }
    if (brightness > brightness_ceiling_) {
        brightness = brightness_ceiling_;
    }

    if (brightness_ == brightness) {
        return;
    }

    if (permanent) {
        Settings settings("display", true);
        settings.SetInt("brightness", brightness);
    }

    target_brightness_ = brightness;
    step_ = (target_brightness_ > brightness_) ? 1 : -1;
    uint8_t delta = target_brightness_ > brightness_
        ? target_brightness_ - brightness_
        : brightness_ - target_brightness_;
    transition_interval_us_ = 5 * 1000;
    if (transition_ms > 0 && delta > 0) {
        uint32_t interval_us = (transition_ms * 1000) / delta;
        transition_interval_us_ = interval_us < 5 * 1000 ? 5 * 1000 : interval_us;
    }

    if (transition_timer_ != nullptr) {
        esp_timer_stop(transition_timer_);
        esp_timer_start_periodic(transition_timer_, transition_interval_us_);
    }
    ESP_LOGI(TAG, "Set brightness to %d, transition=%ums", brightness, transition_ms);
}

void Backlight::ForceOff() {
    forced_off_ = true;
    if (transition_timer_ != nullptr) {
        esp_timer_stop(transition_timer_);
    }
    brightness_ = 0;
    target_brightness_ = 0;
    SetBrightnessImpl(0);
    ESP_LOGI(TAG, "Backlight forced off");
}

void Backlight::ForceOn(uint8_t brightness) {
    forced_off_ = false;
    brightness_ = 0xFF;
    SetBrightness(brightness, false);
}

void Backlight::OnTransitionTimer() {
    if (forced_off_) {
        esp_timer_stop(transition_timer_);
        return;
    }
    if (brightness_ == target_brightness_) {
        esp_timer_stop(transition_timer_);
        return;
    }

    brightness_ += step_;
    SetBrightnessImpl(brightness_);

    if (brightness_ == target_brightness_) {
        esp_timer_stop(transition_timer_);
    }
}

PwmBacklight::PwmBacklight(gpio_num_t pin, bool output_invert, uint32_t freq_hz) : Backlight() {
    // 待机浅睡时背光要保持微亮：APB 在浅睡时会停，只能用 XTAL。
    // S3 的 LEDC 定时器共用一个时钟源，摄像头 XCLK、补光灯也得用 XTAL。
    const ledc_timer_config_t backlight_timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = freq_hz, //背光pwm频率需要高一点，防止电感啸叫
        .clk_cfg = LEDC_USE_XTAL_CLK,
        .deconfigure = false
    };
    ESP_ERROR_CHECK(ledc_timer_config(&backlight_timer));

    // Setup LEDC peripheral for PWM backlight control
    const ledc_channel_config_t backlight_channel = {
        .gpio_num = pin,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0,
        .sleep_mode = LEDC_SLEEP_MODE_KEEP_ALIVE,
        .flags = {
            .output_invert = output_invert,
        }
    };
    ESP_ERROR_CHECK(ledc_channel_config(&backlight_channel));
}

PwmBacklight::~PwmBacklight() {
    ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
}

void PwmBacklight::SetBrightnessImpl(uint8_t brightness) {
    // LEDC resolution set to 10bits, thus: 100% = 1023
    uint32_t duty_cycle = (1023 * brightness) / 100;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty_cycle);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

