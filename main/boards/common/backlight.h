#pragma once

#include <cstdint>
#include <functional>

#include <driver/gpio.h>
#include <esp_timer.h>


class Backlight {
public:
    Backlight();
    ~Backlight();

    void RestoreBrightness();
    void SetBrightness(uint8_t brightness, bool permanent = false, uint32_t transition_ms = 0);
    /** 立刻拉到目标亮度，并挡住之后再被点亮。关机用。 */
    void ForceOff();
    /** 解除 ForceOff，并点到指定亮度。关机后充电画面用。 */
    void ForceOn(uint8_t brightness);
    /** 低电量时限制背光上限；100 表示不额外限制。 */
    void SetBrightnessCeiling(uint8_t ceiling);
    inline uint8_t brightness() const { return brightness_; }
    inline uint8_t target_brightness() const { return target_brightness_; }
    inline uint8_t brightness_ceiling() const { return brightness_ceiling_; }

protected:
    void OnTransitionTimer();
    virtual void SetBrightnessImpl(uint8_t brightness) = 0;

    esp_timer_handle_t transition_timer_ = nullptr;
    uint8_t brightness_ = 0;
    uint8_t target_brightness_ = 0;
    uint8_t brightness_ceiling_ = 100;
    uint8_t step_ = 1;
    bool forced_off_ = false;
    uint32_t transition_interval_us_ = 5 * 1000;
};


class PwmBacklight : public Backlight {
public:
    PwmBacklight(gpio_num_t pin, bool output_invert = false, uint32_t freq_hz = 25000);
    ~PwmBacklight();

    void SetBrightnessImpl(uint8_t brightness) override;
};
