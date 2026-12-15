#pragma once
#include <vector>
#include <functional>
#include <utility>
#include <algorithm>

#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_log.h>
#include <driver/gpio.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>

#include "config.h"
#include "settings.h"
#if ENABLE_PCA9557
#include "pca9557.h"
#endif

#define POWER_MANAGER_USE_ADC ENABLE_BATTERY_ADC


class PowerManager {
private:
    esp_timer_handle_t timer_handle_ = nullptr;
    std::function<void(bool)> on_charging_status_changed_;
    std::function<void(bool)> on_low_battery_status_changed_;
    std::function<void()> on_critical_battery_;
    std::function<void(uint32_t)> on_battery_level_changed_;
    std::function<bool()> charging_reader_;

    gpio_num_t charging_pin_ = GPIO_NUM_NC;
    std::vector<uint16_t> soc_adc_window_;
    uint32_t raw_level_ = 0;
    uint32_t battery_level_ = 0;
    bool soc_initialized_ = false;
    int64_t last_soc_change_us_ = 0;
    bool empty_lock_ = false;
    bool critical_notified_ = false;
    bool priming_ = false;
    bool is_charging_ = false;
    bool is_charge_full_ = false;
    bool is_low_battery_ = false;
    bool charge_candidate_valid_ = false;
    bool charge_candidate_ = false;
    int charge_candidate_ticks_ = 0;
    /** 拔插充电线后暂停采样，避免跌落电压灌进电量窗口。5ms 一轮，800 次约 4 秒。 */
    int charge_settle_ticks_ = 0;
    int pending_adc_ = 0;
    int pending_count_ = 0;
    int ticks_ = 0;
    /** 5ms 轮询下：样本不满 3 个时大约每 1 秒再采一次。平时每 2 秒采一次。 */
    const int kBatteryAdcInterval = 200;
    const int kBatteryAdcDataCount = 3;
    static constexpr uint32_t kWarnBatteryLevel = 5;
    static constexpr uint32_t kCriticalBatteryLevel = 2;
    /** 约 2s 一个点，10 点大约 20s。用电量窗口的中值，单次拔线毛刺不会把百分比拉垮。 */
    static constexpr size_t kSocWindow = 10;
    /** 相对中值偏离超过约 0.32V 先丢掉。连续 4 次才承认电压真的变了。 */
    static constexpr int kAdcOutlier = 200;

    /** GPIO3 / ADC1_CH2：电池 1/2 分压。 */
    static constexpr adc_channel_t kBatteryAdcChannel = ADC_CHANNEL_2;
    int last_adc_value_ = 0;

    adc_oneshot_unit_handle_t adc_handle_ = nullptr;
    adc_cali_handle_t adc_cali_handle_ = nullptr;

    bool ReadAdcRaw(int* adc_value) {
        if (adc_handle_ == nullptr || adc_value == nullptr) {
            return false;
        }
        esp_err_t err = adc_oneshot_read(adc_handle_, kBatteryAdcChannel, adc_value);
        if (err != ESP_OK) {
            ESP_LOGW("PowerManager", "ADC read failed: %s", esp_err_to_name(err));
            return false;
        }
        last_adc_value_ = *adc_value;
        return true;
    }

    void CheckBatteryStatus() {
#if POWER_MANAGER_USE_ADC
        int adc_value = 0;
        if (!ReadAdcRaw(&adc_value)) {
            return;
        }
#endif

        bool new_charging_status = is_charging_;
        bool got_charge = false;
        if (charging_reader_ || charging_pin_ != GPIO_NUM_NC) {
            new_charging_status = charging_reader_
                ? charging_reader_()
                : gpio_get_level(charging_pin_) == 1;
            got_charge = true;
#if ENABLE_PCA9557
            /* TP4056：P10=CHRG 低为充电中，P14=STDBY 低为充满。 */
            if (pca9557_input_cache_valid()) {
                const uint16_t input = pca9557_get_input_cached();
                const bool chg = (input & (1U << PCA9557_PIN_CHARGING)) == 0;
                const bool full = (input & (1U << PCA9557_PIN_PGOOD)) == 0;
                is_charge_full_ = full && !chg;
            }
#endif
        }
        if (got_charge) {
            if (!charge_candidate_valid_ || new_charging_status != charge_candidate_) {
                charge_candidate_ = new_charging_status;
                charge_candidate_valid_ = true;
                charge_candidate_ticks_ = 0;
            } else if (new_charging_status != is_charging_) {
                charge_candidate_ticks_++;
                // 连续 200ms 才承认拔插，避免 CHG# 抖动时每 5ms 灌进一个电压。
                if (charge_candidate_ticks_ >= 40) {
                    is_charging_ = new_charging_status;
                    charge_candidate_ticks_ = 0;
                    charge_settle_ticks_ = 800;
                    pending_count_ = 0;
                    ESP_LOGI("PowerManager", "charging %s%s",
                             is_charging_ ? "on" : "off",
                             is_charge_full_ ? " (usb, CHG# idle)" : "");
                    if (is_charging_ || is_charge_full_) {
                        SetEmptyLockLocked(false);
                    }
                    if (on_charging_status_changed_) {
                        on_charging_status_changed_(is_charging_);
                    }
                    NotifyBatteryUiFlags();
                }
            } else {
                charge_candidate_ticks_ = 0;
            }
        }

#if ENABLE_BATTERY_ADC
        if (charge_settle_ticks_ > 0) {
            charge_settle_ticks_--;
            return;
        }

        ticks_++;
        // 5ms 轮询，400 次约 2s 采一次电量样本。
        if (ticks_ % 400 == 0) {
            // 电量用最近约 20 秒 ADC 的中值，和屏幕是同一个数。
            IngestBatterySample(adc_value);
        }
        if (soc_adc_window_.size() < static_cast<size_t>(kBatteryAdcDataCount)) {
            if (ticks_ % kBatteryAdcInterval == 0) {
                IngestBatterySample(adc_value);
            }
        }
#endif
    }

    int BatteryMillivolts(int adc_raw) const {
        int pin_mv = 0;
        if (adc_cali_handle_ != nullptr &&
            adc_cali_raw_to_voltage(adc_cali_handle_, adc_raw, &pin_mv) == ESP_OK) {
            return pin_mv * 2;
        }
        return adc_raw * 3300 * 2 / 4095;
    }

    static uint32_t MillivoltsToSoc(uint32_t battery_mv) {
        // 单节锂电，电压已经是校准后的电池毫伏。
        // 3.6–3.9V 是正常区间，显示值从 50% 起到 90%。
        // 3.3–3.6V 为 0–50%，3.9–4.15V 为 90–100%。4.15V 及以上显示 100%。
        const struct {
            uint16_t mv;
            uint8_t level;
        } levels[] = {
            {3300, 0},
            {3600, 50},
            {3800, 75},
            {3900, 90},
            {4150, 100},
        };
        const int count = static_cast<int>(sizeof(levels) / sizeof(levels[0]));

        if (battery_mv < levels[0].mv) {
            return 0;
        }
        if (battery_mv >= levels[count - 1].mv) {
            return 100;
        }
        for (int i = 0; i < count - 1; i++) {
            if (battery_mv >= levels[i].mv && battery_mv < levels[i + 1].mv) {
                float ratio = static_cast<float>(battery_mv - levels[i].mv) /
                              (levels[i + 1].mv - levels[i].mv);
                return levels[i].level +
                       static_cast<uint32_t>(ratio * (levels[i + 1].level - levels[i].level));
            }
        }
        return 0;
    }

    int WindowMedian() const {
        uint16_t tmp[kSocWindow];
        size_t count = soc_adc_window_.size();
        if (count == 0) {
            return 0;
        }
        if (count > kSocWindow) {
            count = kSocWindow;
        }
        for (size_t i = 0; i < count; ++i) {
            tmp[i] = soc_adc_window_[i];
        }
        for (size_t i = 1; i < count; ++i) {
            const uint16_t key = tmp[i];
            size_t j = i;
            while (j > 0 && tmp[j - 1] > key) {
                tmp[j] = tmp[j - 1];
                --j;
            }
            tmp[j] = key;
        }
        return tmp[count / 2];
    }

    uint32_t SmoothedSoc(int adc_value) {
        if (soc_adc_window_.size() >= 3) {
            const int median = WindowMedian();
            const int diff = adc_value - median;
            if (diff > kAdcOutlier || diff < -kAdcOutlier) {
                if (pending_count_ > 0 && adc_value - pending_adc_ <= 40 && pending_adc_ - adc_value <= 40) {
                    pending_count_++;
                } else {
                    pending_adc_ = adc_value;
                    pending_count_ = 1;
                }
                // 拔线毛刺通常只有一下。连续 4 次同样的新电压，才清掉旧窗口。
                if (pending_count_ < 4) {
                    return MillivoltsToSoc(static_cast<uint32_t>(BatteryMillivolts(median)));
                }
                pending_count_ = 0;
                soc_adc_window_.clear();
            } else {
                pending_count_ = 0;
            }
        }

        soc_adc_window_.push_back(static_cast<uint16_t>(adc_value));
        if (soc_adc_window_.size() > kSocWindow) {
            soc_adc_window_.erase(soc_adc_window_.begin());
        }
        return MillivoltsToSoc(static_cast<uint32_t>(BatteryMillivolts(WindowMedian())));
    }

    void IngestBatterySample(int adc_value) {
        ApplySocSlew(SmoothedSoc(adc_value));
    }

    void PersistSoc() {
        Settings settings("battery", true);
        settings.SetInt("soc", static_cast<int32_t>(battery_level_));
        settings.SetBool("empty_lock", empty_lock_);
    }

    void SetEmptyLockLocked(bool locked) {
        if (empty_lock_ == locked) {
            return;
        }
        empty_lock_ = locked;
        if (!locked) {
            critical_notified_ = false;
        }
        PersistSoc();
        ESP_LOGI("PowerManager", "empty_lock=%d soc=%lu raw=%lu",
                 empty_lock_ ? 1 : 0,
                 (unsigned long)battery_level_,
                 (unsigned long)raw_level_);
    }

    void NotifyBatteryUiFlags() {
        const bool discharging = !is_charging_ && !is_charge_full_;
        const bool new_low = discharging && battery_level_ <= kWarnBatteryLevel;
        if (new_low != is_low_battery_) {
            is_low_battery_ = new_low;
            if (on_low_battery_status_changed_) {
                on_low_battery_status_changed_(is_low_battery_);
            }
        }

        const bool critical = discharging && battery_level_ <= kCriticalBatteryLevel;
        if (critical && !critical_notified_) {
            critical_notified_ = true;
            SetEmptyLockLocked(true);
            if (!priming_ && on_critical_battery_) {
                on_critical_battery_();
            }
        } else if (!critical) {
            critical_notified_ = false;
        }
    }

    void ApplySocSlew(uint32_t raw) {
        raw_level_ = raw;
        const int64_t now = esp_timer_get_time();

        if (!soc_initialized_) {
            Settings settings("battery");
            empty_lock_ = settings.GetBool("empty_lock", false);
            // 以这次测量为准。NVS 里可能还留着 99%，和当前电压对不上。
            battery_level_ = raw;
            soc_initialized_ = true;
            last_soc_change_us_ = now;
            PersistSoc();
            NotifyBatteryUiFlags();
            ESP_LOGI("PowerManager", "SOC init display=%lu raw=%lu lock=%d",
                     (unsigned long)battery_level_, (unsigned long)raw_level_,
                     empty_lock_ ? 1 : 0);
            if (on_battery_level_changed_) {
                on_battery_level_changed_(battery_level_);
            }
            return;
        }

        if (raw == battery_level_) {
            NotifyBatteryUiFlags();
            return;
        }
        // 每次采样最多走 1%。拔线毛刺不能把 3.9V 一下子打到 35%。
        if (raw > battery_level_) {
            battery_level_++;
        } else {
            battery_level_--;
        }
        last_soc_change_us_ = now;
        PersistSoc();
        NotifyBatteryUiFlags();
        if (on_battery_level_changed_) {
            on_battery_level_changed_(battery_level_);
        }
    }

    void ReadBatteryAdcData(int adc_value) {
        IngestBatterySample(adc_value);
    }

public:
    PowerManager(gpio_num_t pin, std::function<bool()> charging_reader = nullptr)
        : charging_reader_(std::move(charging_reader)), charging_pin_(pin) {
#if ENABLE_BATTERY_ADC
        {
            Settings settings("battery");
            empty_lock_ = settings.GetBool("empty_lock", false);
        }
#else
        // 不测电量：固定满电，低电量提示、空电锁和低电关机都不会触发。
        raw_level_ = 100;
        battery_level_ = 100;
        soc_initialized_ = true;
#endif
        // 初始化充电引脚（9557 充电走 charging_reader，不再占用 GPIO）
        if (!charging_reader_ && charging_pin_ != GPIO_NUM_NC) {
            gpio_config_t io_conf = {};
            io_conf.intr_type = GPIO_INTR_DISABLE;
            io_conf.mode = GPIO_MODE_INPUT;
            io_conf.pin_bit_mask = (1ULL << charging_pin_);
            io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
            io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
            gpio_config(&io_conf);
        }

        // 5ms 轮询灯键；电量仍按间隔采样。不跳过事件，避免忙时漏检短按。
        esp_timer_create_args_t timer_args = {
            .callback =
                [](void* arg) {
                    PowerManager* self = static_cast<PowerManager*>(arg);
                    self->CheckBatteryStatus();
                },
            .arg = this,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "battery_check_timer",
            .skip_unhandled_events = false,
        };
        ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer_handle_));
        ESP_ERROR_CHECK(esp_timer_start_periodic(timer_handle_, 5000));

#if POWER_MANAGER_USE_ADC
        // 初始化 ADC（ESP32-S3: ADC1_CH2 = GPIO3）
        adc_oneshot_unit_init_cfg_t init_config = {
            .unit_id = ADC_UNIT_1,
            .ulp_mode = ADC_ULP_MODE_DISABLE,
        };
        ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &adc_handle_));

        adc_oneshot_chan_cfg_t chan_config = {
            .atten = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_12,
        };
        ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle_, kBatteryAdcChannel, &chan_config));

        adc_cali_curve_fitting_config_t cali_config = {
            .unit_id = ADC_UNIT_1,
            .chan = kBatteryAdcChannel,
            .atten = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_12,
        };
        if (adc_cali_create_scheme_curve_fitting(&cali_config, &adc_cali_handle_) == ESP_OK) {
            // ESP_LOGI("PowerManager", "ADC cali: eFuse curve fitting");
        } else {
            adc_cali_handle_ = nullptr;
            // ESP_LOGW("PowerManager", "ADC cali unavailable, fallback raw*3.3V");
        }
#endif
    }

    // 浅睡待机期间停掉 5ms 采样：另一个核读 ADC 时持有 rtc_spinlock，被浅睡冻住会死锁。
    void PauseSampling() {
        if (timer_handle_ == nullptr) {
            return;
        }
        esp_timer_stop(timer_handle_);
        // esp_timer_stop 不等正在跑的回调，留一点时间让本次 ADC 读取结束。
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    void ResumeSampling() {
        if (timer_handle_ != nullptr && !esp_timer_is_active(timer_handle_)) {
            esp_timer_start_periodic(timer_handle_, 5000);
        }
    }

    ~PowerManager() {
        if (timer_handle_) {
            esp_timer_stop(timer_handle_);
            esp_timer_delete(timer_handle_);
        }
        if (adc_cali_handle_) {
            adc_cali_delete_scheme_curve_fitting(adc_cali_handle_);
            adc_cali_handle_ = nullptr;
        }
        if (adc_handle_) {
            adc_oneshot_del_unit(adc_handle_);
        }
    }

    bool IsCharging() {
        if (is_charge_full_ || battery_level_ == 100) {
            return false;
        }
        return is_charging_;
    }

    bool IsChargeFull() const {
        return is_charge_full_ || battery_level_ == 100;
    }

    bool IsDischarging() {
        return !is_charging_ && !is_charge_full_;
    }

    uint8_t GetBatteryLevel() {
        return battery_level_;
    }

    uint8_t GetRawBatteryLevel() const {
        return raw_level_;
    }

    bool HasRawSoc() const {
        return soc_adc_window_.size() >= static_cast<size_t>(kBatteryAdcDataCount);
    }

    bool IsEmptyBatteryLocked() const {
        return empty_lock_;
    }

    void SetEmptyBatteryLock() {
        SetEmptyLockLocked(true);
    }

    void ClearEmptyBatteryLock() {
        SetEmptyLockLocked(false);
    }

    void PrimeBatteryReading() {
        priming_ = true;
#if ENABLE_BATTERY_ADC
        for (int i = 0; i < kBatteryAdcDataCount; ++i) {
            int adc_value = 0;
            if (!ReadAdcRaw(&adc_value)) {
                break;
            }
            ReadBatteryAdcData(adc_value);
        }
#endif
        if (charging_reader_) {
            const bool charging = charging_reader_();
            if (charging != is_charging_) {
                is_charging_ = charging;
            }
        }
        if (is_charging_ || is_charge_full_) {
            SetEmptyLockLocked(false);
        } else {
            NotifyBatteryUiFlags();
        }
        priming_ = false;
    }

    void OnLowBatteryStatusChanged(std::function<void(bool)> callback) {
        on_low_battery_status_changed_ = callback;
    }

    void OnCriticalBattery(std::function<void()> callback) {
        on_critical_battery_ = std::move(callback);
    }

    void OnChargingStatusChanged(std::function<void(bool)> callback) {
        on_charging_status_changed_ = callback;
    }

    void OnBatteryLevelChanged(std::function<void(uint32_t)> callback) {
        on_battery_level_changed_ = std::move(callback);
    }
};
