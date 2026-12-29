#include "wifi_board.h"
#include "codecs/box_audio_codec.h"
#include "display/lcd_display.h"
#include "application.h"
#include "psram_task.h"
#include "button.h"
#include "config.h"
#include "i2c_device.h"
#include "esp32_camera.h"
#include "led/gpio_led.h"
#include "mcp_server.h"
#include "power_manager.h"
#include "settings.h"
#include "Deepsleep.h"
#if ENABLE_ML307_4G
#include <at_modem.h>
#include "prefer_wifi_ml307_network.h"
#endif
#if ENABLE_TF_CARD
#include "tf_card_storage.h"
#endif
#if ENABLE_PRINTER_HTTP_SERVER && !ENABLE_ML307_4G
#include "printer_http_server.h"
#endif
#include "system_info.h"
#include "cmcc_heartbeat.h"
#include "assets/lang_config.h"
#include <esp_attr.h>
#include <cerrno>

#if ENABLE_PCA9557
/* 拉低 P15 之前写下。掉电复位后如果电源键还按着，或只剩 USB 供电，不要再锁存开机。 */
static RTC_NOINIT_ATTR uint32_t s_power_off_guard;
static constexpr uint32_t kPowerOffGuard = 0x5031354Fu;
#endif

// PCA9557 扩展 IO：补光灯、指示灯、电池使能、音量键、Power键（ENABLE_PCA9557）
extern "C" {
#if ENABLE_PCA9557
#include "pca9557.h"
#endif
#include "power_ctrl.h"
#include "printer_a4_proto.h"
}

#if ENABLE_PCA9557
extern "C" void board_camera_power_prepare(void) {
    const esp_err_t err = pca9557_camera_power_set(true);
    ESP_LOGI("CameraPwr", "P12 high: %s, wait 200 ms", esp_err_to_name(err));
    vTaskDelay(pdMS_TO_TICKS(200));
}

extern "C" void board_camera_power_release(void) {
    const esp_err_t err = pca9557_camera_power_set(false);
    ESP_LOGI("CameraPwr", "P12 low: %s", esp_err_to_name(err));
}

/* 驱动在另一个编译单元里调用上面两个函数。这里留引用，避免链接时被裁掉。 */
static void *const s_camera_power_hooks[] = {
    (void *)board_camera_power_prepare,
    (void *)board_camera_power_release,
};
#endif

#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_random.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <esp_rom_sys.h>
#include <esp_rom_gpio.h>
#include <esp_lcd_panel_vendor.h>
#include <driver/i2c_master.h>
#include <driver/gpio.h>
#include <driver/spi_common.h>
#include <driver/uart.h>
#include <mbedtls/base64.h>
#include <soc/gpio_sig_map.h>
#include <wifi_station.h>
#include <ssid_manager.h>
#include <esp_wifi.h>
#include <font_awesome.h>
#include <esp_lcd_touch_ft5x06.h>
#include <esp_lvgl_port.h>
#include <lvgl.h>
#include <cJSON.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <deque>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <vector>

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/semphr.h>
#include <freertos/task.h>


#define TAG "LichuangDevBoard"
#if ENABLE_BOOT_TRACE
#define BOARD_LOCAL_BOOT_TRACE(...) esp_rom_printf(__VA_ARGS__)
#else
#define BOARD_LOCAL_BOOT_TRACE(...) do {} while (0)
#endif

LV_FONT_DECLARE(font_puhui_20_4);
LV_FONT_DECLARE(font_awesome_20_4);

#if ENABLE_TF_CARD
namespace {
std::string BuildTfPhotoPath() {
    time_t now = time(nullptr);
    struct tm tm_now = {};
    if (now > 1700000000 && localtime_r(&now, &tm_now) != nullptr) {
        char path[64];
        snprintf(path, sizeof(path), "photos/%04d%02d%02d_%02d%02d%02d.jpg",
                 tm_now.tm_year + 1900, tm_now.tm_mon + 1, tm_now.tm_mday,
                 tm_now.tm_hour, tm_now.tm_min, tm_now.tm_sec);
        return std::string(path);
    }

    char path[64];
    snprintf(path, sizeof(path), "photos/photo_%lld.jpg", (long long)(esp_timer_get_time() / 1000));
    return std::string(path);
}
} // namespace
#endif

namespace {
// “长按 5 秒切 4G/WiFi”是主动重启，按键通常横跨复位。用它标记“本次重启是切换
// 网络模式”，开机时读到就跳过“按住对话键进配网”的判断，读完即清除。
// 存在 NVS 命名空间 network 里，与 force_4g / type / wifi_try 同级。
constexpr const char* kKeyIgnoreBootKey = "ignore_boot_key";
}  // namespace


#if ENABLE_PCA9557
/* 功放要在 I2S 时钟出来之前就拉高，否则会一直停在 mute。
 * 喇叭输出打开期间保持高，关掉输出再拉低。 */
constexpr int kAmpLeadMs = 50;

class XiaohuiAudioCodec : public BoxAudioCodec {
public:
    using BoxAudioCodec::BoxAudioCodec;

    ~XiaohuiAudioCodec() override {
        AmpOff();
    }

    void EnableOutput(bool enable) override {
        if (enable) {
            EnsureAmpOn();
            BoxAudioCodec::EnableOutput(true);
        } else {
            BoxAudioCodec::EnableOutput(false);
            AmpOff();
        }
    }

protected:
    int Write(const int16_t* data, int samples) override {
        if (output_enabled_ && samples > 0) {
            EnsureAmpOn();
        }
        return BoxAudioCodec::Write(data, samples);
    }

private:
    std::mutex amp_mu_;
    bool amp_on_ = false;

    void EnsureAmpOn() {
        if (!pca9557_has_fca9555()) return;
        bool lead = false;
        {
            std::lock_guard<std::mutex> lock(amp_mu_);
            if (amp_on_) {
                return;
            }
            if (pca9557_amp_power_set(true) != ESP_OK) {
                ESP_LOGW("XiaohuiAudio", "amp enable failed");
                return;
            }
            amp_on_ = true;
            ESP_LOGI("XiaohuiAudio", "amp on, lead %d ms", kAmpLeadMs);
            lead = true;
        }
        if (lead) {
            vTaskDelay(pdMS_TO_TICKS(kAmpLeadMs));
        }
    }

    void AmpOff() {
        std::lock_guard<std::mutex> lock(amp_mu_);
        const bool was_on = amp_on_;
        amp_on_ = false;
        pca9557_amp_power_set(false);
        if (was_on) {
            ESP_LOGI("XiaohuiAudio", "amp off");
        }
    }
};
#endif

class LichuangDevBoard : public WifiBoard {
private:
    i2c_master_bus_handle_t i2c_bus_;
    Button boot_button_;
#if ENABLE_LED_BUTTON
    std::atomic<bool> provisioning_switch_task_running_{false};
    esp_timer_handle_t led_key_timer_ = nullptr;
    bool led_key_down_ = false;
    bool led_key_long_fired_ = false;
#endif
    LcdDisplay* display_ = nullptr;
    bool display_spi_ready_ = false;
    Esp32Camera* camera_ = nullptr;
    GpioLed *led_ = nullptr;
    bool led_state = false;
    // Serializes camera capture/SCCB against TF SPI on GPIO12/13.
    std::mutex photo_bus_mutex_;
#if ENABLE_TF_CARD
    bool tf_card_camera_suspended_ = false;
    bool tf_card_i2c_paused_ = false;
#endif
    PowerManager* power_manager_ = nullptr;
    std::atomic<bool> low_battery_shutdown_{false};
    mutable std::mutex location_mutex_;
    std::string location_json_;
    std::string cell_json_;
    double location_latitude_ = 0;
    double location_longitude_ = 0;
    bool location_valid_ = false;
#if ENABLE_TF_CARD
    TfCardStorage tf_card_;
    // TF worker owns SPI/shared pins. Each request carries the photo generation
    // so a cancelled job can be dropped before any SPI transaction starts.
    struct PendingTfPhoto {
        std::shared_ptr<std::vector<uint8_t>> jpeg;
        std::string path;
        uint32_t generation = 0;
    };
    std::mutex pending_photo_mutex_;
    std::deque<PendingTfPhoto> pending_photo_queue_;
    std::atomic<uint32_t> cancelled_photo_generation_{0};
    std::atomic<int> tf_card_available_{-1};
    std::atomic<int64_t> tf_probe_retry_us_{0};
    SemaphoreHandle_t photo_save_sem_ = nullptr;
    bool photo_save_worker_started_ = false;
#endif
#if ENABLE_PCA9557
    static constexpr int kVolumeStep = 5;
    static constexpr int64_t kVolumeRepeatDelayUs = 300 * 1000;
    static constexpr int64_t kVolumeRepeatPeriodUs = 80 * 1000;
    esp_timer_handle_t volume_repeat_timer_ = nullptr;
    TaskHandle_t volume_task_ = nullptr;
    std::atomic<int> volume_dir_{0};
    std::atomic<int> volume_target_{-1};
    std::atomic<int64_t> volume_hold_start_us_{0};
    std::atomic<int64_t> volume_last_step_us_{0};
#endif
    /** 本次开机是“长按 5 秒切网络模式”主动重启造成的；用于忽略跨复位的按键 */
    bool boot_from_network_switch_ = false;
    /** 注册回调时对话键还按着（跨复位那一次）：期间的长按不再触发切模式 */
    bool cross_reset_press_active_ = false;
    /** 跨复位按压松手会产生一次单击；先备好吞掉它的标记，用户真正按下时清除 */
    bool cross_reset_click_pending_ = false;
    /** 灯键跨复位按压还按着（配网页长按切配网方式那一次）：不再重复切 */
    bool led_cross_reset_press_active_ = false;
    /** 灯键跨复位按压松手会产生一次单击：吞掉它，别在复位后误开补光灯 */
    bool led_cross_reset_click_pending_ = false;
    /** P15 / POWERENB 拉低，断开电池到 VBAT1。必须先于其它关机动作。 */
    void ReleaseBatteryLatch(void) {
#if ENABLE_PCA9557
        if (!pca9557_is_initialized()) {
            ESP_LOGW(TAG, "P15 release skipped, expander not ready");
            return;
        }
        /* 先停掉 IO4 维持任务，否则它看到 P15 低会再拉回高。 */
        power_ctrl_mark_shutdown();
        s_power_off_guard = kPowerOffGuard;
        pca9557_indicator_set(false);
        const esp_err_t err = pca9557_battery_off_confirmed(10);
        ESP_LOGI(TAG, "P15 POWERENB low: %s", esp_err_to_name(err));
#endif
    }

#if ENABLE_ML307_4G
    enum class ActiveNetwork : int {
        Unknown = 0,
        Wifi = 1,
        Cellular = 2,
    };
    std::unique_ptr<AtModem> ml307_modem_;
    std::mutex ml307_init_mutex_;
    std::atomic<bool> ml307_init_task_running_{false};
    std::atomic<bool> ml307_init_failed_{false};
    bool ml307_init_skip_boot_delay_ = false;
    std::atomic<bool> ml307_reg_task_running_{false};
    std::atomic<bool> ml307_release_requested_{false};
    std::atomic<bool> ml307_recovering_{false};
    std::atomic<bool> ml307_lbs_task_running_{false};
    /** 连续被拒的"跳变"定位次数，只在 LBS 任务里访问 */
    int lbs_jump_rejects_ = 0;
    std::atomic<bool> force_4g_{false};
    bool ml307_low_power_ = false;
    std::atomic<bool> network_switch_task_running_{false};
    std::atomic<bool> wifi_mode_switch_task_running_{false};
    std::atomic<bool> cellular_retry_task_running_{false};
    std::atomic<bool> cellular_signal_watch_running_{false};
    std::atomic<bool> cellular_signal_recover_running_{false};
    std::atomic<bool> cellular_reboot_tried_{false};
    std::atomic<bool> cellular_wifi_fallback_started_{false};
    std::atomic<bool> server_link_reboot_running_{false};
    std::atomic<int64_t> server_link_reboot_cooldown_us_{0};
    std::atomic<bool> wifi_link_watch_running_{false};
    bool wifi_failover_lost_ = false;
    int wifi_failover_rssi_ = 0;
    /** 已申请但还没被“连上 WiFi”确认的 WiFi 模式 */
    bool wifi_mode_trial_ = false;
    PreferWifiOrMl307Network prefer_network_;
    std::string ml307_rev_;
    std::string ml307_imei_;
    std::string ml307_iccid_;
    std::string ml307_carrier_;
    int ml307_csq_{-1};
    ActiveNetwork active_network_{ActiveNetwork::Unknown};
    ActiveNetwork announced_network_{ActiveNetwork::Unknown};
    bool network_announced_this_boot_{false};
#else
    std::mutex printer_uart_mutex_;
    bool uart0_ready_ = false;
    // When true, RX log task stops reading so print ACK frames are not stolen.
    std::atomic<bool> printer_rx_paused_{false};
#if ENABLE_PRINTER_HTTP_SERVER
    PrinterHttpServer printer_http_;
#endif
#if ENABLE_PRINTER_HTTP_CLIENT
    struct PrinterJob {
        std::string url;          // publicStreamUrl
        int64_t task_id = 0;      // 服务器任务 id（list 里的 id）
        std::string job_id;       // 本地队列序号 prn_N（日志用）
    };
    struct PrinterBinBuffer {
        uint8_t* body = nullptr;
        size_t length = 0;
        size_t content_length = 0;
        std::string url;
        std::string job_id;
        std::string source;

        PrinterBinBuffer() = default;
        PrinterBinBuffer(const PrinterBinBuffer&) = delete;
        PrinterBinBuffer& operator=(const PrinterBinBuffer&) = delete;
        PrinterBinBuffer(PrinterBinBuffer&& o) noexcept { *this = std::move(o); }
        PrinterBinBuffer& operator=(PrinterBinBuffer&& o) noexcept {
            if (this != &o) {
                if (body != nullptr) {
                    heap_caps_free(body);
                }
                body = o.body;
                length = o.length;
                content_length = o.content_length;
                url = std::move(o.url);
                job_id = std::move(o.job_id);
                source = std::move(o.source);
                o.body = nullptr;
                o.length = 0;
                o.content_length = 0;
            }
            return *this;
        }
        ~PrinterBinBuffer() {
            if (body != nullptr) {
                heap_caps_free(body);
                body = nullptr;
            }
        }
    };

    std::mutex printer_job_mutex_;
    std::deque<PrinterJob> printer_job_queue_;
    SemaphoreHandle_t printer_job_sem_ = nullptr;
    TaskHandle_t printer_worker_task_ = nullptr;
    std::atomic<uint32_t> printer_job_seq_{0};
    std::atomic<bool> printer_worker_busy_{false};
    std::string printer_current_url_;
    std::string printer_current_job_id_;
    int64_t printer_current_task_id_ = 0;

    // 语音/MCP 控制：暂停发下一包、中止当前单并清空队列、黑度/速度
    std::atomic<bool> printer_pause_req_{false};
    std::atomic<bool> printer_paused_{false};
    std::atomic<bool> printer_abort_req_{false};
    /** 由 delete_print_job 触发的中止：当前单 POST result_status=0（未打印）而非 2 */
    std::atomic<bool> printer_abort_as_deleted_{false};
    /** 多单之间等待用户确认已换纸（语音 MCP / 按键） */
    std::atomic<bool> printer_awaiting_paper_confirm_{false};
    SemaphoreHandle_t printer_paper_confirm_sem_ = nullptr;
    std::atomic<int> printer_density_{2};   // 0..4，默认中等
    std::atomic<int> printer_speed_{1};     // 0..2，默认中等
    std::atomic<int> printer_pending_density_{-1};
    std::atomic<int> printer_pending_speed_{-1};

    // Prefetch slot (filled by prn_prefetch while worker prints current job).
    std::mutex printer_prefetch_mutex_;
    PrinterBinBuffer printer_prefetch_;
    std::atomic<bool> printer_prefetch_pending_{false};
    std::atomic<bool> printer_prefetch_done_{false};
    SemaphoreHandle_t printer_prefetch_done_sem_ = nullptr;

    /** AI 出图等待：屏幕提示 + 设备每 2s 拉任务列表；命中后语音询问是否下载打印 */
    std::atomic<bool> printer_image_wait_active_{false};
    std::atomic<bool> printer_image_wait_cancel_{false};
    std::atomic<bool> printer_image_wait_ready_{false};
    std::atomic<bool> printer_image_wait_baseline_armed_{false};
    TaskHandle_t printer_image_wait_task_ = nullptr;
    std::mutex printer_image_wait_mutex_;
    std::set<int64_t> printer_image_wait_baseline_ids_;
    std::string printer_image_wait_source_type_{"ai_image"};
    int64_t printer_image_wait_deadline_us_{0};
    int64_t printer_image_wait_found_id_{0};
    std::string printer_image_wait_found_url_;
    /** 屏显扫码二维码：解码后的 PNG 需常驻（SetPreviewImage 不拷贝） */
    std::string printer_confirm_qr_png_;
    lv_img_dsc_t printer_confirm_qr_dsc_{};
#endif
#endif

    void InitializeI2c() {
        BOARD_LOCAL_BOOT_TRACE("TRACE: InitializeI2c enter\n");
#if ENABLE_TF_CARD
        // TF 卡进过 SPI 模式后要断电才退出。片选浮空时卡会跟着 SCL 往 MISO(=SDA) 上吐数据，
        // 整条 I2C 都读错。卡没挂载时片选一直拉高。
        gpio_config_t tf_cs_io = {};
        tf_cs_io.pin_bit_mask = 1ULL << TF_CARD_SPI_CS_PIN;
        tf_cs_io.mode = GPIO_MODE_OUTPUT;
        tf_cs_io.pull_up_en = GPIO_PULLUP_ENABLE;
        gpio_set_level(TF_CARD_SPI_CS_PIN, 1);
        gpio_config(&tf_cs_io);
        gpio_set_level(TF_CARD_SPI_CS_PIN, 1);
#endif
        // 初始化板级 I2C 总线，GPIO12=SCL, GPIO13=SDA
        // PCA9557、ES8311、ES7210、触摸屏共用此总线
        i2c_master_bus_config_t i2c_bus_cfg = {
            .i2c_port = BOARD_I2C_PORT,
            .sda_io_num = AUDIO_CODEC_I2C_SDA_PIN,
            .scl_io_num = AUDIO_CODEC_I2C_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = {
                .enable_internal_pullup = 1,
            },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_cfg, &i2c_bus_));
        BOARD_LOCAL_BOOT_TRACE("TRACE: InitializeI2c exit bus=%p\n", i2c_bus_);
    }

    /** 对音频相关 I2C 从机做 probe + 寄存器读，打印 esp_err 便于区分「地址错」与「总线无应答」 */
    static void DiagnoseCodecI2c(i2c_master_bus_handle_t bus, const char *stage) {
        struct Target {
            uint8_t addr;
            const char *name;
        };
        static const Target targets[] = {
            {0x18, "ES8311"},
#if ENABLE_PCA9557
            {PCA9557_I2C_ADDR_DEFAULT, "FCA9555"},
#endif
            {AUDIO_CODEC_ES7210_ADDR, "ES7210"},  /* 固定 0x41，不再扫 0x40/0x42/0x43 */
        };

        ESP_LOGI(TAG, "=== I2C codec diagnose [%s] SCL=%d SDA=%d ===",
                 stage, AUDIO_CODEC_I2C_SCL_PIN, AUDIO_CODEC_I2C_SDA_PIN);

        for (const auto &t : targets) {
            esp_err_t probe_err = i2c_master_probe(bus, t.addr, 200);
            if (probe_err == ESP_OK) {
                ESP_LOGI(TAG, "  probe 0x%02X %s: ACK", t.addr, t.name);
            } else {
                ESP_LOGE(TAG, "  probe 0x%02X %s: NO ACK  err=%s (0x%x)",
                         t.addr, t.name, esp_err_to_name(probe_err), probe_err);
                continue;
            }

            i2c_device_config_t dev_cfg = {
                .dev_addr_length = I2C_ADDR_BIT_LEN_7,
                .device_address = t.addr,
                .scl_speed_hz = 100000,
            };
            i2c_master_dev_handle_t dev = nullptr;
            esp_err_t add_err = i2c_master_bus_add_device(bus, &dev_cfg, &dev);
            if (add_err != ESP_OK) {
                ESP_LOGE(TAG, "    add_device failed: %s (0x%x)",
                         esp_err_to_name(add_err), add_err);
                continue;
            }

            static const uint8_t regs[] = {0x00, 0x01, 0x3F};
            for (uint8_t reg : regs) {
                uint8_t val = 0;
                esp_err_t rd_err = i2c_master_transmit_receive(dev, &reg, 1, &val, 1, 200);
                if (rd_err == ESP_OK) {
                    ESP_LOGI(TAG, "    read reg 0x%02X = 0x%02X OK", reg, val);
                } else {
                    ESP_LOGE(TAG, "    read reg 0x%02X FAIL err=%s (0x%x)",
                             reg, esp_err_to_name(rd_err), rd_err);
                }
            }

            i2c_master_bus_rm_device(dev);
        }
        ESP_LOGI(TAG, "=== I2C codec diagnose end ===");
    }

#if ENABLE_PCA9557
    enum class BootWakeSource {
        Button,   // 冷启动，锁存 POWERENB 后正常开机
        Charge,   // 关机后仍被 USB 维持供电
        SoftKeep, // 软复位且 POWERENB 已锁存
    };

    static bool BootInputBitLow(uint16_t input, pca9557_pin_t pin) {
        return (input & (1U << pin)) == 0;
    }

    BootWakeSource ClassifyBootWakeSource() {
        /* P07 低 = 电源键按下。没按下且 POWERENB 未锁存，就是插电维持的充电上电。 */
        uint16_t input = 0;
        if (pca9557_read_input(&input) != ESP_OK) {
            input = pca9557_input_cache_valid() ? pca9557_get_input_cached() : 0xFFFF;
        }
        const bool key = BootInputBitLow(input, PCA9557_PIN_POWER_KEY);
        bool power_high = false;
        pca9557_verify_battery_pin(true, &power_high);

        ESP_LOGI(TAG, "wake classify: key=%d power_latched=%d input=0x%04X",
                 key ? 1 : 0, power_high ? 1 : 0, input);

        if (key) {
            return BootWakeSource::Button;
        }
        if (power_high) {
            return BootWakeSource::SoftKeep;
        }
        return BootWakeSource::Charge;
    }
    void WaitPowerKeyReleased(int timeout_ms) {
        const int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
        while (esp_timer_get_time() < deadline) {
            bool pressed = true;
            if (pca9557_read_power_key_pressed(&pressed) == ESP_OK && !pressed) {
                return;
            }
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }

    void EnsureChargeOnlyHardware() {
        if (display_ == nullptr) {
            InitializeSpi();
            InitializeSt7789Display();
        }
        if (power_manager_ == nullptr) {
            InitializePowerManager();
        }
        if (power_manager_ != nullptr) {
            power_manager_->PrimeBatteryReading();
        }
    }

    void UpdateChargeOnlyScreen(bool charging, bool& screen_on, int& shown_percent) {
        if (display_ == nullptr) {
            return;
        }
        if (!charging) {
            if (screen_on) {
                display_->HideChargeOnly();
                display_->SetPowerSaveMode(true);
                if (auto* backlight = GetBacklight()) {
                    backlight->ForceOff();
                }
                screen_on = false;
                shown_percent = -1;
            }
            return;
        }

        const int percent = power_manager_ != nullptr ? power_manager_->GetBatteryLevel() : 0;
        if (!screen_on) {
            display_->SetPowerSaveMode(false);
            display_->ShowChargeOnly(percent);
            if (auto* backlight = GetBacklight()) {
                backlight->ForceOn(50);
            }
            screen_on = true;
            shown_percent = percent;
            return;
        }
        if (percent != shown_percent) {
            display_->ShowChargeOnly(percent);
            shown_percent = percent;
        }
    }

    /* 充电-only：POWERENB 保持低。5V 经二极管维持 PMOS 导通。
     * 指示灯跟 TP4056 CHRG：充电中常亮，充满熄灭。
     * 充电中屏幕只留充电图标和电量，其它界面盖住。
     * P07 低就是电源键按下。先看到松开，再检测到按下才退出。
     * restart_on_key：关机后仍被 5V 维持供电时，按键重启走完整开机。
     * 否则按键后立刻锁 POWERENB 并返回，继续构造函数里的正常开机。 */
    void ChargeOnlyLoop(bool restart_on_key) {
        if (!restart_on_key) {
            bool pressed = false;
            if (pca9557_read_power_key_pressed(&pressed) == ESP_OK && pressed) {
                ESP_LOGI(TAG, "power key still held, latch P15 and leave charge-only");
                pca9557_set_boot_outputs(true, false);
                return;
            }
        }
        pca9557_set_boot_outputs(false, false);
        ESP_LOGI(TAG, "charge-only mode: POWERENB left LOW, indicator follows CHRG");
        bool have_chg = false;
        bool last_charging = false;
        bool screen_on = false;
        int shown_percent = -1;
        int charge_stable = 0;
        bool charge_candidate = false;
        bool charge_for_screen = false;
        int64_t last_percent_check_us = 0;

        bool saw_key_high = false;
        while (true) {
            uint16_t input = 0;
            if (pca9557_read_input(&input) == ESP_OK) {
                const bool charging = BootInputBitLow(input, PCA9557_PIN_CHARGING);
                if (!have_chg || charging != last_charging) {
                    pca9557_set_boot_outputs(false, charging);
                    ESP_LOGI(TAG, "charge-only indicator %s (CHG#=%s)",
                             charging ? "ON" : "OFF", charging ? "L" : "H");
                    last_charging = charging;
                    have_chg = true;
                }
                if (!have_chg || charging != charge_candidate) {
                    charge_candidate = charging;
                    charge_stable = 0;
                } else if (charge_stable < 4) {
                    charge_stable++;
                }
                if (charge_stable >= 4 && charge_for_screen != charge_candidate) {
                    charge_for_screen = charge_candidate;
                    UpdateChargeOnlyScreen(charge_for_screen, screen_on, shown_percent);
                    last_percent_check_us = esp_timer_get_time();
                } else if (charge_for_screen) {
                    const int64_t now = esp_timer_get_time();
                    if (now - last_percent_check_us >= 1000 * 1000) {
                        UpdateChargeOnlyScreen(true, screen_on, shown_percent);
                        last_percent_check_us = now;
                    }
                }
                const bool key_low = BootInputBitLow(input, PCA9557_PIN_POWER_KEY);
                if (!key_low) {
                    saw_key_high = true;
                } else if (saw_key_high) {
                    ESP_LOGI(TAG, "power key in charge-only");
                    if (restart_on_key) {
                        esp_restart();
                    }
                    if (screen_on && display_ != nullptr) {
                        display_->HideChargeOnly();
                    }
                    if (auto* backlight = GetBacklight()) {
                        backlight->ForceOn(5);
                    }
                    pca9557_set_boot_outputs(true, charging);
                    return;
                }
            }
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }

    void RunChargeOnlyMode(bool restart_on_key) {
        EnsureChargeOnlyHardware();
        struct Args {
            LichuangDevBoard* board;
            bool restart_on_key;
            SemaphoreHandle_t done;
        } args{this, restart_on_key, xSemaphoreCreateBinary()};
        if (args.done == nullptr ||
            xTaskCreate([](void* p) {
                auto* a = static_cast<Args*>(p);
                a->board->ChargeOnlyLoop(a->restart_on_key);
                xSemaphoreGive(a->done);
                vTaskDelete(nullptr);
            }, "charge_ui", 16384, &args, 5, nullptr) != pdPASS) {
            if (args.done != nullptr) {
                vSemaphoreDelete(args.done);
            }
            ChargeOnlyLoop(restart_on_key);
            return;
        }
        xSemaphoreTake(args.done, portMAX_DELAY);
        vSemaphoreDelete(args.done);
    }
#endif

    void InitializePca9557(bool start_runtime_tasks) {
#if !ENABLE_PCA9557
        (void)start_runtime_tasks;
        ESP_LOGI(TAG, "PCA9557 disabled on product %s", BOARD_PRODUCT_NAME);
        return;
#else
        BOARD_LOCAL_BOOT_TRACE("TRACE: InitializePca9557 enter\n");
        pca9557_config_t cfg = PCA9557_CONFIG_DEFAULT();
        cfg.i2c_addr = PCA9557_I2C_ADDR_DEFAULT;
        esp_err_t err = pca9557_init_with_bus(i2c_bus_, &cfg);
        BOARD_LOCAL_BOOT_TRACE("TRACE: pca9557_init_with_bus err=%d\n", err);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "PCA9557 init failed: %s", esp_err_to_name(err));
        } else {
            ESP_LOGI(TAG, "PCA9557 init OK");
            const BootWakeSource wake = ClassifyBootWakeSource();
            const bool shutdown_reboot = s_power_off_guard == kPowerOffGuard;
            if (wake == BootWakeSource::Charge ||
                (shutdown_reboot && wake == BootWakeSource::Button)) {
                pca9557_set_boot_outputs(false, false);
                if (wake == BootWakeSource::Button) {
                    ESP_LOGW(TAG, "shutdown key still held, wait for release");
                    WaitPowerKeyReleased(8000);
                }
                s_power_off_guard = 0;
                ESP_LOGW(TAG, "stay off after shutdown, charge-only until a new press");
                RunChargeOnlyMode(true);
            }
            s_power_off_guard = 0;
            pca9557_set_boot_outputs(true, false);
            ESP_LOGI(TAG, "P15 latched, boot wake=%s",
                     wake == BootWakeSource::SoftKeep ? "SOFT" :
                     wake == BootWakeSource::Charge ? "CHARGE" : "BUTTON");

            // 按键唤醒 / 软复位：拉高 IO4 锁住电池供电后走正常开机。
            esp_err_t power_err = power_ctrl_init();
            BOARD_LOCAL_BOOT_TRACE("TRACE: power_ctrl_init err=%d\n", power_err);
            if (power_err != ESP_OK) {
                ESP_LOGW(TAG, "Power key boot sequence skipped/failed: %s", esp_err_to_name(power_err));
            } else {
                DiagnoseCodecI2c(i2c_bus_, "after IO4 battery latch");
                ArmWifiConfigIfRequested();
            }
            if (start_runtime_tasks) {
                StartPca9557RuntimeTasks();
            } else {
                ESP_LOGI(TAG, "PCA9557 runtime polling deferred until camera SCCB is released");
            }
        }
        BOARD_LOCAL_BOOT_TRACE("TRACE: InitializePca9557 exit\n");
#endif
    }

#if ENABLE_PCA9557
    void EnsureVolumeRepeatTimer() {
        if (volume_repeat_timer_ != nullptr) {
            return;
        }
        const esp_timer_create_args_t args = {
            .callback = [](void* arg) {
                static_cast<LichuangDevBoard*>(arg)->OnVolumeRepeat();
            },
            .arg = this,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "vol_repeat",
            .skip_unhandled_events = true,
        };
        if (esp_timer_create(&args, &volume_repeat_timer_) != ESP_OK) {
            ESP_LOGW(TAG, "volume repeat timer create failed");
            volume_repeat_timer_ = nullptr;
        }
    }

    // 音量不要进主循环。主循环在待机退出、模组 AT 时会卡大约 1 秒，
    // 音量和音量条都排在那次回调里，所以会一起晚出来。
    void EnsureVolumeTask() {
        if (volume_task_ != nullptr) {
            return;
        }
        if (xTaskCreate([](void* arg) {
                static_cast<LichuangDevBoard*>(arg)->VolumeApplyTask();
            }, "vol_apply", 12288, this, 5, &volume_task_) != pdPASS) {
            ESP_LOGW(TAG, "volume apply task create failed");
            volume_task_ = nullptr;
        }
    }

    void VolumeApplyTask() {
        while (true) {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            int applied = -1;
            do {
                applied = volume_target_.load();
                if (applied < 0) {
                    break;
                }
                if (auto* display = GetDisplay()) {
                    display->ShowVolume(applied);
                }
                auto codec = GetAudioCodec();
                if (codec != nullptr && codec->output_volume() != applied) {
                    codec->SetOutputVolume(applied);
                    ESP_LOGI(TAG, "Volume -> %d", applied);
                }
                auto backlight = GetBacklight();
                if (backlight != nullptr && backlight->brightness() <= 5) {
                    backlight->SetBrightness(100, false);
                }
                deepsleep_note_activity();
                // 写完就清掉。后台若改了音量，下次按键从声卡当前值接着调，
                // 而不是停在上一次按键留下的目标上。按键还在连发时这里对不上，继续用新目标。
                int expected = applied;
                if (volume_target_.compare_exchange_strong(expected, -1)) {
                    break;
                }
            } while (true);
        }
    }

    void PublishVolume() {
        EnsureVolumeTask();
        if (volume_task_ != nullptr) {
            xTaskNotifyGive(volume_task_);
        }
    }

    void AdjustVolume(int delta) {
        auto codec = GetAudioCodec();
        if (codec == nullptr || delta == 0) {
            return;
        }
        int current = codec->output_volume();
        // 只在按键这一档还没写进声卡时，才沿用 volume_target_，避免连按丢档。
        // 已经写完、或后台改过音量时，target 是 -1，从声卡当前音量继续。
        const int pending = volume_target_.load();
        if (pending >= 0) {
            current = pending;
        }
        volume_target_.store(std::clamp(current + delta, 0, 100));
        PublishVolume();
    }

    void OnVolumeRepeat() {
        bool up = false;
        bool down = false;
        if (pca9557_read_volume_keys(&up, &down) == ESP_OK) {
            int dir = 0;
            if (up && !down) {
                dir = 1;
            } else if (down && !up) {
                dir = -1;
            }
            volume_dir_.store(dir);
        }
        const int dir = volume_dir_.load();
        if (dir == 0) {
            if (volume_repeat_timer_ != nullptr) {
                esp_timer_stop(volume_repeat_timer_);
            }
            return;
        }
        const int64_t now = esp_timer_get_time();
        if (now - volume_hold_start_us_.load() < kVolumeRepeatDelayUs) {
            return;
        }
        const int step = (now - volume_hold_start_us_.load() >= 1000 * 1000) ? 10 : kVolumeStep;
        volume_last_step_us_.store(now);
        AdjustVolume(dir * step);
    }

    void HandleVolumeKeys(uint16_t input) {
        EnsureVolumeRepeatTimer();
        const bool up = (input & (1U << PCA9557_PIN_VOL_UP)) == 0;
        const bool down = (input & (1U << PCA9557_PIN_VOL_DOWN)) == 0;
        int dir = 0;
        if (up && !down) {
            dir = 1;
        } else if (down && !up) {
            dir = -1;
        }

        const int prev = volume_dir_.exchange(dir);
        if (dir == prev) {
            return;
        }
        const int64_t now = esp_timer_get_time();
        if (dir == 0) {
            if (volume_repeat_timer_ != nullptr) {
                esp_timer_stop(volume_repeat_timer_);
            }
            return;
        }

        // 抖动会在几十毫秒内再来一次按下。第一次立刻调，紧接着的沿不再加一档，
        // 也不要把长按计时清掉，否则要再等一轮连发。
        const bool bounce = now - volume_last_step_us_.load() < 40 * 1000;
        if (!bounce) {
            volume_hold_start_us_.store(now);
            volume_last_step_us_.store(now);
            AdjustVolume(dir * kVolumeStep);
        }
        if (volume_repeat_timer_ != nullptr) {
            esp_timer_stop(volume_repeat_timer_);
            esp_timer_start_periodic(volume_repeat_timer_, kVolumeRepeatPeriodUs);
        }
    }
#endif

#if ENABLE_LED_BUTTON
    void OnLedKeyLongPress() {
        led_key_long_fired_ = true;
        deepsleep_note_activity();
        if (led_cross_reset_press_active_) {
            ESP_LOGI(TAG, "Light key long press ignored: same press that triggered the restart");
            return;
        }
        auto& app = Application::GetInstance();
        if (app.GetDeviceState() != kDeviceStateWifiConfiguring ||
            provisioning_switch_task_running_.exchange(true)) {
            return;
        }
        ESP_LOGI(TAG, "Light key long-press: switch WiFi/BLE provisioning");
        BaseType_t created = xTaskCreate([](void* arg) {
            auto* board = static_cast<LichuangDevBoard*>(arg);
            board->SwitchWifiConfigMode();
            board->provisioning_switch_task_running_.store(false);
            vTaskDelete(nullptr);
        }, "provision_switch", 4096, this, 5, nullptr);
        if (created != pdPASS) {
            provisioning_switch_task_running_.store(false);
            ESP_LOGE(TAG, "Failed to create provisioning switch task");
        }
    }

    void EnsureLedKeyTimer() {
        if (led_key_timer_ != nullptr) {
            return;
        }
        esp_timer_create_args_t args = {};
        args.callback = [](void* arg) {
            static_cast<LichuangDevBoard*>(arg)->OnLedKeyLongPress();
        };
        args.arg = this;
        args.name = "led_key";
        ESP_ERROR_CHECK(esp_timer_create(&args, &led_key_timer_));
    }

    void HandleLedOfKey(uint16_t input, bool initial) {
        const bool pressed = (input & (1U << PCA9557_PIN_LED_KEY)) == 0;
        if (initial) {
            led_key_down_ = pressed;
            if (led_cross_reset_click_pending_ && pressed) {
                led_cross_reset_press_active_ = true;
            }
            return;
        }
        if (pressed == led_key_down_) {
            return;
        }
        led_key_down_ = pressed;
        deepsleep_note_activity();
        EnsureLedKeyTimer();
        if (pressed) {
            if (led_cross_reset_press_active_) {
                return;
            }
            led_cross_reset_click_pending_ = false;
            led_key_long_fired_ = false;
            esp_timer_stop(led_key_timer_);
            esp_timer_start_once(led_key_timer_, 2000ULL * 1000);
            return;
        }
        esp_timer_stop(led_key_timer_);
        const bool swallow = led_cross_reset_click_pending_ || led_cross_reset_press_active_;
        led_cross_reset_press_active_ = false;
        led_cross_reset_click_pending_ = false;
        if (swallow || led_key_long_fired_) {
            led_key_long_fired_ = false;
            return;
        }
        ToggleFillLightFromKey();
    }
#endif

    // 摄像头共享板级 I2C 总线后，无需删除/重建总线，只需启动 PCA9557 运行时任务。
    void StartPca9557RuntimeTasks() {
#if !ENABLE_PCA9557
        return;
#else
        if (!pca9557_is_initialized()) {
            ESP_LOGW(TAG, "PCA9557 not initialized; skip starting runtime tasks");
            return;
        }
        power_ctrl_start_io4_hold();
        power_ctrl_start_monitor();
        pca9557_set_input_callback(
            [](uint16_t input, uint16_t changed_mask, bool initial, void* arg) {
                auto* board = static_cast<LichuangDevBoard*>(arg);
                power_ctrl_handle_input(input, changed_mask);
#if ENABLE_LED_BUTTON
                const uint16_t led_mask = (1U << PCA9557_PIN_LED_KEY);
                if (initial || (changed_mask & led_mask) != 0) {
                    board->HandleLedOfKey(input, initial);
                }
#endif
                if (initial) {
                    return;
                }

                const uint16_t volume_mask =
                    (1U << PCA9557_PIN_VOL_UP) | (1U << PCA9557_PIN_VOL_DOWN);
                if ((changed_mask & volume_mask) == 0) {
                    return;
                }

                deepsleep_note_activity();
                board->HandleVolumeKeys(input);
            },
            this);
        pca9557_start_input_poll();
        ESP_LOGI(TAG, "PCA9557 single input service started");
#endif
    }

    void ArmWifiConfigIfRequested() {
        if (!power_ctrl_consume_wifi_config_request()) {
            return;
        }
        // 切网络模式是主动重启，按键会横跨复位；这种“开机点击”不是用户新按的，
        // 不能因此进配网。否则 Wi-Fi 切 4G（此时 force_4g=1、wifi_try 已被清除，
        // 下面那条 wifi_try 判断失效）也会被拉进配网界面。
        if (boot_from_network_switch_) {
            ESP_LOGI(TAG, "Boot chat key ignored: intentional network mode switch");
            return;
        }
#if ENABLE_ML307_4G
        Settings network("network", false);
        if (network.GetInt("wifi_try", 0) == 1 &&
            !SsidManager::GetInstance().GetSsidList().empty()) {
            ESP_LOGI(TAG, "Boot chat key ignored: WiFi already provisioned");
            return;
        }
#endif
        RequestWifiConfigOnBoot();
        ESP_LOGI(TAG, "Armed WiFi config mode (boot chat key)");
    }

    void DetectBootChatKeyImmediately() {
        // “长按 5 秒切 4G/WiFi”是靠主动重启生效的，5 秒触发 + 1.5 秒延迟 + 重启
        // 往往比用户松手还快，于是这次按下会横跨复位。它发生在重启之前，不能算成
        // “开机时按住对话键要进配网”，否则每次切模式（尤其是切到 WiFi）都会被强行
        // 拉进配网界面。
        // power_ctrl 的轮询入口用 saw_release 处理了同一件事，这里是另一条入口，
        // 之前漏了同样的判断。SwitchNetworkModeAndRestart() 会在重启前留下标记。
        bool intentional_restart = false;
        {
            Settings network("network", true);
            intentional_restart = network.GetInt(kKeyIgnoreBootKey, 0) == 1;
            if (intentional_restart) {
                network.EraseKey(kKeyIgnoreBootKey);
            }
        }
        // 只在软件重启时认这个标记：若是拔电/断电导致的重新上电，标记属于上一次
        // 残留，不能用来吞掉用户真正的“按住对话键开机配网”。
        boot_from_network_switch_ = intentional_restart && esp_reset_reason() == ESP_RST_SW;
        if (boot_from_network_switch_) {
            ESP_LOGI(TAG, "Boot chat key ignored: key was held across an intentional network mode switch");
            return;
        }

        gpio_config_t io = {};
        io.pin_bit_mask = 1ULL << BOOT_BUTTON_GPIO;
        io.mode = GPIO_MODE_INPUT;
        io.pull_up_en = GPIO_PULLUP_ENABLE;
        io.pull_down_en = GPIO_PULLDOWN_DISABLE;
        io.intr_type = GPIO_INTR_DISABLE;
        ESP_ERROR_CHECK(gpio_config(&io));

        if (gpio_get_level(BOOT_BUTTON_GPIO) != 0) {
            return;
        }

        ESP_LOGW(TAG, "Chat key held at application boot: enter WiFi provisioning immediately");
        RequestWifiConfigOnBoot();
#if ENABLE_ML307_4G
        force_4g_.store(false);
        prefer_network_.SetForce4g(false);
        ArmWifiModeTrial();
#endif
    }

    /** 对话键进入配网：停止 WiFi 连接并进入配网界面，不重启 */
    void EnterWifiConfigFromChatKey() {
        power_ctrl_consume_wifi_config_request();
        auto& app = Application::GetInstance();
        if (app.GetDeviceState() == kDeviceStateWifiConfiguring) {
            return;
        }
        ESP_LOGI(TAG, "Chat key -> enter WiFi config (no restart)");
        RequestWifiConfigOnBoot();
        // 仅当 WiFi 栈已初始化并启动时才 Stop；开机阶段若 StartNetwork 尚未
        // 执行 WifiStation::Start()，此时调用 Stop() 会因 esp_wifi_stop() 返回
        // ESP_ERR_WIFI_NOT_INIT 触发 ESP_ERROR_CHECK abort。
        wifi_mode_t mode = WIFI_MODE_NULL;
        if (esp_wifi_get_mode(&mode) == ESP_OK && mode != WIFI_MODE_NULL) {
            WifiStation::GetInstance().Stop();
        }
        EnterWifiConfigMode();
    }

    void LoadCachedLocation() {
        Settings settings("location", true);
        const std::string cached = settings.GetString("json");
        if (cached.empty()) {
            return;
        }
        cJSON* root = cJSON_Parse(cached.c_str());
        const cJSON* lat = cJSON_GetObjectItem(root, "latitude");
        const cJSON* lon = cJSON_GetObjectItem(root, "longitude");
        const cJSON* acc = cJSON_GetObjectItem(root, "accuracy");
        const cJSON* updated = cJSON_GetObjectItem(root, "updated_at");
        const bool valid = cJSON_IsObject(root) &&
            cJSON_IsString(cJSON_GetObjectItem(root, "source")) &&
            cJSON_IsNumber(lat) && cJSON_IsNumber(lon) &&
            cJSON_IsNumber(acc) && cJSON_IsNumber(updated);
        // 老固件写的缓存没有 coord 字段，也没经过精度/跳变校验，一律丢弃重新定位。
        const bool from_this_firmware = cJSON_IsString(cJSON_GetObjectItem(root, "coord"));
        if (!valid || !from_this_firmware) {
            cJSON_Delete(root);
            settings.EraseKey("json");
            ESP_LOGW(TAG, "Drop cached location written by older firmware");
            return;
        }

        const double latitude = lat->valuedouble;
        const double longitude = lon->valuedouble;
        const double accuracy = acc->valuedouble;
        const time_t updated_at = static_cast<time_t>(updated->valuedouble);
        cJSON_Delete(root);

        // 开机时钟可能还没同步，只有两端时间戳都像真实时间时才判断新鲜度。
        const time_t now = time(nullptr);
        const bool clock_usable = now > 1700000000 && updated_at > 1700000000;
        const long age_s = clock_usable ? static_cast<long>(now - updated_at) : -1;
        if (clock_usable && age_s > ML307_LBS_CACHE_MAX_AGE_S) {
            ESP_LOGW(TAG, "Drop cached LBS location: lat=%.6f lon=%.6f age=%ld s (max %d s)",
                     latitude, longitude, age_s, ML307_LBS_CACHE_MAX_AGE_S);
            return;
        }

        {
            std::lock_guard<std::mutex> lock(location_mutex_);
            location_json_ = cached;
            location_latitude_ = latitude;
            location_longitude_ = longitude;
            location_valid_ = true;
        }
        ESP_LOGW(TAG, "Reporting cached LBS location until a new fix: lat=%.6f lon=%.6f acc=%.1f m age=%ld s",
                 latitude, longitude, accuracy, age_s);
    }

    void SaveLocation(double latitude, double longitude, double accuracy) {
        cJSON* root = cJSON_CreateObject();
        cJSON_AddStringToObject(root, "source", "ml307_lbs");
        // 中移 LBS 返回 WGS84，高德/腾讯用 GCJ-02，不标出来云端会有几百米固定偏移。
        cJSON_AddStringToObject(root, "coord", "wgs84");
        cJSON_AddNumberToObject(root, "latitude", latitude);
        cJSON_AddNumberToObject(root, "longitude", longitude);
        cJSON_AddNumberToObject(root, "accuracy", accuracy);
        cJSON_AddNumberToObject(root, "updated_at", static_cast<double>(time(nullptr)));
        char* printed = cJSON_PrintUnformatted(root);
        std::string json = printed ? printed : "";
        cJSON_free(printed);
        cJSON_Delete(root);
        if (json.empty()) {
            return;
        }
        {
            std::lock_guard<std::mutex> lock(location_mutex_);
            location_json_ = json;
            location_latitude_ = latitude;
            location_longitude_ = longitude;
            location_valid_ = true;
        }
        Settings settings("location", true);
        settings.SetString("json", json);
        ESP_LOGI(TAG, "ML307 LBS fix cached: lat=%.6f lon=%.6f acc=%.1f m",
                 latitude, longitude, accuracy);
    }

    std::string AddLocationToBoardJson(std::string board_json) const {
        if (board_json.empty() || board_json.back() != '}') {
            return board_json;
        }
        std::string extra;
        {
            std::lock_guard<std::mutex> lock(location_mutex_);
            if (!location_json_.empty()) {
                extra += ",\"location\":" + location_json_;
            }
            // 基站信息即使没拿到坐标也上报，云端可以自己解析或纠偏。
            if (!cell_json_.empty()) {
                extra += ",\"cell\":" + cell_json_;
            }
        }
        board_json.insert(board_json.size() - 1, extra);
        return board_json;
    }

#if ENABLE_ML307_4G
    static bool AtArgumentToDouble(const AtArgumentValue& argument, double& value) {
        if (argument.type == AtArgumentValue::Type::Int) {
            value = argument.int_value;
            return true;
        }
        if (argument.type == AtArgumentValue::Type::Double) {
            value = argument.double_value;
            return std::isfinite(value);
        }
        const char* begin = argument.string_value.c_str();
        char* end = nullptr;
        value = std::strtod(begin, &end);
        while (end != nullptr && *end == ' ') {
            ++end;
        }
        return end != begin && end != nullptr && *end == '\0' && std::isfinite(value);
    }

    bool ShouldRunMl307Lbs() const {
        return !ml307_release_requested_.load() &&
               !ml307_recovering_.load() &&
               !server_link_reboot_running_.load() &&
               IsUsingCellular() &&
               ResolveActiveNetwork() == ActiveNetwork::Cellular;
    }


    /** 原样打印 +MLBSLOC 的参数，便于核对经纬度顺序和运营商返回的精度。 */
    static std::string FormatAtArguments(const std::vector<AtArgumentValue>& arguments) {
        std::string text;
        for (const auto& argument : arguments) {
            if (!text.empty()) {
                text += ",";
            }
            text += argument.ToString();
        }
        return text;
    }

    struct Ml307Fix {
        double latitude = 0;
        double longitude = 0;
        double accuracy = 0;
    };

    static const char* LbsStatusText(int status) {
        switch (status) {
            case 100: return "ok";
            case 120: return "timeout";
            case 121: return "bad apikey";
            case 122: return "bad params";
            case 123: return "daily quota";
            case 124: return "qps limit";
            case 125: return "total quota";
            case 126: return "unknown";
            default: return "unlisted";
        }
    }

    bool ParseMl307Location(const std::vector<AtArgumentValue>& arguments,
                            Ml307Fix& fix, int& status_code) {
        status_code = -1;
        ESP_LOGI(TAG, "+MLBSLOC: %s", FormatAtArguments(arguments).c_str());
        double status = 0;
        if (arguments.empty() || !AtArgumentToDouble(arguments[0], status)) {
            ESP_LOGW(TAG, "MLBSLOC has no status");
            return false;
        }
        status_code = static_cast<int>(status);
        double longitude = 0;
        double latitude = 0;
        double accuracy = 0;
        if (status_code != 100 || arguments.size() < 4 ||
            !AtArgumentToDouble(arguments[1], longitude) ||
            !AtArgumentToDouble(arguments[2], latitude) ||
            !AtArgumentToDouble(arguments[3], accuracy)) {
            ESP_LOGW(TAG, "MLBSLOC status=%d (%s), no coordinates",
                     status_code, LbsStatusText(status_code));
            return false;
        }
        if (latitude < -90 || latitude > 90 ||
            longitude < -180 || longitude > 180 || accuracy < 0) {
            ESP_LOGW(TAG, "MLBSLOC result is outside valid coordinate ranges");
            return false;
        }
        // 基站库查不到时运营商会回一个省级/归属地的兜底点，精度是几十公里，
        // 这种结果比没有位置更糟，直接丢掉。
        if (accuracy > ML307_LBS_MAX_ACCURACY_M) {
            ESP_LOGW(TAG, "Reject coarse LBS fix: lat=%.6f lon=%.6f acc=%.1f m > %d m",
                     latitude, longitude, accuracy, ML307_LBS_MAX_ACCURACY_M);
            return false;
        }
        fix.latitude = latitude;
        fix.longitude = longitude;
        fix.accuracy = accuracy;
        return true;
    }

    static double CoarseDistanceKm(double lat1, double lon1, double lat2, double lon2) {
        constexpr double kDegToKm = 111.32;
        const double dlat = (lat1 - lat2) * kDegToKm;
        const double dlon = (lon1 - lon2) * kDegToKm *
                            std::cos((lat1 + lat2) / 2 * M_PI / 180);
        return std::sqrt(dlat * dlat + dlon * dlon);
    }

    /**
     * 精度差又离上一个位置极远的结果通常是运营商给错了基站。先拒掉，但连续被拒
     * 几次就接受：设备真的被搬到外地时，不能永远锁在旧坐标上。
     */
    bool IsFixPlausible(const Ml307Fix& fix) {
        double last_lat = 0;
        double last_lon = 0;
        {
            std::lock_guard<std::mutex> lock(location_mutex_);
            if (!location_valid_) {
                return true;
            }
            last_lat = location_latitude_;
            last_lon = location_longitude_;
        }
        const double jump_km = CoarseDistanceKm(fix.latitude, fix.longitude, last_lat, last_lon);
        if (jump_km <= ML307_LBS_MAX_JUMP_KM || fix.accuracy <= ML307_LBS_JUMP_ACCURACY_M) {
            lbs_jump_rejects_ = 0;
            return true;
        }
        if (++lbs_jump_rejects_ > ML307_LBS_MAX_JUMP_REJECTS) {
            ESP_LOGW(TAG, "Accept far LBS fix after %d rejects: jump=%.0f km acc=%.1f m",
                     lbs_jump_rejects_ - 1, jump_km, fix.accuracy);
            lbs_jump_rejects_ = 0;
            return true;
        }
        ESP_LOGW(TAG, "Reject implausible LBS fix: lat=%.6f lon=%.6f jump=%.0f km acc=%.1f m",
                 fix.latitude, fix.longitude, jump_km, fix.accuracy);
        return false;
    }

    /**
     * 采集服务小区信息随位置一起上报。即使 MLBSLOC 查不到，云端也拿到了能自己
     * 解析（高德/腾讯基站定位、自建库）的原始数据。
     */
    void UpdateMl307CellInfo(AtUart* uart) {
        if (uart == nullptr || !ml307_modem_) {
            return;
        }
        const auto cereg = ml307_modem_->GetRegistrationState();
        // COPS 只有数字格式才给 MCC+MNC，读完切回名称格式，别影响运营商显示。
        std::string plmn;
        if (uart->SendCommand("AT+COPS=3,2", 3000)) {
            plmn = ml307_modem_->GetCarrierName();
        }
        if (uart->SendCommand("AT+COPS=3,0", 3000)) {
            ml307_carrier_ = ml307_modem_->GetCarrierName();
        }
        if (plmn.size() < 5 || plmn.size() > 6 ||
            plmn.find_first_not_of("0123456789") != std::string::npos) {
            plmn.clear();
        }
        ml307_csq_ = ml307_modem_->GetCsq();

        cJSON* root = cJSON_CreateObject();
        if (!plmn.empty()) {
            cJSON_AddStringToObject(root, "plmn", plmn.c_str());
        }
        if (!cereg.tac.empty()) {
            cJSON_AddStringToObject(root, "tac", cereg.tac.c_str());
        }
        if (!cereg.ci.empty()) {
            cJSON_AddStringToObject(root, "ci", cereg.ci.c_str());
        }
        if (cereg.AcT >= 0) {
            cJSON_AddNumberToObject(root, "act", cereg.AcT);
        }
        cJSON_AddNumberToObject(root, "csq", ml307_csq_);
        char* printed = cJSON_PrintUnformatted(root);
        std::string json = printed ? printed : "";
        cJSON_free(printed);
        cJSON_Delete(root);
        {
            std::lock_guard<std::mutex> lock(location_mutex_);
            cell_json_ = json;
        }
        ESP_LOGI(TAG, "Serving cell: plmn=%s tac=%s ci=%s act=%d csq=%d",
                 plmn.empty() ? "?" : plmn.c_str(),
                 cereg.tac.empty() ? "?" : cereg.tac.c_str(),
                 cereg.ci.empty() ? "?" : cereg.ci.c_str(), cereg.AcT, ml307_csq_);
    }

    void WaitMl307Lbs(uint32_t wait_ms) {
        const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(wait_ms);
        while (ShouldRunMl307Lbs() && xTaskGetTickCount() < deadline) {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }

    static bool IsMl307LbsIdleWindow() {
        return Application::GetInstance().GetDeviceState() == kDeviceStateIdle;
    }

    /** 等设备回到待机。这段时间不发 AT，开机时的 OTA/HTTP 可以先走完。 */
    bool WaitUntilMl307LbsIdle() {
        bool logged = false;
        while (ShouldRunMl307Lbs() && !IsMl307LbsIdleWindow()) {
            if (!logged) {
                ESP_LOGI(TAG, "ML307 LBS waits until idle, so it does not share the AT bus");
                logged = true;
            }
            vTaskDelay(pdMS_TO_TICKS(200));
        }
        return ShouldRunMl307Lbs();
    }

    /**
     * 单次 AT+MLBSLOC。ML307R 在 +MLBSLOC 回来之前不能再发别的 AT，否则回 126，
     * 所以这里用 SendCommandAndWaitUrc 把命令锁占住。用户一离开待机就取消，
     * 锁最多再被占 100ms，语音键不会被拖住。
     * status_code 为平台状态（100/124/126...），没收到 URC 时为 -1。
     */
    bool RequestMl307Fix(AtUart* uart, Ml307Fix& fix, int& status_code, bool& permanent) {
        status_code = -1;
        if (!uart->SendCommand("AT+MLBSCFG=\"method\",40", 3000) ||
            !uart->SendCommand("AT+MLBSCFG=\"nearbtsen\",1", 3000)) {
            ESP_LOGW(TAG, "MLBSCFG rejected (cme=%d)", uart->GetCmeErrorCode());
            return false;
        }
        if (!IsMl307LbsIdleWindow()) {
            return false;
        }

        std::vector<AtArgumentValue> arguments;
        int cme_error = 0;
        const bool received = uart->SendCommandAndWaitUrc(
            "AT+MLBSLOC", "MLBSLOC", arguments,
            ML307_LBS_COMMAND_TIMEOUT_MS, ML307_LBS_URC_TIMEOUT_MS,
            &cme_error, [this]() {
                return !ShouldRunMl307Lbs() || !IsMl307LbsIdleWindow();
            });
        if (!ShouldRunMl307Lbs()) {
            return false;
        }
        if (!IsMl307LbsIdleWindow()) {
            ESP_LOGI(TAG, "ML307 LBS released the AT bus for an active session");
            return false;
        }
        if (received && ParseMl307Location(arguments, fix, status_code)) {
            return true;
        }
        if (!received) {
            status_code = -1;
            ESP_LOGW(TAG, "No +MLBSLOC within %d ms (cme=%d)",
                     ML307_LBS_URC_TIMEOUT_MS, cme_error);
        }
        if (cme_error == 10 || cme_error == 13) {
            ESP_LOGE(TAG, "Stop ML307 LBS on permanent SIM CME error %d", cme_error);
            permanent = true;
        }
        return false;
    }

    void RunMl307LbsTask() {
        int fail_backoff_ms = ML307_LBS_FAIL_BACKOFF_MS;
        while (ShouldRunMl307Lbs()) {
            if (!WaitUntilMl307LbsIdle()) {
                break;
            }

            std::shared_ptr<AtUart> uart;
            bool pin_ready = false;
            {
                std::lock_guard<std::mutex> lock(ml307_init_mutex_);
                if (ml307_modem_) {
                    uart = ml307_modem_->GetAtUart();
                    pin_ready = ml307_modem_->pin_ready();
                }
            }
            if (!uart || !pin_ready) {
                ESP_LOGW(TAG, "Stop ML307 LBS: modem released or permanent SIM error");
                break;
            }

            UpdateMl307CellInfo(uart.get());
            if (!IsMl307LbsIdleWindow()) {
                continue;
            }

            Ml307Fix fix;
            int status_code = -1;
            bool permanent = false;
            const bool ok = RequestMl307Fix(uart.get(), fix, status_code, permanent);
            if (permanent || !ShouldRunMl307Lbs()) {
                break;
            }
            if (ok && IsFixPlausible(fix)) {
                SaveLocation(fix.latitude, fix.longitude, fix.accuracy);
                fail_backoff_ms = ML307_LBS_FAIL_BACKOFF_MS;
                WaitMl307Lbs(ML307_LBS_REFRESH_INTERVAL_MS);
                continue;
            }

            ESP_LOGW(TAG, "ML307 LBS has no usable fix (status=%d), retry in %d ms",
                     status_code, fail_backoff_ms);
            WaitMl307Lbs(fail_backoff_ms);
            fail_backoff_ms = std::min(fail_backoff_ms * 2, ML307_LBS_FAIL_BACKOFF_MAX_MS);
        }
        ml307_lbs_task_running_.store(false);
    }

    void StartMl307Lbs() {
        if (!ShouldRunMl307Lbs() || ml307_lbs_task_running_.exchange(true)) {
            return;
        }
        const BaseType_t created = xTaskCreate([](void* arg) {
            auto* board = static_cast<LichuangDevBoard*>(arg);
            board->RunMl307LbsTask();
            vTaskDelete(nullptr);
        }, "ml307_lbs", 4096, this, 5, nullptr);
        if (created != pdPASS) {
            ml307_lbs_task_running_.store(false);
            ESP_LOGE(TAG, "Failed to create ML307 LBS task");
        }
    }

    void LogMl307At(AtUart* uart, const char* cmd, int timeout_ms = 3000) {
        if (uart == nullptr || cmd == nullptr) {
            return;
        }
        const bool ok = uart->SendCommand(cmd, timeout_ms);
        ESP_LOGI(TAG, "ML307 AT>> %s => %s cme=%d | %s",
                 cmd, ok ? "OK" : "FAIL", uart->GetCmeErrorCode(),
                 uart->GetResponse().c_str());
    }

    void PrepareMl307Radio(AtUart* uart) {
        if (uart == nullptr) {
            return;
        }
        // 上一轮 AT+MUECONFIG 返回 CME 4，这块固件不支持。
        // CME 10 是模块认为卡不在位。ML307C 手册用 AT+SINGLESIM 切换卡槽，两个槽都试。
        LogMl307At(uart, "ATE0");
        LogMl307At(uart, "AT+CMEE=1");
        vTaskDelay(pdMS_TO_TICKS(2000));
        LogMl307At(uart, "AT+CFUN?");
        LogMl307At(uart, "AT+CFUN=1", 15000);

        bool sim_ready = false;
        LogMl307At(uart, "AT+SINGLESIM=?");
        LogMl307At(uart, "AT+SINGLESIM?");
        static const char* kSlots[] = {
            "AT+SINGLESIM=0",
            "AT+SINGLESIM=1",
        };
        for (const char* slot : kSlots) {
            if (!uart->SendCommand(slot, 5000)) {
                ESP_LOGI(TAG, "ML307 AT>> %s => FAIL cme=%d | %s",
                         slot, uart->GetCmeErrorCode(), uart->GetResponse().c_str());
                continue;
            }
            ESP_LOGI(TAG, "ML307 AT>> %s => OK cme=%d | %s",
                     slot, uart->GetCmeErrorCode(), uart->GetResponse().c_str());
            vTaskDelay(pdMS_TO_TICKS(1000));
            for (int i = 0; i < 5 && !sim_ready; ++i) {
                sim_ready = uart->SendCommand("AT+CPIN?", 3000);
                ESP_LOGI(TAG, "ML307 AT>> AT+CPIN? => %s cme=%d | %s",
                         sim_ready ? "OK" : "FAIL", uart->GetCmeErrorCode(),
                         uart->GetResponse().c_str());
                if (!sim_ready) {
                    vTaskDelay(pdMS_TO_TICKS(1000));
                }
            }
            if (sim_ready) {
                break;
            }
        }
        // 卡读不到时整个协议栈下电再上电，模块会重新给卡供电并重读 ATR。
        for (int round = 0; round < 3 && !sim_ready; ++round) {
            ESP_LOGW(TAG, "ML307 SIM not ready, power-cycle SIM via CFUN (round %d/3)", round + 1);
            LogMl307At(uart, "AT+CFUN=0", 15000);
            vTaskDelay(pdMS_TO_TICKS(3000));
            LogMl307At(uart, "AT+CFUN=1", 15000);
            vTaskDelay(pdMS_TO_TICKS(5000));
            for (int i = 0; i < 5 && !sim_ready; ++i) {
                sim_ready = uart->SendCommand("AT+CPIN?", 3000);
                ESP_LOGI(TAG, "ML307 AT>> AT+CPIN? => %s cme=%d | %s",
                         sim_ready ? "OK" : "FAIL", uart->GetCmeErrorCode(),
                         uart->GetResponse().c_str());
                if (!sim_ready) {
                    vTaskDelay(pdMS_TO_TICKS(1000));
                }
            }
        }
        if (!sim_ready) {
            for (int i = 0; i < 5 && !sim_ready; ++i) {
                sim_ready = uart->SendCommand("AT+CPIN?", 3000);
                ESP_LOGI(TAG, "ML307 AT>> AT+CPIN? => %s cme=%d | %s",
                         sim_ready ? "OK" : "FAIL", uart->GetCmeErrorCode(),
                         uart->GetResponse().c_str());
                if (!sim_ready) {
                    vTaskDelay(pdMS_TO_TICKS(1000));
                }
            }
        }
        LogMl307At(uart, "AT+CIMI");
        LogMl307At(uart, "AT+MCCID");
        LogMl307At(uart, "AT+CGSN=1");
        LogMl307At(uart, "AT+CEREG=2");
        LogMl307At(uart, "AT+CSQ");
        LogMl307At(uart, "AT+CGDCONT=1,\"IPV4V6\",\"cmnet\"");
        LogMl307At(uart, "AT+CGDCONT?");
        for (int i = 0; i < 15 && ml307_modem_; ++i) {
            auto st = ml307_modem_->GetRegistrationState();
            LogMl307At(uart, "AT+CSQ");
            ESP_LOGI(TAG, "ML307 prepare poll %d/15 cereg=%d ready=%d",
                     i + 1, st.stat, ml307_modem_->network_ready() ? 1 : 0);
            if (st.stat == 1 || st.stat == 5 || ml307_modem_->network_ready()) {
                ESP_LOGI(TAG, "ML307 registered during prepare");
                break;
            }
            if (st.stat == 3) {
                ESP_LOGE(TAG, "ML307 CEREG=3 registration DENIED");
                LogMl307At(uart, "AT+CEER");
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
        LogMl307At(uart, "AT+CGATT?");
        LogMl307At(uart, "AT+COPS?");
        LogMl307At(uart, "AT+CSQ");
        LogMl307At(uart, "AT+CTZU=1");
        LogMl307At(uart, "AT+CCLK?");
    }

    bool ActivateMl307Pdp(int timeout_ms) {
        if (!ml307_modem_) {
            return false;
        }
        if (ml307_modem_->network_ready()) {
            prefer_network_.SetModem(ml307_modem_.get());
            return true;
        }
        std::lock_guard<std::mutex> lock(ml307_init_mutex_);
        if (!ml307_modem_) {
            return false;
        }
        if (ml307_modem_->network_ready()) {
            prefer_network_.SetModem(ml307_modem_.get());
            return true;
        }
        if (ml307_modem_->SetSleepMode(false)) {
            if (auto uart = ml307_modem_->GetAtUart()) {
                uart->SetUartSleepArmed(false);
            }
        }
        ml307_low_power_ = false;
        vTaskDelay(pdMS_TO_TICKS(1500));
        PrepareMl307Radio(ml307_modem_->GetAtUart().get());
        const auto status = ml307_modem_->WaitForNetworkReady(timeout_ms);
        prefer_network_.SetModem(ml307_modem_.get());
        if (status == NetworkStatus::Ready) {
            ml307_csq_ = ml307_modem_->GetCsq();
            ml307_carrier_ = ml307_modem_->GetCarrierName();
        }
        ESP_LOGI(TAG, "4G AT data ready: status=%d cereg_ready=%d csq=%d",
                 static_cast<int>(status), ml307_modem_->network_ready() ? 1 : 0, ml307_csq_);
        return status == NetworkStatus::Ready && ml307_modem_->network_ready();
    }

    bool EnsureCellularDataReady(int timeout_ms) {
        if (ActivateMl307Pdp(timeout_ms)) {
            // 定位不等服务器连接：PDP 一通就开始定，开机必然采到一次。
            StartMl307Lbs();
            return true;
        }
        ESP_LOGW(TAG, "4G PDP/AT not ready, stay on 4G and retry");
        return false;
    }

    /** 4G 模式一直重试入网。只有确认信号本身连不上才离开 4G。 */
    void StartCellularRetryTask() {
        if (cellular_retry_task_running_.exchange(true)) {
            return;
        }
        BaseType_t created = xTaskCreate([](void* arg) {
            auto* board = static_cast<LichuangDevBoard*>(arg);
            int attempt = 0;
            while (board->force_4g_.load() && !board->IsWifiConfigPendingOrActive() &&
                   !board->ml307_release_requested_.load() &&
                   !board->IsMl307ReadyForTraffic()) {
                vTaskDelay(pdMS_TO_TICKS(ML307_BOOT_RETRY_INTERVAL_MS));
                if (!board->force_4g_.load() || board->IsWifiConfigPendingOrActive() ||
                    board->ml307_release_requested_.load() ||
                    board->IsMl307ReadyForTraffic()) {
                    break;
                }
                ++attempt;
                ESP_LOGW(TAG, "4G not ready, retry %d", attempt);
                if (!board->ml307_modem_) {
                    board->InitializeMl307();
                }
                if (board->EnsureCellularDataReady(ML307_NETWORK_TIMEOUT_MS)) {
                    ESP_LOGI(TAG, "4G ready after retry %d", attempt);
                    board->ScheduleReconnectOnCurrentNetwork(false);
                    break;
                }
                if (board->CellularSignalConfirmedUnusable()) {
                    ESP_LOGW(TAG, "4G signal confirmed unusable after retry %d, leave 4G", attempt);
                    board->FallbackToWifiAfterCellularFailure();
                    board->ScheduleReconnectOnCurrentNetwork(true);
                    break;
                }
            }
            board->cellular_retry_task_running_.store(false);
            vTaskDelete(nullptr);
        }, "4g_retry", 6144, this, 5, nullptr);
        if (created != pdPASS) {
            cellular_retry_task_running_.store(false);
            ESP_LOGE(TAG, "Failed to create 4G retry task");
        }
    }

    bool EnsureWifiStationReady(int timeout_ms) {
        auto& sta = WifiStation::GetInstance();
        if (sta.IsConnected()) {
            return true;
        }
        wifi_mode_t mode = WIFI_MODE_NULL;
        if (esp_wifi_get_mode(&mode) != ESP_OK || mode == WIFI_MODE_NULL) {
            ESP_LOGI(TAG, "WiFi selected: start station and wait for IP");
            sta.Start();
        } else {
            ESP_LOGI(TAG, "WiFi selected: station already up, wait for IP");
        }
        if (!sta.WaitForConnected(timeout_ms)) {
            ESP_LOGW(TAG, "WiFi selected but no IP after %d ms", timeout_ms);
            return false;
        }
        ESP_LOGI(TAG, "WiFi data ready: ip=%s", sta.GetIpAddress().c_str());
        return true;
    }

    bool WaitForMl307Detected(int timeout_ms) {
        if (ml307_modem_) {
            return true;
        }
        StartMl307InitTask();
        ESP_LOGI(TAG, "Waiting for ML307R detect (up to %d ms)", timeout_ms);
        const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
        while (!ml307_modem_) {
            if (xTaskGetTickCount() >= deadline) {
                ESP_LOGW(TAG, "ML307R detect timed out, keep current network");
                return false;
            }
            // 115200 经常要空探好几秒，模块才在 921600 回 AT。
            // 一轮没应到就马上再探，不要把这一轮失败当成模块不存在。
            if (ml307_init_failed_.load() && !ml307_init_task_running_.load()) {
                ESP_LOGW(TAG, "ML307R probe got no AT, retry detect");
                StartMl307InitTask(true);
            }
            vTaskDelay(pdMS_TO_TICKS(200));
        }
        return true;
    }

    void StopWifiStationIfRunning() {
        wifi_mode_t mode = WIFI_MODE_NULL;
        if (esp_wifi_get_mode(&mode) == ESP_OK && mode != WIFI_MODE_NULL) {
            WifiStation::GetInstance().SetPowerSaveMode(true);
            WifiStation::GetInstance().Stop();
            ESP_LOGI(TAG, "4G selected: WiFi scanning stopped and WiFi powered down");
        }
    }

    void SetMl307UartLowPower(bool enable) {
        if (!force_4g_.load()) {
            return;
        }
        std::lock_guard<std::mutex> lock(ml307_init_mutex_);
        if (!ml307_modem_ || enable == ml307_low_power_) {
            return;
        }
        auto uart = ml307_modem_->GetAtUart();
        if (enable) {
            // sleepmode 2 会把串口锁死，AT 不再应答，只能断电。4G 待机不再进这种休眠。
            ESP_LOGI(TAG, "ML307 UART sleep skipped to avoid hang");
            return;
        }
        const bool ok = ml307_modem_->SetSleepMode(false, 0);
        if (ok) {
            ml307_low_power_ = false;
            if (uart) {
                uart->SetUartSleepArmed(false);
            }
            ESP_LOGI(TAG, "ML307 UART normal");
        } else {
            ESP_LOGW(TAG, "ML307 UART wake failed");
        }
    }

    void SleepMl307ForWifi() {
        if (!ml307_modem_ || force_4g_.load() || ml307_low_power_) {
            return;
        }
        // 关射频，不进 sleepmode 2，串口保持醒着，避免下次切回 4G 假死。
        auto uart = ml307_modem_->GetAtUart();
        if (!uart || !uart->SendCommand("AT+CFUN=4", 15000)) {
            ESP_LOGW(TAG, "WiFi selected: ML307 flight mode failed");
            return;
        }
        ml307_low_power_ = true;
        ESP_LOGI(TAG, "WiFi selected: ML307 flight mode, UART stays awake");
    }

    /** P16/P17 空闲为低。P17 拉高经三极管把 ML307C 的 PWR_ON/OFF 拉低。
     * 模块已经开机时要按住 3.5s~4s 才会关机。P15 先拉低；插着 USB 时主板还活着，这个键才按得动。 */
    void PowerOffMl307(void) {
#if ENABLE_PCA9557
        if (!pca9557_is_initialized()) {
            ESP_LOGW(TAG, "ML307 power off skipped, expander not ready");
            return;
        }
        pca9557_set_level(PCA9557_PIN_ML307_RST, false);
        ESP_LOGI(TAG, "ML307 power off: P17 PWRKEY %d ms", ML307_PWRKEY_OFF_MS);
        pca9557_set_level(PCA9557_PIN_ML307_PWR, true);
        vTaskDelay(pdMS_TO_TICKS(ML307_PWRKEY_OFF_MS));
        pca9557_set_level(PCA9557_PIN_ML307_PWR, false);
        ESP_LOGI(TAG, "ML307 PWRKEY released");
#else
        ESP_LOGW(TAG, "ML307 P16/P17 unavailable");
#endif
    }

    /** P16/P17 空闲为低。P17 拉高经三极管把 ML307C 的 PWR_ON/OFF 拉低，保持 2.5s 开机。 */
    void PulseMl307For4g(void) {
#if ENABLE_PCA9557
        pca9557_set_level(PCA9557_PIN_ML307_RST, false);
        pca9557_set_level(PCA9557_PIN_ML307_PWR, false);
        vTaskDelay(pdMS_TO_TICKS(20));
        ESP_LOGI(TAG, "ML307 enter 4G: P16 reset released, P17 PWRKEY %d ms",
                 ML307_PWRKEY_PULSE_MS);
        pca9557_set_level(PCA9557_PIN_ML307_PWR, true);
        vTaskDelay(pdMS_TO_TICKS(ML307_PWRKEY_PULSE_MS));
        pca9557_set_level(PCA9557_PIN_ML307_PWR, false);
        pca9557_set_level(PCA9557_PIN_ML307_RST, false);
#else
        ESP_LOGW(TAG, "ML307 P16/P17 unavailable");
#endif
    }

    /** 切到 WiFi 时这两脚也必须松开，不能带着复位或开机键重启。 */
    void ReleaseMl307Pins(void) {
#if ENABLE_PCA9557
        pca9557_set_level(PCA9557_PIN_ML307_RST, false);
        pca9557_set_level(PCA9557_PIN_ML307_PWR, false);
        ESP_LOGI(TAG, "ML307 P16/P17 released");
#endif
    }

    /** 切模式重启前调用，不看 force_4g。休眠中的模块下次开机经常探不到 AT。 */
    void WakeMl307Radio() {
        if (!ml307_modem_) {
            return;
        }
        if (!ml307_modem_->SetSleepMode(false, 0)) {
            ESP_LOGW(TAG, "ML307 wake before 4G boot failed");
        }
        ml307_low_power_ = false;
        if (auto uart = ml307_modem_->GetAtUart()) {
            uart->SetUartSleepArmed(false);
            if (!uart->SendCommand("AT+CFUN=1", 15000)) {
                ESP_LOGW(TAG, "ML307 CFUN=1 before 4G boot failed");
            }
        }
        ESP_LOGI(TAG, "ML307 radio on before 4G boot");
    }

    /** 切到 WiFi 前让 LTE 射频停下来，避免和 WiFi 同时发射。 */
    void SleepMl307Radio() {
        if (!ml307_modem_ || ml307_low_power_) {
            return;
        }
        auto uart = ml307_modem_->GetAtUart();
        if (!uart || !uart->SendCommand("AT+CFUN=4", 15000)) {
            ESP_LOGW(TAG, "ML307 flight mode before WiFi boot failed");
            return;
        }
        ml307_low_power_ = true;
        ESP_LOGI(TAG, "ML307 flight mode before WiFi boot, UART stays awake");
    }

    /** 2 格及以上（CSQ 21–31）才算还能用。 */
    static bool Ml307CsqUsable(int csq) {
        return csq > ML307_POOR_CSQ_MAX && csq <= 31;
    }

    /** 真实的差信号（CSQ 0–10）。11 及以上、99=未知、读失败都不算。 */
    static bool Ml307CsqConfirmedPoor(int csq) {
        return csq >= 0 && csq <= ML307_POOR_CSQ_MAX;
    }

    bool ReadMl307Csq(int* csq_out) {
        if (csq_out == nullptr || ml307_recovering_.load()) {
            return false;
        }
        AtModem* modem = nullptr;
        std::shared_ptr<AtUart> uart;
        {
            std::lock_guard<std::mutex> lock(ml307_init_mutex_);
            if (!ml307_modem_) {
                return false;
            }
            modem = ml307_modem_.get();
            uart = ml307_modem_->GetAtUart();
        }
        if (modem == nullptr || !uart || !uart->SendCommand("AT+CSQ", 1000)) {
            return false;
        }
        const int csq = modem->GetCsq();
        if (csq < 0) {
            return false;
        }
        ml307_csq_ = csq;
        *csq_out = csq;
        return true;
    }

    /**
     * 连续读到真实差信号才算 4G 信号确认连不上。
     * 中途读失败、CSQ 99、信号变好或网络已经就绪，都继续留在 4G。
     */
    bool CellularSignalConfirmedUnusable() {
        if (!ml307_modem_ || IsMl307ReadyForTraffic()) {
            return false;
        }
        for (int i = 0; i < ML307_POOR_CSQ_STREAK; ++i) {
            if (!force_4g_.load() || ml307_release_requested_.load() ||
                IsMl307ReadyForTraffic()) {
                return false;
            }
            int csq = -1;
            if (!ReadMl307Csq(&csq) || !Ml307CsqConfirmedPoor(csq)) {
                ESP_LOGI(TAG, "4G not confirmed unusable (csq=%d)", csq);
                return false;
            }
            if (i + 1 < ML307_POOR_CSQ_STREAK) {
                vTaskDelay(pdMS_TO_TICKS(ML307_CSQ_POLL_MS));
            }
        }
        ESP_LOGW(TAG, "4G signal confirmed unusable, csq=%d", ml307_csq_);
        return true;
    }

    /**
     * 软重启模块并重新入网。信号回到 2 格及以上则留在 4G。
     * 重启后仍差，要再确认是真实差信号才允许切 WiFi。必须在 4g_sig 任务里跑。
     */
    bool RebootMl307ForSignal() {
        if (auto* display = GetDisplay()) {
            display->ShowNotification("4G信号差，正在重启模块...", 60000);
        }
        ESP_LOGW(TAG, "4G signal poor (csq=%d), soft-reboot module once", ml307_csq_);
        PowerCycleMl307();
        if (!force_4g_.load() || ml307_release_requested_.load()) {
            return false;
        }
        InitializeMl307(true);
        if (!ml307_modem_ || !EnsureCellularDataReady(ML307_NETWORK_TIMEOUT_MS)) {
            ESP_LOGW(TAG, "4G not ready after module reboot");
            return false;
        }
        for (int i = 0; i < ML307_POOR_CSQ_STREAK; ++i) {
            if (!force_4g_.load()) {
                return false;
            }
            int csq = -1;
            if (ReadMl307Csq(&csq) && Ml307CsqUsable(csq)) {
                ESP_LOGI(TAG, "4G signal recovered after module reboot, csq=%d", csq);
                if (auto* display = GetDisplay()) {
                    display->ShowNotification("4G信号已恢复");
                    display->UpdateStatusBar(true);
                }
                ScheduleReconnectOnCurrentNetwork(false);
                return true;
            }
            vTaskDelay(pdMS_TO_TICKS(ML307_CSQ_POLL_MS));
        }
        ESP_LOGW(TAG, "4G signal still poor after module reboot, csq=%d", ml307_csq_);
        return false;
    }

    void StartCellularSignalRecover() {
        if (cellular_signal_recover_running_.exchange(true)) {
            return;
        }
        BaseType_t created = xTaskCreate([](void* arg) {
            auto* board = static_cast<LichuangDevBoard*>(arg);
            bool stay_on_4g = false;
            if (!board->cellular_reboot_tried_.exchange(true)) {
                stay_on_4g = board->RebootMl307ForSignal();
                if (stay_on_4g) {
                    board->cellular_reboot_tried_.store(false);
                }
            }
            if (!stay_on_4g && board->force_4g_.load() &&
                !board->ml307_release_requested_.load()) {
                if (board->CellularSignalConfirmedUnusable()) {
                    board->FallbackToWifiAfterCellularFailure();
                    board->ScheduleReconnectOnCurrentNetwork(true);
                    board->cellular_reboot_tried_.store(false);
                } else {
                    ESP_LOGW(TAG, "4G recover failed but signal not confirmed dead, stay on 4G");
                    board->StartCellularRetryTask();
                }
            }
            board->cellular_signal_recover_running_.store(false);
            vTaskDelete(nullptr);
        }, "4g_recover", 12288, this, 5, nullptr);
        if (created != pdPASS) {
            cellular_signal_recover_running_.store(false);
            ESP_LOGE(TAG, "Failed to create 4G signal recover task");
        }
    }

    /**
     * MQTT/TCP 的 AT 不应答，但模块多半还在网上。用 CFUN=1,1 重启协议栈，
     * 不拆串口、不切 WiFi。AT 本身也不回时，只能断电。冷却期内不重复重启。
     */
    void StartServerLinkRecover() {
        if (!force_4g_.load() || ml307_modem_ == nullptr || ml307_release_requested_.load() ||
            IsWifiConfigPendingOrActive() || ml307_recovering_.load() ||
            cellular_signal_recover_running_.load()) {
            return;
        }
        const int64_t now = esp_timer_get_time();
        if (now < server_link_reboot_cooldown_us_.load()) {
            return;
        }
        if (server_link_reboot_running_.exchange(true)) {
            return;
        }
        BaseType_t created = xTaskCreate([](void* arg) {
            auto* board = static_cast<LichuangDevBoard*>(arg);
            board->server_link_reboot_cooldown_us_.store(
                esp_timer_get_time() +
                static_cast<int64_t>(ML307_SERVER_REBOOT_COOLDOWN_MS) * 1000);
            board->ml307_recovering_.store(true);
            bool relink = false;
            auto uart = board->ml307_modem_ ? board->ml307_modem_->GetAtUart() : nullptr;
            const bool at_ok = uart &&
                (uart->SendCommand("AT", 1500) || uart->SendCommand("AT", 1500));
            if (!at_ok) {
                ESP_LOGW(TAG, "ML307 data AT stuck and plain AT silent, power cycle required");
            } else if (board->force_4g_.load() && !board->ml307_release_requested_.load()) {
                ESP_LOGW(TAG, "ML307 socket AT stuck, reset protocol stack with CFUN=1,1");
                uart->SendCommand("AT+CFUN=1,1", 3000);
                vTaskDelay(pdMS_TO_TICKS(8000));
                if (uart->SetBaudRate(ML307_RUNTIME_BAUD) && board->ml307_modem_) {
                    board->ml307_low_power_ = false;
                    uart->SetUartSleepArmed(false);
                    const auto status =
                        board->ml307_modem_->WaitForNetworkReady(ML307_NETWORK_TIMEOUT_MS);
                    relink = status == NetworkStatus::Ready;
                    if (!relink) {
                        relink = board->EnsureCellularDataReady(ML307_NETWORK_TIMEOUT_MS);
                    }
                } else {
                    ESP_LOGW(TAG, "ML307 silent after CFUN=1,1, power cycle required");
                }
            }
            board->ml307_recovering_.store(false);
            if (relink) {
                board->server_link_reboot_cooldown_us_.store(
                    esp_timer_get_time() +
                    static_cast<int64_t>(ML307_SERVER_REBOOT_COOLDOWN_MS) * 1000);
                board->ScheduleReconnectOnCurrentNetwork(false);
            }
            board->server_link_reboot_running_.store(false);
            vTaskDelete(nullptr);
        }, "4g_link", 16384, this, 5, nullptr);
        if (created != pdPASS) {
            server_link_reboot_running_.store(false);
            server_link_reboot_cooldown_us_.store(0);
            ESP_LOGE(TAG, "Failed to create 4G server-link recover task");
        }
    }

    void StartCellularSignalWatch() {
        if (!force_4g_.load() || cellular_signal_watch_running_.exchange(true)) {
            return;
        }
        BaseType_t created = xTaskCreate([](void* arg) {
            auto* board = static_cast<LichuangDevBoard*>(arg);
            int poor_streak = 0;
            const char* last_icon = nullptr;
            while (!board->ml307_release_requested_.load()) {
                vTaskDelay(pdMS_TO_TICKS(ML307_CSQ_POLL_MS));
                if (!board->force_4g_.load() || board->IsWifiConfigPendingOrActive() ||
                    board->ml307_recovering_.load() ||
                    board->cellular_signal_recover_running_.load() ||
                    board->server_link_reboot_running_.load() ||
                    !board->ml307_modem_ || !board->ml307_modem_->network_ready()) {
                    poor_streak = 0;
                    if (!board->force_4g_.load()) {
                        board->cellular_reboot_tried_.store(false);
                    }
                    continue;
                }
                int csq = -1;
                if (!board->ReadMl307Csq(&csq)) {
                    continue;
                }
                const char* icon = CsqToSignalIcon(csq);
                if (icon != last_icon) {
                    last_icon = icon;
                    if (auto* display = board->GetDisplay()) {
                        display->UpdateStatusBar(true);
                    }
                }
                if (!Ml307CsqConfirmedPoor(csq)) {
                    if (Ml307CsqUsable(csq)) {
                        poor_streak = 0;
                        board->cellular_reboot_tried_.store(false);
                    }
                    continue;
                }
                if (++poor_streak < ML307_POOR_CSQ_STREAK) {
                    continue;
                }
                poor_streak = 0;
                board->StartCellularSignalRecover();
            }
            board->cellular_signal_watch_running_.store(false);
            vTaskDelete(nullptr);
        }, "4g_sig", 6144, this, 5, nullptr);
        if (created != pdPASS) {
            cellular_signal_watch_running_.store(false);
            ESP_LOGE(TAG, "Failed to create 4G signal watch");
        }
    }

    /** WiFi 已断开，或 RSSI 不高于 -85dBm，视为不能再用来通话。 */
    bool WifiLinkUnusable(int* rssi_out) const {
        auto& sta = WifiStation::GetInstance();
        if (!sta.IsConnected()) {
            if (rssi_out) {
                *rssi_out = 0;
            }
            return true;
        }
        const int rssi = sta.GetRssi();
        if (rssi_out) {
            *rssi_out = rssi;
        }
        return rssi <= -85;
    }

    void FailoverWifiTo4g(const char* reason, int rssi) {
        if (force_4g_.load() || IsWifiConfigPendingOrActive()) {
            return;
        }
        ESP_LOGW(TAG, "WiFi unusable (%s rssi=%d), switch to 4G", reason, rssi);
        if (auto* display = GetDisplay()) {
            display->ShowNotification("WiFi信号差，正在切换到4G...");
        }
        if (!ml307_modem_) {
            StartMl307InitTask();
        }
        if (ml307_modem_) {
            ml307_modem_->SetSleepMode(false);
            ml307_low_power_ = false;
        }
        PersistForce4g(true);
        StopWifiStationIfRunning();
        const bool ready = IsMl307ReadyForTraffic() || ActivateMl307Pdp(3000);
        if (!ready) {
            ESP_LOGW(TAG, "4G not ready immediately after WiFi failover, keep retrying");
            StartCellularRetryTask();
        }
        StartCellularSignalWatch();
        ScheduleReconnectOnCurrentNetwork(false);
    }

    void StartWifiLinkWatch() {
        if (force_4g_.load() || IsWifiConfigPendingOrActive()) {
            return;
        }
        if (wifi_link_watch_running_.exchange(true)) {
            return;
        }
        BaseType_t created = PsramTaskCreate([](void* arg) {
            auto* board = static_cast<LichuangDevBoard*>(arg);
            int poor_streak = 0;
            while (!board->force_4g_.load() && !board->IsWifiConfigPendingOrActive()) {
                vTaskDelay(pdMS_TO_TICKS(1000));
                if (board->force_4g_.load() || board->IsWifiConfigPendingOrActive()) {
                    break;
                }
                int rssi = 0;
                if (!board->WifiLinkUnusable(&rssi)) {
                    poor_streak = 0;
                    board->SleepMl307ForWifi();
                    continue;
                }
                poor_streak++;
                const bool lost = !WifiStation::GetInstance().IsConnected();
                // 断开马上切；极差连续 2 秒再切。从发现到切走不超过 5 秒。
                if (lost || poor_streak >= 2) {
                    board->StartWifiFailoverTask(lost, rssi);
                    break;
                }
            }
            board->wifi_link_watch_running_.store(false);
            PsramTaskDeleteSelf();
        }, "wifi_watch", 6144, this, 5, nullptr);
        if (created != pdPASS) {
            wifi_link_watch_running_.store(false);
            ESP_LOGE(TAG, "Failed to create WiFi link watch");
        }
    }

    // 切 4G 要写 NVS、停 WiFi，wifi_watch 的栈在 PSRAM，不能在里面做。
    void StartWifiFailoverTask(bool lost, int rssi) {
        wifi_failover_lost_ = lost;
        wifi_failover_rssi_ = rssi;
        BaseType_t created = xTaskCreate([](void* arg) {
            auto* board = static_cast<LichuangDevBoard*>(arg);
            board->FailoverWifiTo4g(board->wifi_failover_lost_ ? "lost" : "weak",
                                    board->wifi_failover_rssi_);
            vTaskDelete(nullptr);
        }, "wifi_failover", 6144, this, 5, nullptr);
        if (created != pdPASS) {
            ESP_LOGE(TAG, "Failed to create WiFi failover task");
        }
    }

    void ScheduleReconnectOnCurrentNetwork(bool sleep_modem_after) {
        auto& app = Application::GetInstance();
        if (!app.HasProtocol()) {
            if (sleep_modem_after) {
                SleepMl307ForWifi();
            }
            return;
        }
        app.Schedule([this, sleep_modem_after]() {
            Application::GetInstance().ReconnectOnCurrentNetwork();
            if (sleep_modem_after) {
                SleepMl307ForWifi();
            }
        });
    }

    void PersistForce4g(bool on) {
        force_4g_.store(on);
        prefer_network_.SetForce4g(on);
        if (on) {
            cellular_wifi_fallback_started_.store(false);
        }
        wifi_mode_trial_ = false;
        Settings settings("network", true);
        settings.EraseKey("wifi_try");
        settings.SetInt("force_4g", on ? 1 : 0);
        settings.SetInt("type", on ? 1 : 0);
        // 切换网络模式只动 network 命名空间，SsidManager 保存在 wifi 命名空间的
        // SSID/密码不受影响。这里打一条日志便于现场确认“切到 4G 后 WiFi 凭据还在”。
        ESP_LOGI(TAG, "网络模式持久化为 %s，已保存 WiFi 凭据 %u 条（切换模式不会清除）",
                 on ? "4G" : "WiFi",
                 static_cast<unsigned>(SsidManager::GetInstance().GetSsidList().size()));
    }

    /** 开机网络模式：NVS 没有明确记录时一律 4G，试用中的 WiFi 模式本次开机走 WiFi。 */
    void ResolveBootNetworkPreference() {
        Settings settings("network", false);
        const bool confirmed_4g = settings.GetInt("force_4g", 1) == 1 ||
                                  settings.GetInt("type", 0) == 1;
        wifi_mode_trial_ = settings.GetInt("wifi_try", 0) == 1;

        const bool prefer_4g = confirmed_4g && !wifi_mode_trial_;
        force_4g_.store(prefer_4g);
        prefer_network_.SetForce4g(prefer_4g);
        ESP_LOGI(TAG, "Network preference: %s (wifi trial=%d, wifi config requested=%d)",
                 prefer_4g ? "4G" : "WiFi", wifi_mode_trial_ ? 1 : 0, wifi_config_mode_ ? 1 : 0);
    }

    /** 申请 WiFi 模式：跨重启有效，直到连上 WiFi（确认）或放弃（回 4G）。 */
    void ArmWifiModeTrial() {
        if (wifi_mode_trial_) {
            return;
        }
        wifi_mode_trial_ = true;
        Settings settings("network", true);
        settings.SetInt("wifi_try", 1);
    }

    /** WiFi 模式只有真的连上路由器才写进 NVS，否则下次开机仍是 4G 模式。 */
    void FinishWifiModeTrial(bool wifi_connected) {
        if (!wifi_mode_trial_) {
            return;
        }
        ESP_LOGI(TAG, "WiFi mode trial %s",
                 wifi_connected ? "confirmed by connection" : "given up, back to 4G");
        PersistForce4g(!wifi_connected);
    }

    /** 4G 模式：WiFi 协议栈完全不启动，只等 ML307R 注册 + PDP。 */
    void StartCellularOnlyNetwork() {
        ESP_LOGI(TAG, "StartNetwork: 4G mode, WiFi stack stays down");
        prefer_network_.SetForce4g(true);
        StartCellularSignalWatch();
        if (auto* display = GetDisplay()) {
            display->ShowNotification("正在连接4G网络...", 30000);
        }
        if (!ml307_modem_) {
            StartMl307InitTask();
        }
    }

    void FallbackToWifiAfterCellularFailure(bool module_missing = false) {
        if (!force_4g_.load() || cellular_wifi_fallback_started_.exchange(true)) {
            return;
        }
        const bool has_saved_wifi = !SsidManager::GetInstance().GetSsidList().empty();
        ESP_LOGW(TAG, "%s, switch to WiFi (saved_ssid=%d)",
                 module_missing ? "4G module not detected" : "4G signal confirmed unusable",
                 has_saved_wifi ? 1 : 0);

        // 先阻止 ML307 探测任务继续重试，再释放已创建的串口和模块对象。
        ml307_release_requested_.store(true);
        ReleaseMl307Modem();
        PersistForce4g(false);

        if (auto* display = GetDisplay()) {
            const char* text = module_missing
                ? (has_saved_wifi ? "未检测到4G模块，正在切换到WiFi..."
                                  : "未检测到4G模块，进入WiFi配网...")
                : (has_saved_wifi ? "4G信号不可用，正在切换到WiFi..."
                                  : "4G信号不可用，进入WiFi配网...");
            display->ShowNotification(text);
        }

        // 有保存的 SSID 时直接连接；没有则由 WifiBoard::StartNetwork 进入配网。
        WifiBoard::StartNetwork();
        prefer_network_.SetModem(nullptr);
        prefer_network_.SetForce4g(false);
    }

    /**
     * 语音键长按 5s 在 4G 模式和 WiFi 模式之间切换，切完重启生效。
     * 切到 WiFi 时只写试用标记（没配过网的同时请求配网界面），NVS 里仍是 4G，
     * 所以在配网界面直接关机再开机又回到 4G 模式。
     */
    void SwitchNetworkModeAndRestart() {
        auto* display = GetDisplay();
        const bool to_4g = !force_4g_.load();
        const bool need_provisioning = !to_4g && SsidManager::GetInstance().GetSsidList().empty();
        // 先把模式写进 NVS 再动 4G 模块。AT 最长要等 15 秒，而且以前这个任务只有 4KB
        // 栈，经常在落盘之前就溢出，长按看起来完全没反应。
        if (to_4g) {
            PersistForce4g(true);
            // 切到 4G 绝不能带出配网界面：清掉可能残留在 NVS 里的配网请求。
            // force_ap 是唯一能在下次开机构造函数里直接把 wifi_config_mode_ 立起来的键。
            {
                Settings wifi_settings("wifi", true);
                wifi_settings.EraseKey("force_ap");
            }
            ESP_LOGI(TAG, "Voice key: switch to 4G mode and restart");
        } else {
            if (need_provisioning) {
                Settings settings("wifi", true);
                settings.SetInt("force_ap", 1);
                settings.SetInt("cfg_submode", kWifiConfigSubModeBle);
            }
            ArmWifiModeTrial();
            ESP_LOGI(TAG, "Voice key: switch to WiFi mode and restart (provisioning=%d)",
                     need_provisioning ? 1 : 0);
        }
        // 标记本次重启是切换网络模式：5 秒长按 + 提示 + 重启通常比用户松手更快，
        // 对话键会保持按下跨过复位。没有这个标记时，开机检测会把它当成
        // “按住对话键要配网”，于是切到 WiFi（或切到 4G）后直接进强制配网界面。
        // Settings 析构时会 nvs_commit，必须在动射频和 esp_restart() 之前结束作用域。
        {
            Settings settings("network", true);
            settings.SetInt(kKeyIgnoreBootKey, 1);
        }
        if (display) {
            display->ShowNotification(to_4g ? "正在切换到4G模式..."
                                            : (need_provisioning ? "正在切换到WiFi配网..."
                                                                 : "正在切换到WiFi模式..."));
        }
        // 切换前先停掉协议/MQTT 并等任务退出，避免射频释放后 MQTT 任务还在
        // 重连、在 lwIP mbox 已失效时做 DNS 解析触发 assert 重启。
        if (Application::GetInstance().HasProtocol()) {
            Application::GetInstance().ReleaseProtocolTransport();
            vTaskDelay(pdMS_TO_TICKS(300));
        }
        if (to_4g) {
            PulseMl307For4g();
            WakeMl307Radio();
        } else {
            ReleaseMl307Pins();
            SleepMl307Radio();
        }
        vTaskDelay(pdMS_TO_TICKS(800));
        ESP_LOGI(TAG, "Network mode saved, restarting");
        esp_restart();
    }

    bool IsMl307ReadyForTraffic() const {
        return ml307_modem_ && ml307_modem_->network_ready();
    }

    void Toggle4gAndWifi() {
        auto* display = GetDisplay();
        auto& app = Application::GetInstance();
        const bool using_4g = force_4g_.load();

        auto state = app.GetDeviceState();
        if (state == kDeviceStateListening || state == kDeviceStateSpeaking ||
            state == kDeviceStateConnecting) {
            app.StopListening();
        }
        app.SetDeviceState(kDeviceStateIdle);

        if (app.GetDeviceState() == kDeviceStateWifiConfiguring || !using_4g) {
            if (app.GetDeviceState() == kDeviceStateWifiConfiguring) {
                ExitWifiConfigMode();
            }
            if (!IsMl307ReadyForTraffic()) {
                ESP_LOGW(TAG, "Switch to 4G aborted: ML307R not ready");
                if (display) {
                    display->ShowNotification("4G 未就绪");
                    display->UpdateStatusBar(true);
                }
                return;
            }
            if (app.HasProtocol()) {
                app.ReleaseProtocolTransport();
            }
            StopWifiStationIfRunning();
            vTaskDelay(pdMS_TO_TICKS(200));
            PersistForce4g(true);
            StartCellularSignalWatch();
            if (display) {
                display->UpdateStatusBar(true);
            }
            ESP_LOGI(TAG, "Switch network -> 4G, WiFi off");
            ScheduleReconnectOnCurrentNetwork(false);
            return;
        }

        PersistForce4g(false);
        if (display) {
            display->UpdateStatusBar(true);
        }
        ESP_LOGI(TAG, "Switch network -> WiFi (no reboot)");
        if (SsidManager::GetInstance().GetSsidList().empty()) {
            EnterWifiConfigFromChatKey();
            return;
        }
        if (!EnsureWifiStationReady(GetWifiConnectTimeoutMs())) {
            ESP_LOGW(TAG, "WiFi start failed, revert to 4G");
            PersistForce4g(true);
            StopWifiStationIfRunning();
            if (display) {
                display->UpdateStatusBar(true);
            }
            ScheduleReconnectOnCurrentNetwork(false);
            return;
        }
        ScheduleReconnectOnCurrentNetwork(true);
        StartWifiLinkWatch();
    }

    bool IsUsingCellular() const {
        return prefer_network_.IsPreferCellular();
    }

    ActiveNetwork ResolveActiveNetwork() const {
        if (IsUsingCellular() && ml307_modem_ && ml307_modem_->network_ready()) {
            return ActiveNetwork::Cellular;
        }
        if (WifiStation::GetInstance().IsConnected()) {
            return ActiveNetwork::Wifi;
        }
        return ActiveNetwork::Unknown;
    }

    void AnnounceActiveNetwork() {
        const ActiveNetwork resolved = ResolveActiveNetwork();
        if (resolved == ActiveNetwork::Unknown) {
            ESP_LOGW(TAG, "Protocol connected but active network is unresolved");
            return;
        }

        active_network_ = resolved;
        Settings settings("network", true);
        settings.SetInt("active_link", static_cast<int>(resolved));

        if (network_announced_this_boot_ && announced_network_ == resolved) {
            return;
        }
        network_announced_this_boot_ = true;
        announced_network_ = resolved;

        const bool cellular = resolved == ActiveNetwork::Cellular;
        if (auto* display = GetDisplay()) {
            display->ShowNotification(cellular
                ? Lang::Strings::SWITCH_TO_4G_NETWORK
                : Lang::Strings::SWITCH_TO_WIFI_NETWORK);
            display->UpdateStatusBar(true);
        }
        Application::GetInstance().PlaySound(cellular
            ? Lang::Sounds::OGG_4G_MODE
            : Lang::Sounds::OGG_WIFI_MODE);
        ESP_LOGI(TAG, "Active network recorded and announced: %s",
                 cellular ? "4G" : "WiFi");
    }

    static const char* CsqToSignalIcon(int csq) {
        // 满格仍是 CSQ 25–31。原来 3 格从 CSQ 20 起，这个强度改成 1 格；
        // 21–24 均分成 2 格和 3 格。比 20 更弱但仍有信号的也显示 1 格。
        if (csq >= 25 && csq <= 31) {
            return FONT_AWESOME_SIGNAL_STRONG;
        }
        if (csq >= 23 && csq <= 24) {
            return FONT_AWESOME_SIGNAL_GOOD;
        }
        if (csq >= 21 && csq <= 22) {
            return FONT_AWESOME_SIGNAL_FAIR;
        }
        if (csq >= 0 && csq <= 20) {
            return FONT_AWESOME_SIGNAL_WEAK;
        }
        return FONT_AWESOME_SIGNAL_OFF;
    }
#endif

    void InitializeSpi() {
        if (display_spi_ready_) {
            return;
        }
        BOARD_LOCAL_BOOT_TRACE("TRACE: InitializeSpi enter\n");
        spi_bus_config_t buscfg = {};
        buscfg.mosi_io_num = GPIO_NUM_47;
        buscfg.miso_io_num = GPIO_NUM_NC;
        buscfg.sclk_io_num = GPIO_NUM_48;
        buscfg.quadwp_io_num = GPIO_NUM_NC;
        buscfg.quadhd_io_num = GPIO_NUM_NC;
        buscfg.max_transfer_sz = DISPLAY_WIDTH * DISPLAY_HEIGHT * sizeof(uint16_t);
        ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO));
        display_spi_ready_ = true;
        BOARD_LOCAL_BOOT_TRACE("TRACE: InitializeSpi exit\n");
    }

    /**
     * 4G 模式下单击不进配网：4G 下要配网得先长按 5s 切到 WiFi。
     * WiFi 模式下，“开机网络启动阶段（StartNetwork 还在扫描/连接）的一次真实单击”
     * 就是用户主动要求强制配网，试用态（刚切到 WiFi、或上次没连上，wifi_try 还在）
     * 同样允许。长按切模式跨复位后松手产生的那一次单击，由
     * cross_reset_click_pending_ 单独吞掉，不再靠这里整段屏蔽。
     */
    bool AllowChatKeyProvisioning() const {
#if ENABLE_ML307_4G
        return !force_4g_.load();
#else
        return true;
#endif
    }

    void InitializeButtons() {
        // 切模式是靠主动重启生效的：按键常常横跨复位。注册回调前先看一眼电平，
        // 还按着就说明这是重启前那一次按压，它的松手不能算用户的单击/长按。
        if (boot_from_network_switch_) {
            // 无论此刻是否还按着，都先备好“吞掉跨复位松手单击”的标记：用户真正的
            // 新按下会在 OnPressDown 里清掉它，所以不会误吞用户后面的操作。
            cross_reset_click_pending_ = true;
            cross_reset_press_active_ = (gpio_get_level(BOOT_BUTTON_GPIO) == 0);
            ESP_LOGI(TAG, "Boot after network mode switch: chat key %s, swallow its release click",
                     cross_reset_press_active_ ? "still held" : "already released");
        }
        // 语音键按下沿即打印，便于和灯光键一样在日志里确认按键硬件是否工作
        boot_button_.OnPressDown([this]() {
            ESP_LOGI(TAG, "Chat key(GPIO%d): pressed down", BOOT_BUTTON_GPIO);
            // 跨复位那次按压如果还按着，驱动可能才刚轮询到它——那不是用户新按下。
            if (cross_reset_press_active_) {
                return;
            }
            // 用户新按下：跨复位那次可能没产生单击，清掉待吞标记，别吞掉这一次。
            cross_reset_click_pending_ = false;
        });
        boot_button_.OnPressUp([this]() {
            cross_reset_press_active_ = false;
        });
        boot_button_.OnClick([this]() {
            deepsleep_note_activity();
            auto& app = Application::GetInstance();
            // 跨复位按压松手产生的那一次单击：属于切模式的长按，不算配网/对话请求。
            if (cross_reset_click_pending_) {
                cross_reset_click_pending_ = false;
                ESP_LOGI(TAG, "Chat key click ignored: release of the press that spanned the restart");
                return;
            }
            const auto state = app.GetDeviceState();
            const bool startup_provisioning_window =
                !app.HasProtocol() ||
                state == kDeviceStateStarting ||
                state == kDeviceStateActivating;
            if (AllowChatKeyProvisioning() && !WifiStation::GetInstance().IsConnected() &&
                startup_provisioning_window) {
                ESP_LOGI(TAG, "Chat key -> enter WiFi config during startup");
                app.Schedule([this]() { EnterWifiConfigFromChatKey(); });
                return;
            }
            if (AllowChatKeyProvisioning() && !WifiStation::GetInstance().IsConnected() &&
                power_ctrl_consume_wifi_config_request()) {
                app.Schedule([this]() { EnterWifiConfigFromChatKey(); });
                return;
            }
#if ENABLE_PRINTER_HTTP_CLIENT
            if (printer_awaiting_paper_confirm_.load()) {
                PrinterConfirmPaper();
                return;
            }
#endif
            app.ToggleChatState();
        });
#if ENABLE_ML307_4G
        // 长按 5s：4G 模式 <-> WiFi 模式，重启生效。
        // 必须用按键自己的长按阈值，不能再挂一个比阈值更长的附加回调：
        // 驱动只会把阈值往短了改，5s 回调要靠 ±20ms 的时间窗去碰，经常碰不上。
        boot_button_.OnLongPress([this]() {
            deepsleep_note_activity();
            // 跨复位的那次按压还按在手上（切模式的同一个长按），不能再来一次切模式。
            if (cross_reset_press_active_) {
                ESP_LOGI(TAG, "Long press ignored: same press that triggered the restart");
                return;
            }
            if (wifi_mode_switch_task_running_.exchange(true)) {
                return;
            }
            ESP_LOGI(TAG, "Voice key held %d ms: switch network mode (now %s)",
                     WIFI_MODE_SWITCH_HOLD_MS, force_4g_.load() ? "4G" : "WiFi");
            BaseType_t created = xTaskCreate([](void* arg) {
                static_cast<LichuangDevBoard*>(arg)->SwitchNetworkModeAndRestart();
                vTaskDelete(nullptr);
            }, "net_mode_switch", 12288, this, 5, nullptr);
            if (created != pdPASS) {
                wifi_mode_switch_task_running_.store(false);
                ESP_LOGE(TAG, "Failed to create network mode switch task");
            }
        });
#endif

#if CONFIG_USE_DEVICE_AEC
        boot_button_.OnDoubleClick([this]() {
            deepsleep_note_activity();
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateWifiConfiguring) {
                SwitchWifiConfigMode();
            } else if (app.GetDeviceState() == kDeviceStateIdle) {
                if (AUDIO_INPUT_REFERENCE) {
                    app.SetAecMode(app.GetAecMode() == kAecOff ? kAecOnDeviceSide : kAecOff);
                } else {
                    ESP_LOGW(TAG, "Device AEC toggle ignored because AUDIO_INPUT_REFERENCE is disabled");
                }
            }
        });
#else

#endif

#if ENABLE_LED_BUTTON
        if (wifi_config_mode_ && esp_reset_reason() == ESP_RST_SW) {
            led_cross_reset_click_pending_ = true;
            bool held = false;
            if (pca9557_read_led_key(&held) == ESP_OK) {
                led_cross_reset_press_active_ = held;
            }
            ESP_LOGI(TAG, "Boot after provisioning mode switch: light key %s, swallow its release click",
                     led_cross_reset_press_active_ ? "still held" : "already released");
        }
        ESP_LOGI(TAG, "LED button on FCA9555 P13 (toggles GPIO%d PWM light)", LIGHT_CONTROL_GPIO);
#endif
    }

#if ENABLE_PULSE_WAKE
    static void PulseWakeIsr(void* arg) {
        // 必须在 ISR 内立即屏蔽，不能等任务调度后再关，否则串口边沿会形成中断风暴。
        gpio_intr_disable(PULSE_WAKE_GPIO);
        deepsleep_note_pulse_isr();
        BaseType_t higher_priority_woken = pdFALSE;
        vTaskNotifyGiveFromISR(static_cast<TaskHandle_t>(arg), &higher_priority_woken);
        if (higher_priority_woken == pdTRUE) {
            portYIELD_FROM_ISR();
        }
    }

    static bool PulseLevelHeld() {
#if !PULSE_WAKE_ACTIVE_HIGH
        // 低脉冲是串口数据，一个位维持不了 30ms。下降沿本身就算一次唤醒。
        return true;
#else
        const int64_t deadline = esp_timer_get_time() + (int64_t)PULSE_WAKE_MIN_HIGH_MS * 1000;
        while (esp_timer_get_time() < deadline) {
            if (gpio_get_level(PULSE_WAKE_GPIO) != PULSE_WAKE_ACTIVE_LEVEL) {
                return false;
            }
            esp_rom_delay_us(1000);
        }
        return gpio_get_level(PULSE_WAKE_GPIO) == PULSE_WAKE_ACTIVE_LEVEL;
#endif
    }

    static void RearmPulseWakeInterrupt() {
        const bool armed = deepsleep_wake_gpios_armed();
        if (armed && gpio_get_level(PULSE_WAKE_GPIO) == PULSE_WAKE_ACTIVE_LEVEL) {
            // 待机仍是电平唤醒。脚还是有效电平时打开会马上再进中断。
            return;
        }
        const gpio_int_type_t intr = armed ? PULSE_WAKE_WAKEUP_INTR : PULSE_WAKE_EDGE_INTR;
        ESP_ERROR_CHECK(gpio_set_intr_type(PULSE_WAKE_GPIO, intr));
        ESP_ERROR_CHECK(gpio_intr_enable(PULSE_WAKE_GPIO));
    }

    void TriggerVoiceWakeFromPulse() {
        const int64_t detected_us = esp_timer_get_time();
        auto& app = Application::GetInstance();
        deepsleep_note_activity();

        auto backlight = GetBacklight();
        if (backlight != nullptr) {
            backlight->SetBrightness(100, false, 3000);
        }
#if ENABLE_PCA9557
        if (pca9557_is_initialized()) {
            pca9557_indicator_set(true);
        }
#endif

        const auto state = app.GetDeviceState();
        if (state == kDeviceStateSpeaking) {
            ESP_LOGI(TAG, "Pulse wake interrupts TTS and enters listening");
            app.BargeInFromExternalWake(detected_us);
            return;
        }
        if (state == kDeviceStateListening) {
            ESP_LOGI(TAG, "Pulse wake in listening, restart turn");
            app.BargeInFromExternalWake(detected_us);
            return;
        }
        if (state != kDeviceStateIdle) {
            ESP_LOGI(TAG, "Ignore pulse wake, not idle");
            return;
        }
        ESP_LOGI(TAG, "Pulse wake: request server-voice acknowledgement");
        app.StartVoiceChatWithServerAck("在的", detected_us);
    }

    void StartPulseWakeTask() {
        gpio_config_t io = {};
        io.pin_bit_mask = 1ULL << PULSE_WAKE_GPIO;
        io.mode = GPIO_MODE_INPUT;
        // 极性统一由 config.h 的 PULSE_WAKE_ACTIVE_HIGH 决定，和待机轻睡眠唤醒源保持一致
        io.pull_up_en = PULSE_WAKE_PULL_UP_EN;
        io.pull_down_en = PULSE_WAKE_PULL_DOWN_EN;
        io.intr_type = GPIO_INTR_DISABLE;
        ESP_ERROR_CHECK(gpio_config(&io));

        PsramTaskCreate([](void* arg) {
            auto* board = static_cast<LichuangDevBoard*>(arg);
            auto& app = Application::GetInstance();
            TaskHandle_t task = xTaskGetCurrentTaskHandle();

            while (!power_ctrl_is_boot_done()) {
                vTaskDelay(pdMS_TO_TICKS(100));
            }
            while (app.GetDeviceState() == kDeviceStateStarting ||
                   app.GetDeviceState() == kDeviceStateActivating) {
                vTaskDelay(pdMS_TO_TICKS(100));
            }

            esp_err_t isr_service = gpio_install_isr_service(0);
            if (isr_service != ESP_OK && isr_service != ESP_ERR_INVALID_STATE) {
                ESP_LOGE(TAG, "GPIO%d wake ISR service failed: %s",
                         PULSE_WAKE_GPIO, esp_err_to_name(isr_service));
                PsramTaskDeleteSelf();
                return;
            }
            ESP_ERROR_CHECK(gpio_isr_handler_add(PULSE_WAKE_GPIO, PulseWakeIsr, task));
            ESP_ERROR_CHECK(gpio_set_intr_type(PULSE_WAKE_GPIO, PULSE_WAKE_EDGE_INTR));
            ESP_ERROR_CHECK(gpio_intr_enable(PULSE_WAKE_GPIO));
#if PULSE_WAKE_ACTIVE_HIGH
            ESP_LOGI(TAG, "Pulse wake ready on GPIO%d: %s edge (active high), need >=%dms",
                     PULSE_WAKE_GPIO, PULSE_WAKE_EDGE_STR, PULSE_WAKE_MIN_HIGH_MS);
#else
            ESP_LOGI(TAG, "Pulse wake ready on GPIO%d: falling edge (active low), no min width",
                     PULSE_WAKE_GPIO);
#endif

            // 注册时线路已经处于有效电平也要处理一次；多余通知会在重新开中断前清掉。
            if (gpio_get_level(PULSE_WAKE_GPIO) == PULSE_WAKE_ACTIVE_LEVEL) {
                gpio_intr_disable(PULSE_WAKE_GPIO);
                deepsleep_note_pulse_isr();
                xTaskNotifyGive(task);
            }

            while (true) {
                ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
                bool remeasure = true;
                while (remeasure) {
                    remeasure = false;
                    const uint32_t gen = deepsleep_pulse_generation();
                    bool accepted = false;
                    // 毛刺经常是一串短脉冲。连着量几次，都不满最小脉宽就丢掉。
                    for (int attempt = 0; attempt < 3; ++attempt) {
                        if (PulseLevelHeld()) {
                            accepted = true;
                            break;
                        }
                        if (gpio_get_level(PULSE_WAKE_GPIO) != PULSE_WAKE_ACTIVE_LEVEL) {
                            break;
                        }
                    }
                    if (!accepted) {
                        static int64_t last_ignore_log_us = 0;
                        const int64_t now_us = esp_timer_get_time();
                        if (now_us - last_ignore_log_us > 1000000) {
                            last_ignore_log_us = now_us;
                            ESP_LOGI(TAG, "GPIO%d active shorter than %dms, ignore",
                                     PULSE_WAKE_GPIO, PULSE_WAKE_MIN_HIGH_MS);
                        }
                        vTaskDelay(pdMS_TO_TICKS(PULSE_WAKE_REENABLE_MS));
                        ulTaskNotifyTake(pdTRUE, 0);
                        RearmPulseWakeInterrupt();
                        if (ulTaskNotifyTake(pdTRUE, 0) > 0) {
                            remeasure = true;
                            continue;
                        }
                        deepsleep_reject_pulse_wake(gen);
                        continue;
                    }

                    deepsleep_confirm_pulse_wake(gen);
#if PULSE_WAKE_ACTIVE_HIGH
                    ESP_LOGI(TAG, "GPIO%d %s edge held >=%dms, wake voice chat",
                             PULSE_WAKE_GPIO, PULSE_WAKE_EDGE_STR, PULSE_WAKE_MIN_HIGH_MS);
#else
                    ESP_LOGI(TAG, "GPIO%d falling edge, wake voice chat", PULSE_WAKE_GPIO);
#endif
                    board->TriggerVoiceWakeFromPulse();

                    // 一个脉冲只算一次。待机时 gpio_wakeup_enable 会把这根脚改成电平触发，
                    // 不等松开、不改回边沿就开中断，高电平期间每 30ms 都会再唤醒一次，
                    // 播放刚开始就被自己打断。
                    const TickType_t release_deadline = xTaskGetTickCount() + pdMS_TO_TICKS(3000);
                    while (gpio_get_level(PULSE_WAKE_GPIO) == PULSE_WAKE_ACTIVE_LEVEL &&
                           xTaskGetTickCount() < release_deadline) {
                        vTaskDelay(pdMS_TO_TICKS(10));
                    }
                    vTaskDelay(pdMS_TO_TICKS(PULSE_WAKE_REENABLE_MS));
                    ulTaskNotifyTake(pdTRUE, 0);
                    RearmPulseWakeInterrupt();
                }
            }
        }, "pulse_wake", 3072, this, 1, nullptr);
    }
#endif

    void InitializeSt7789Display() {
        if (display_ != nullptr) {
            return;
        }
        BOARD_LOCAL_BOOT_TRACE("TRACE: InitializeSt7789Display enter\n");
        esp_lcd_panel_io_handle_t panel_io = nullptr;
        esp_lcd_panel_handle_t panel = nullptr;
        // 液晶屏控制IO初始化
        ESP_LOGD(TAG, "Install panel IO");
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = GPIO_NUM_NC;
        io_config.dc_gpio_num = GPIO_NUM_21;
        io_config.spi_mode = 3;
        io_config.pclk_hz = DISPLAY_SPI_CLOCK_HZ;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_config, &panel_io));

        // 初始化液晶屏驱动芯片ST7789
        ESP_LOGD(TAG, "Install LCD driver");
        esp_lcd_panel_dev_config_t panel_config = {};
#if ENABLE_PCA9557
        // 新版小慧音箱（FCA9555@0x20）的屏复位在 P11，GPIO14 为扩展芯片中断；
        // 旧版（无 FCA9555@0x20，仅 PCA9557@0x19）的屏硬件复位仍在 GPIO14。
        const bool use_gpio14_lcd_reset = !pca9557_has_fca9555();
        panel_config.reset_gpio_num = use_gpio14_lcd_reset ? GPIO_NUM_14 : GPIO_NUM_NC;
        if (use_gpio14_lcd_reset) {
            ESP_LOGI(TAG, "FCA9555 not present; fallback LCD hardware reset to GPIO14");
        }
#else
        panel_config.reset_gpio_num = GPIO_NUM_14;
#endif
        panel_config.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
        panel_config.bits_per_pixel = 16;
        ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(panel_io, &panel_config, &panel));
        
#if ENABLE_PCA9557
        if (!use_gpio14_lcd_reset && pca9557_lcd_reset() != ESP_OK) {
            ESP_LOGW(TAG, "FCA9555 LCD reset pulse failed");
        }
#endif
        esp_lcd_panel_reset(panel);
        vTaskDelay(pdMS_TO_TICKS(120));

        esp_lcd_panel_init(panel);
        esp_lcd_panel_invert_color(panel, true);
        esp_lcd_panel_swap_xy(panel, DISPLAY_SWAP_XY);
        esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
        display_ = new SpiLcdDisplay(panel_io, panel,
                                    DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY,
                                    {
                                        .text_font = &font_puhui_20_4,
                                        .icon_font = &font_awesome_20_4,
#if CONFIG_USE_WECHAT_MESSAGE_STYLE
                                        .emoji_font = font_emoji_32_init(),
#else
                                        .emoji_font = font_emoji_64_init(),
#endif
                                    });
        BOARD_LOCAL_BOOT_TRACE("TRACE: InitializeSt7789Display exit display=%p\n", display_);
    }

    void InitializeTouch()
    {
        esp_lcd_touch_handle_t tp;
        esp_lcd_touch_config_t tp_cfg = {
            .x_max = DISPLAY_HEIGHT,
            .y_max = DISPLAY_WIDTH,
            .rst_gpio_num = GPIO_NUM_NC, // Shared with LCD reset
            .int_gpio_num = GPIO_NUM_NC, 
            .levels = {
                .reset = 0,
                .interrupt = 0,
            },
            .flags = {
                .swap_xy = 1,
                .mirror_x = 1,
                .mirror_y = 0,
            },
        };
        esp_lcd_panel_io_handle_t tp_io_handle = NULL;
        esp_lcd_panel_io_i2c_config_t tp_io_config = ESP_LCD_TOUCH_IO_I2C_FT5x06_CONFIG();
        tp_io_config.scl_speed_hz = 400000;

        esp_lcd_new_panel_io_i2c(i2c_bus_, &tp_io_config, &tp_io_handle);
        esp_lcd_touch_new_i2c_ft5x06(tp_io_handle, &tp_cfg, &tp);
        assert(tp);

        /* Add touch input (for selected screen) */
        const lvgl_port_touch_cfg_t touch_cfg = {
            .disp = lv_display_get_default(), 
            .handle = tp,
        };

        lvgl_port_add_touch(&touch_cfg);
    }

    void InitializeCamera() {
        BOARD_LOCAL_BOOT_TRACE("TRACE: InitializeCamera enter\n");
#if ENABLE_PCA9557
        (void)s_camera_power_hooks;
#endif

        camera_config_t config = {};
        config.pin_d0 = CAMERA_PIN_D0;
        config.pin_d1 = CAMERA_PIN_D1;
        config.pin_d2 = CAMERA_PIN_D2;
        config.pin_d3 = CAMERA_PIN_D3;
        config.pin_d4 = CAMERA_PIN_D4;
        config.pin_d5 = CAMERA_PIN_D5;
        config.pin_d6 = CAMERA_PIN_D6;
        config.pin_d7 = CAMERA_PIN_D7;
        config.pin_xclk = CAMERA_PIN_XCLK;
        config.pin_pclk = CAMERA_PIN_PCLK;
        config.pin_vsync = CAMERA_PIN_VSYNC;
        config.pin_href = CAMERA_PIN_HREF;
        // 复用板级 I2C 总线（sccb-ng 共享模式）：
        // pin_sccb_sda/scl 置 -1 + 指定已初始化的端口号，
        // 摄像头会调用 SCCB_Use_Port，不再自建/配置/销毁 I2C 总线，
        // 从而与音频编解码器、PCA9557 共用同一条总线而不冲突。
        config.pin_sccb_sda = -1;
        config.pin_sccb_scl = -1;
        config.sccb_i2c_port = BOARD_I2C_PORT;
        config.pin_pwdn = CAMERA_PIN_PWDN;
        config.pin_reset = CAMERA_PIN_RESET;
        config.xclk_freq_hz = XCLK_FREQ_HZ;
        config.pixel_format = PIXFORMAT_RGB565;
        config.frame_size = FRAMESIZE_QVGA;
        config.jpeg_quality = 12;
        config.fb_count = 1;
        config.fb_location = CAMERA_FB_IN_PSRAM;
        config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;

        ESP_LOGI(TAG, "Camera config: D0=%d D1=%d D2=%d D3=%d D4=%d D5=%d D6=%d D7=%d",
                 config.pin_d0, config.pin_d1, config.pin_d2, config.pin_d3,
                 config.pin_d4, config.pin_d5, config.pin_d6, config.pin_d7);
        ESP_LOGI(TAG, "Camera sync config: XCLK=%d PCLK=%d VSYNC=%d HREF=%d XCLK_FREQ=%d",
                 config.pin_xclk, config.pin_pclk, config.pin_vsync, config.pin_href,
                 config.xclk_freq_hz);
        ESP_LOGI(TAG, "Camera SCCB config: SDA=%d SCL=%d I2C_PORT=%d PWDN=%d RESET=%d",
                 config.pin_sccb_sda, config.pin_sccb_scl, config.sccb_i2c_port,
                 config.pin_pwdn, config.pin_reset);
        ESP_LOGI(TAG, "Camera frame config: pixel_format=%d frame_size=%d jpeg_quality=%d fb_count=%d fb_location=%d grab_mode=%d",
                 config.pixel_format, config.frame_size, config.jpeg_quality, config.fb_count,
                 config.fb_location, config.grab_mode);

        camera_ = new Esp32Camera(config);
        camera_->SetHMirror(false);
        camera_->SetSoftwareHMirror(true);
        camera_->SetVFlip(true);
        if (!camera_->IsInitialized()) {
            ESP_LOGW(TAG, "Camera probe failed at boot, keep object and retry before capture");
        } else {
            // 开机探测完就关掉驱动和电源。拍照前再上电、重新初始化。
            camera_->Suspend();
        }
        ESP_LOGI(TAG, "Camera initialization completed: camera=%p", camera_);
        BOARD_LOCAL_BOOT_TRACE("TRACE: InitializeCamera exit camera=%p\n", camera_);
    }

    void InitializeLed(){
       if (LIGHT_CONTROL_GPIO == GPIO_NUM_NC) {
           ESP_LOGI(TAG, "No GPIO fill light");
           led_ = nullptr;
       } else if (LIGHT_CONTROL_GPIO == (gpio_num_t)CAMERA_PIN_SIOC ||
                  LIGHT_CONTROL_GPIO == (gpio_num_t)CAMERA_PIN_SIOD) {
           ESP_LOGW(TAG, "Skip GPIO fill light on GPIO%d because it conflicts with camera SCCB pins",
                    LIGHT_CONTROL_GPIO);
           led_ = nullptr;
       } else {
           /* NPN 低边开关：高电平点亮，不反相。 */
           led_ = new GpioLed(LIGHT_CONTROL_GPIO, 0, LEDC_TIMER_3, LEDC_CHANNEL_3);
           led_->TurnOff();
       }
       led_state = false;
    }

   void ToggleFillLightFromKey() {
       if (power_ctrl_is_shutting_down()) {
           return;
       }
       deepsleep_note_activity();
       const bool was_on = IsFillLightOn();
       const bool on = !was_on;
       if (led_ != nullptr) {
           if (on) {
               led_->SetBrightness(40);
               led_->TurnOn();
           } else {
               led_->TurnOff();
           }
           led_state = on;
           ESP_LOGI(TAG, "LED key(FCA9555 P13): light %s -> %s (GPIO%d)",
                    was_on ? "ON" : "OFF", on ? "ON" : "OFF",
                    LIGHT_CONTROL_GPIO);
           return;
       }
       ESP_LOGW(TAG, "LED key: no fill-light driver available");
   }

   void ApplyLowBatteryBacklight(bool low) {
       auto* backlight = GetBacklight();
       if (backlight == nullptr) {
           return;
       }
       if (low) {
           backlight->SetBrightnessCeiling(5);
           backlight->SetBrightness(5, false);
       } else {
           backlight->SetBrightnessCeiling(100);
       }
   }

   void ShutdownForLowBattery() {
       power_manager_->SetEmptyBatteryLock();
#if ENABLE_PCA9557
       power_ctrl_mark_shutdown();
#endif
       ESP_LOGW(TAG, "low battery shutdown: display=%d raw=%d",
                power_manager_->GetBatteryLevel(),
                power_manager_->GetRawBatteryLevel());
       if (display_) {
           display_->SetStatus(Lang::Strings::BATTERY_NEED_CHARGE);
           display_->ShowNotification(Lang::Strings::BATTERY_NEED_CHARGE, 5000);
           display_->UpdateStatusBar(true);
       }
       ApplyLowBatteryBacklight(true);

       auto& app = Application::GetInstance();
       auto& audio = app.GetAudioService();
       audio.ResetDecoder();
       app.PlaySound(Lang::Sounds::OGG_LOW_BATTERY);
       vTaskDelay(pdMS_TO_TICKS(50));
       int waited_ms = 0;
       while (!audio.IsIdle() && waited_ms < 5000) {
           vTaskDelay(pdMS_TO_TICKS(20));
           waited_ms += 20;
       }
       vTaskDelay(pdMS_TO_TICKS(300));
       ShutdownDisplayAndBacklight();
       CutCameraPower();
#if ENABLE_PCA9557
       ReleaseBatteryLatch();
#if ENABLE_ML307_4G
       PowerOffMl307();
#endif
       power_ctrl_finish_shutdown();
#endif
   }

   void RequestLowBatteryShutdown() {
       if (low_battery_shutdown_.exchange(true)) {
           return;
       }
       xTaskCreate([](void* p) {
           auto* board = static_cast<LichuangDevBoard*>(p);
           board->ShutdownForLowBattery();
           vTaskDelete(nullptr);
       }, "bat_off", 4096, this, 8, nullptr);
   }

   void InitializePowerManager() {
       if (power_manager_ != nullptr) {
           return;
       }
#if ENABLE_PCA9557
       // 充电检测接在 PCA9557 IO0；使用轮询任务维护的输入缓存，避免每 5ms
       // 直接发起 I2C 事务，也不再占用 ESP32 GPIO9。
       power_manager_ = new PowerManager(GPIO_NUM_NC, []() {
           const uint16_t input = pca9557_get_input_cached();
           return (input & (1U << PCA9557_PIN_CHARGING)) == 0;
       });
       ESP_LOGI(TAG, "Charging detection: FCA9555 P10 CHRG low");
#else
       power_manager_ = new PowerManager(CHARGING_PIN);
#endif
       static PowerManager* standby_power_manager = nullptr;
       standby_power_manager = power_manager_;
       deepsleep_set_standby_hook([](bool entering) {
           if (entering) {
               standby_power_manager->PauseSampling();
           } else {
               standby_power_manager->ResumeSampling();
           }
       });
       power_manager_->OnLowBatteryStatusChanged([this](bool low) {
           ApplyLowBatteryBacklight(low);
       });
       power_manager_->OnCriticalBattery([this]() {
           RequestLowBatteryShutdown();
       });
       power_manager_->OnBatteryLevelChanged([this](uint32_t level) {
           Application::GetInstance().Schedule([this, level]() {
               if (display_ != nullptr) {
                   display_->UpdateStatusBar(true);
               }
               ESP_LOGI(TAG, "battery ui %lu%%", static_cast<unsigned long>(level));
           });
       });
       power_manager_->OnChargingStatusChanged([this](bool charging) {
           if (charging || power_manager_->IsChargeFull()) {
               power_manager_->ClearEmptyBatteryLock();
               ApplyLowBatteryBacklight(false);
           }
#if ENABLE_PCA9557
           if (pca9557_is_initialized() && !power_ctrl_is_shutting_down()) {
               pca9557_indicator_set(charging);
           }
#endif
       });
   }

   void CutCameraPower() {
#if ENABLE_CAMERA
       if (camera_ != nullptr) {
           camera_->Suspend();
       }
#endif
#if ENABLE_PCA9557
       if (pca9557_is_initialized()) {
           const esp_err_t err = pca9557_camera_power_set(false);
           ESP_LOGI(TAG, "Shutdown: camera P12 low: %s", esp_err_to_name(err));
       }
#endif
   }

   void CutLightsAndSound() {
       Application::GetInstance().GetAudioService().CutOutput();
       CutCameraPower();
       if (led_ != nullptr) {
           led_->TurnOff();
           led_state = false;
       }
#if ENABLE_PCA9557
       if (pca9557_is_initialized()) {
           pca9557_fill_light_set(false);
           pca9557_indicator_set(false);
       }
#endif
       if (auto* backlight = GetBacklight()) {
           backlight->ForceOff();
       }
       if (display_) {
           display_->SetPowerSaveMode(true);
       }
   }

   void ShutdownDisplayAndBacklight() {
       ESP_LOGI(TAG, "Shutdown display and backlight");
       if (display_) {
           display_->SetPowerSaveMode(true);
       }
       if (auto* backlight = GetBacklight()) {
           backlight->ForceOff();
       }
   }

   /** 长按关机：提示音结束后先松开 P15。电池经 POWERENB 锁在 VBAT1 上，
    * 这一位不先拉低，关机后整板还有电。4G 的关机键只有插着 USB、主板还活着时才按得动。 */
   void ShutdownForPowerOff() {
       auto& app = Application::GetInstance();
       auto& audio = app.GetAudioService();
       ESP_LOGI(TAG, "Shutdown: play goodbye, then release P15");
       audio.SealOutput();
       audio.ResetDecoder();
       app.PlaySound(Lang::Sounds::OGG_GOODBYE_OUR);
       vTaskDelay(pdMS_TO_TICKS(50));
       int waited_ms = 0;
       while (!audio.IsPlaybackIdle() && waited_ms < 5000) {
           vTaskDelay(pdMS_TO_TICKS(20));
           waited_ms += 20;
       }
       vTaskDelay(pdMS_TO_TICKS(150));
       CutLightsAndSound();
       ReleaseBatteryLatch();
#if ENABLE_ML307_4G
       PowerOffMl307();
#endif
   }

#if ENABLE_TF_CARD
   void AcquireTfCardSharedPins(bool suspend_camera = true) {
       // Pause AFE/wake-word feeding first: TF SPI + camera deinit are long
       // blocking jobs that otherwise starve AudioInputTask and flood
       // "Ringbuffer of AFE(FEED) is full".
       Application::GetInstance().GetAudioService().PauseInputFeeding();

#if ENABLE_CAMERA
       // Suspend camera BEFORE reassigning GPIO12/13 so SCCB/VSYNC finish cleanly.
       if (suspend_camera && camera_ && camera_->IsInitialized() && !tf_card_camera_suspended_) {
           ESP_LOGI(TAG, "Suspend camera before TF card SPI uses shared pins");
           tf_card_camera_suspended_ = camera_->Suspend();
           if (tf_card_camera_suspended_) {
               vTaskDelay(pdMS_TO_TICKS(50));
           }
       }
#endif
       if (!tf_card_i2c_paused_) {
#if ENABLE_PCA9557
           pca9557_set_i2c_paused(true);
#endif
           tf_card_i2c_paused_ = true;
           // Let in-flight PCA9557 reads exit before GPIO12/13 are reassigned to SPI.
           vTaskDelay(pdMS_TO_TICKS(150));
       }
   }

   /**
    * TF 卡 SPI 用完后，GPIO12/13 的 GPIO matrix 已被 SPI 抢走并在 spi_bus_free 后悬空。
    * I2C 总线句柄和挂在上面的设备（编解码器/PCA9557/触摸/相机 SCCB）仍然有效，
    * 只是物理引脚不再连到 I2C 外设，必须把信号重新接回，否则整条 I2C 失效。
    */
   void ReattachBoardI2cPins() {
       const gpio_num_t scl = AUDIO_CODEC_I2C_SCL_PIN;
       const gpio_num_t sda = AUDIO_CODEC_I2C_SDA_PIN;
       // 卸载后 SPI 驱动放开片选，卡不能再跟着 I2C 时钟输出。
       gpio_reset_pin(TF_CARD_SPI_CS_PIN);
       gpio_set_direction(TF_CARD_SPI_CS_PIN, GPIO_MODE_OUTPUT);
       gpio_set_level(TF_CARD_SPI_CS_PIN, 1);
       gpio_set_direction(scl, GPIO_MODE_INPUT_OUTPUT_OD);
       gpio_set_direction(sda, GPIO_MODE_INPUT_OUTPUT_OD);
       gpio_set_pull_mode(scl, GPIO_PULLUP_ONLY);
       gpio_set_pull_mode(sda, GPIO_PULLUP_ONLY);
       esp_rom_gpio_connect_out_signal(scl, I2CEXT1_SCL_OUT_IDX, false, false);
       esp_rom_gpio_connect_in_signal(scl, I2CEXT1_SCL_IN_IDX, false);
       esp_rom_gpio_connect_out_signal(sda, I2CEXT1_SDA_OUT_IDX, false, false);
       esp_rom_gpio_connect_in_signal(sda, I2CEXT1_SDA_IN_IDX, false);
       ESP_LOGI(TAG, "Re-attached GPIO%d/%d back to I2C port %d after TF card SPI",
                (int)scl, (int)sda, BOARD_I2C_PORT);
   }

   void ReleaseTfCardSharedPins(bool resume_camera = true) {
       // 1) Put GPIO12/13 back on the I2C matrix.
       ReattachBoardI2cPins();
       // 2) Unpause PCA9557 and reset the I2C bus *before* camera SCCB probe.
       if (tf_card_i2c_paused_) {
#if ENABLE_PCA9557
           pca9557_set_i2c_paused(false);
#endif
           tf_card_i2c_paused_ = false;
           vTaskDelay(pdMS_TO_TICKS(50));
       }
#if ENABLE_CAMERA
       if (resume_camera && tf_card_camera_suspended_) {
           ESP_LOGI(TAG, "Resume camera after TF card SPI releases shared pins");
           if (!camera_->Resume()) {
               ESP_LOGE(TAG, "Failed to resume camera after TF card operation");
           }
           tf_card_camera_suspended_ = false;
       }
#else
       (void)resume_camera;
#endif
       Application::GetInstance().GetAudioService().ResumeInputFeeding();
   }

   /** Wait until TTS playback finishes so TF SPI does not steal codec I2C mid-speech. */
   bool WaitUntilSafeForTfSpi(uint32_t generation, int timeout_ms) {
       auto& app = Application::GetInstance();
       auto& audio = app.GetAudioService();
       const int64_t deadline = esp_timer_get_time() + static_cast<int64_t>(timeout_ms) * 1000;
       while (esp_timer_get_time() < deadline) {
           if (generation == cancelled_photo_generation_.load()) {
               return false;
           }
           const DeviceState state = app.GetDeviceState();
           if (state == kDeviceStateSpeaking || !audio.IsPlaybackIdle()) {
               vTaskDelay(pdMS_TO_TICKS(150));
               continue;
           }
           // Brief settle so the last I2S DMA frames finish before pin muxing.
           vTaskDelay(pdMS_TO_TICKS(120));
           if (generation == cancelled_photo_generation_.load()) {
               return false;
           }
           if (app.GetDeviceState() != kDeviceStateSpeaking && audio.IsPlaybackIdle()) {
               return true;
           }
       }
       return false;
   }

   void LockPhotoBus() override { photo_bus_mutex_.lock(); }
   bool TryLockPhotoBus() override { return photo_bus_mutex_.try_lock(); }
   void UnlockPhotoBus() override { photo_bus_mutex_.unlock(); }

   void EnsurePhotoSaveWorker() {
       if (photo_save_worker_started_) {
           return;
       }
       photo_save_sem_ = xSemaphoreCreateBinary();
       if (photo_save_sem_ == nullptr) {
           ESP_LOGE(TAG, "Failed to create TF photo save semaphore");
           return;
       }
       if (xTaskCreate(PhotoSaveTaskEntry, "tf_photo_save", 6144, this, 1, nullptr) != pdPASS) {
           vSemaphoreDelete(photo_save_sem_);
           photo_save_sem_ = nullptr;
           ESP_LOGE(TAG, "Failed to create TF photo save worker");
           return;
       }
       photo_save_worker_started_ = true;
       ESP_LOGI(TAG, "TF photo save worker started");
   }

   /**
    * tf_card_available_ is a cache that lets normal photos skip the expensive
    * mount. If the card is pulled after a successful photo, the TF worker is
    * the first to notice (its mount fails). Clear the cache so the next photo
    * re-probes instead of queueing every JPEG to a card that is no longer
    * there; disk-full/write-protected failures keep the cache because the card
    * itself is still present.
    */
   void InvalidateTfCardCache(const char* reason) {
       tf_card_available_.store(0);
       // Card state changed under us: let the very next photo probe once
       // immediately. ProbeTfCard restores the normal 60 s retry window if the
       // card is still absent.
       tf_probe_retry_us_.store(esp_timer_get_time());
       ESP_LOGW(TAG, "TF card cache cleared (%s), next photo will re-probe", reason);
   }

   bool ProbeTfCard() override {
       if (tf_card_available_.load() == 1) {
           return true;
       }
       const int64_t now = esp_timer_get_time();
       if (tf_card_available_.load() == 0 && now < tf_probe_retry_us_.load()) {
           return false;
       }
        LockPhotoBus();
        // The camera stays initialized across photos in a session. Suspend it
        // before TF takes over GPIO12/13 (camera SCCB/I2C), then resume after.
        AcquireTfCardSharedPins(true);
        const esp_err_t err = tf_card_.Mount();
        if (err == ESP_OK) {
            tf_card_.Unmount();
        }
        ReleaseTfCardSharedPins(true);
        UnlockPhotoBus();
       if (err == ESP_OK) {
           tf_card_available_.store(1);
           ESP_LOGI(TAG, "TF card probe OK");
           return true;
       }
       tf_card_available_.store(0);
       // Boot probes once; when no card is present, keep the result cached for
       // a long time so photos never pay camera suspend/resume + mount latency.
       tf_probe_retry_us_.store(now + 30LL * 60 * 1000 * 1000);
       ESP_LOGW(TAG, "TF card probe failed (%s), cloud upload continues", esp_err_to_name(err));
       return false;
   }

   bool EnqueuePhotoTfSave(std::shared_ptr<std::vector<uint8_t>> jpeg,
                           uint32_t generation) override {
       if (!jpeg || jpeg->empty()) {
           return false;
       }
       EnsurePhotoSaveWorker();
       if (photo_save_sem_ == nullptr) {
           return false;
       }
       {
           std::lock_guard<std::mutex> lock(pending_photo_mutex_);
           if (pending_photo_queue_.size() >= 4) {
               ESP_LOGW(TAG, "TF photo queue full, drop generation=%u", (unsigned)generation);
               return false;
           }
           pending_photo_queue_.push_back(PendingTfPhoto{
               std::move(jpeg), BuildTfPhotoPath(), generation});
       }
       xSemaphoreGive(photo_save_sem_);
       ESP_LOGI(TAG, "Queued TF photo generation=%u", (unsigned)generation);
       return true;
   }

   void CancelPhotoTfSave(uint32_t generation) override {
       cancelled_photo_generation_.store(generation);
       std::lock_guard<std::mutex> lock(pending_photo_mutex_);
       for (auto it = pending_photo_queue_.begin(); it != pending_photo_queue_.end();) {
           if (it->generation == generation) {
               it = pending_photo_queue_.erase(it);
           } else {
               ++it;
           }
       }
       ESP_LOGI(TAG, "Cancelled queued TF saves generation=%u", (unsigned)generation);
   }

   void FlushPhotoToTf(PendingTfPhoto photo) {
       if (photo.generation == cancelled_photo_generation_.load()) {
           ESP_LOGI(TAG, "Skip cancelled TF save generation=%u", (unsigned)photo.generation);
           return;
       }
       ESP_LOGI(TAG, "TF save start: %s (%u bytes), wait for quiet audio",
                photo.path.c_str(), static_cast<unsigned>(photo.jpeg->size()));
       if (!WaitUntilSafeForTfSpi(photo.generation, 60000)) {
           if (photo.generation == cancelled_photo_generation_.load()) {
               ESP_LOGI(TAG, "TF save cancelled while waiting generation=%u",
                        (unsigned)photo.generation);
               return;
           }
           ESP_LOGW(TAG, "TF save: audio still busy after 60s, saving anyway");
       }
       if (photo.generation == cancelled_photo_generation_.load()) {
           return;
       }

        LockPhotoBus();
        // Same as probe: camera may still be initialized from the capture.
        // Suspend before TF SPI takes GPIO12/13, resume after the write.
        AcquireTfCardSharedPins(true);
        int write_errno = 0;
        const esp_err_t write_err = tf_card_.WriteFile(
            photo.path, photo.jpeg->data(), photo.jpeg->size(), false, &write_errno);
        // WriteFile mounts first. If Mount() failed, IsMounted() is still false
        // here, which is the reliable signal that the medium disappeared.
        const bool mount_ok = tf_card_.IsMounted();
        tf_card_.Unmount();
        ReleaseTfCardSharedPins(true);
        UnlockPhotoBus();

       if (write_err != ESP_OK) {
           const bool medium_gone = !mount_ok || write_errno == EIO ||
                                    write_errno == ENODEV || write_errno == ETIMEDOUT;
           const bool write_rejected = write_errno == ENOSPC || write_errno == EACCES;
           if (medium_gone) {
               ESP_LOGW(TAG, "TF save failed (%s, errno=%d): %s; card unavailable",
                        esp_err_to_name(write_err), write_errno, photo.path.c_str());
               // Do not keep returning "has card" for a card that was pulled
               // mid-session: next photo must re-probe and fall back to cloud.
               InvalidateTfCardCache("card unavailable during save");
           } else if (write_rejected) {
               // Disk full / write-protected: the card is still present, so
               // keep the cache. Reported separately from card removal.
               ESP_LOGW(TAG, "TF card full or write-protected (errno=%d): %s",
                        write_errno, photo.path.c_str());
           } else {
               ESP_LOGW(TAG, "TF save failed (%s, errno=%d): %s",
                        esp_err_to_name(write_err), write_errno, photo.path.c_str());
           }
       } else {
           ESP_LOGI(TAG, "TF save OK: %s/%s (%u bytes)",
                    TF_CARD_MOUNT_POINT, photo.path.c_str(),
                    static_cast<unsigned>(photo.jpeg->size()));
       }
       Application::GetInstance().NotifyPhotoTfDone(photo.generation, write_err == ESP_OK);
   }

   static void PhotoSaveTaskEntry(void* arg) {
       auto* self = static_cast<LichuangDevBoard*>(arg);
       for (;;) {
           xSemaphoreTake(self->photo_save_sem_, portMAX_DELAY);
           while (true) {
               PendingTfPhoto photo;
               {
                   std::lock_guard<std::mutex> lock(self->pending_photo_mutex_);
                   if (self->pending_photo_queue_.empty()) {
                       break;
                   }
                   photo = std::move(self->pending_photo_queue_.front());
                   self->pending_photo_queue_.pop_front();
               }
               self->FlushPhotoToTf(std::move(photo));
           }
       }
   }
#endif

#if ENABLE_ML307_4G
    bool IsWifiConfigPendingOrActive() const {
        if (wifi_config_mode_) {
            return true;
        }
        return Application::GetInstance().GetDeviceState() == kDeviceStateWifiConfiguring;
    }

    bool ShouldDeferMl307ForWifiConfig() const {
        if (force_4g_.load()) {
            return false;
        }
        if (IsWifiConfigPendingOrActive()) {
            return true;
        }
        return SsidManager::GetInstance().GetSsidList().empty();
    }

    void ReleaseMl307Modem() {
        std::lock_guard<std::mutex> lock(ml307_init_mutex_);
        prefer_network_.SetModem(nullptr);
        ml307_modem_.reset();
    }

    /** AT+MREBOOT=0 is the ML307 software reset. Module may reboot before OK. */
    bool SendMl307SoftReboot(AtUart* uart) {
        if (!uart || !uart->IsInitialized()) {
            return false;
        }
        if (!uart->SendCommand("AT", 400) && !uart->SendCommand("AT", 400)) {
            return false;
        }
        uart->SendCommand("AT+MLPMCFG=\"sleepmode\",0,0", 800);
        uart->SendCommand("AT+IPR=115200", 1500);
        uart->ApplyHostBaudRate(115200);
        uart->SendCommand("AT+MREBOOT=0", 0);
        /* 让复位命令离开 TX FIFO，这段时间不能拆串口。 */
        vTaskDelay(pdMS_TO_TICKS(100));
        ESP_LOGI(TAG, "ML307R AT+MREBOOT sent at %d", uart->GetBaudRate());
        return true;
    }

    void BlindSendMl307SoftReboot(AtUart* uart) {
        if (!uart || !uart->IsInitialized()) {
            return;
        }
        static const int kBauds[] = {115200, 921600};
        ESP_LOGW(TAG, "ML307R silent, send AT+MREBOOT at all fixed bauds");
        for (int baud : kBauds) {
            uart->ApplyHostBaudRate(baud);
            uart->SendCommand("AT", 0);
            vTaskDelay(pdMS_TO_TICKS(30));
            uart->SendCommand("AT+MLPMCFG=\"sleepmode\",0,0", 0);
            vTaskDelay(pdMS_TO_TICKS(30));
            uart->SendCommand("AT+MREBOOT=0", 0);
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }

    /** 软复位后先静默，再拆串口。马上拆掉会把 AT+MREBOOT 掐断。 */
    void WaitAfterMl307SoftReboot() {
        ESP_LOGI(TAG, "ML307R quiet %d ms after software reboot, then reinit",
                 ML307_REBOOT_WAIT_MS);
        vTaskDelay(pdMS_TO_TICKS(ML307_REBOOT_WAIT_MS));
    }

    /** Software reboot: AT+MREBOOT. RESET_N is not wired on this board. */
    void PowerCycleMl307() {
        if (ml307_recovering_.exchange(true)) {
            return;
        }
        ESP_LOGW(TAG, "ML307R recover: software reboot (AT+MREBOOT)");
        if (Application::GetInstance().HasProtocol()) {
            Application::GetInstance().ReleaseProtocolTransport();
        }

        bool sent = false;
        std::shared_ptr<AtUart> live;
        {
            std::lock_guard<std::mutex> lock(ml307_init_mutex_);
            if (ml307_modem_) {
                live = ml307_modem_->GetAtUart();
            }
        }
        if (live && SendMl307SoftReboot(live.get())) {
            sent = true;
            WaitAfterMl307SoftReboot();
        }

        if (!sent) {
            // Modem missing/unresponsive: use the shared UART for a blind reboot.
            auto uart = AtUart::GetShared(ML307_TX_PIN, ML307_RX_PIN, ML307_DTR_PIN);
            if (uart && uart->IsInitialized()) {
                if (!SendMl307SoftReboot(uart.get())) {
                    BlindSendMl307SoftReboot(uart.get());
                }
            }
            WaitAfterMl307SoftReboot();
        }

        // Keep the existing modem/AtUart alive across AT+MREBOOT. Reinstalling
        // the UART here is what used to leave an orphan driver, a new AtUart
        // with a null event group, and the xEventGroupClearBits panic.
        {
            std::lock_guard<std::mutex> lock(ml307_init_mutex_);
            if (ml307_modem_) {
                ml307_modem_->ResetNetworkState();
            }
        }

        ml307_recovering_.store(false);
    }

    void StartMl307InitTask(bool skip_boot_delay = false) {
        if (ml307_release_requested_.load() || ml307_modem_ ||
            ml307_init_task_running_.exchange(true)) {
            return;
        }
        ml307_init_skip_boot_delay_ = skip_boot_delay;
        ml307_init_failed_.store(false);
        BaseType_t created = xTaskCreate([](void* arg) {
            auto* board = static_cast<LichuangDevBoard*>(arg);
            const bool skip_boot_delay = board->ml307_init_skip_boot_delay_;
            if (!board->ml307_release_requested_.load() &&
                (board->force_4g_.load() || !board->IsWifiConfigPendingOrActive())) {
                board->InitializeMl307(skip_boot_delay);
            }
            board->ml307_init_task_running_.store(false);
            vTaskDelete(nullptr);
        }, "ml307_init", 6144, this, 8, nullptr);
        if (created != pdPASS) {
            ml307_init_failed_.store(true);
            ml307_init_task_running_.store(false);
            ESP_LOGE(TAG, "Failed to create ML307R init task");
        }
    }

    void InitializeMl307(bool after_soft_reboot = false) {
        {
            std::lock_guard<std::mutex> lock(ml307_init_mutex_);
            if (ml307_modem_) {
                return;
            }
            if (ml307_release_requested_.load() ||
                (!force_4g_.load() && IsWifiConfigPendingOrActive())) {
                ESP_LOGI(TAG, "Skip ML307R: WiFi config mode owns the boot path");
                return;
            }
        }
        ESP_LOGI(TAG, "ML307C init start: tx=GPIO%d rx=GPIO%d baud=%d",
                 static_cast<int>(ML307_TX_PIN), static_cast<int>(ML307_RX_PIN),
                 ML307_BAUD);
        if (!after_soft_reboot) {
            PulseMl307For4g();
            // 不再盲等 8 秒：用 115200 轮询 AT，模组一就绪就继续。
            const TickType_t wait_start = xTaskGetTickCount();
            bool at_ready = false;
            {
                auto probe = AtUart::GetShared(ML307_TX_PIN, ML307_RX_PIN, ML307_DTR_PIN);
                if (probe->IsInitialized()) {
                    while ((xTaskGetTickCount() - wait_start) <
                           pdMS_TO_TICKS(ML307_BOOT_DELAY_MS)) {
                        if (probe->SendCommand("AT", 300)) {
                            at_ready = true;
                            break;
                        }
                        vTaskDelay(pdMS_TO_TICKS(200));
                    }
                }
            }
            // 给 UART 驱动释放留一点时间，后面的 Detect 会重新初始化。
            vTaskDelay(pdMS_TO_TICKS(50));
            ESP_LOGI(TAG, "ML307 AT %s after %d ms",
                     at_ready ? "ready" : "not ready",
                     static_cast<int>((xTaskGetTickCount() - wait_start) * portTICK_PERIOD_MS));
        }
        {
            std::lock_guard<std::mutex> lock(ml307_init_mutex_);
            if (ml307_modem_) {
                return;
            }
            if (ml307_release_requested_.load() ||
                (!force_4g_.load() && IsWifiConfigPendingOrActive())) {
                ESP_LOGI(TAG, "Skip ML307R after wait: entered WiFi config during delay");
                return;
            }
        }
#if ENABLE_PCA9557
        pca9557_set_poll_quiet(true);
#endif
        auto detected = AtModem::Detect(
            ML307_TX_PIN, ML307_RX_PIN, ML307_DTR_PIN, ML307_BAUD);
#if ENABLE_PCA9557
        pca9557_set_poll_quiet(false);
#endif
        if (!detected) {
            ml307_init_failed_.store(true);
            ESP_LOGW(TAG, "ML307R initialization failed on UART0");
            return;
        }

        std::lock_guard<std::mutex> lock(ml307_init_mutex_);
        if (ml307_modem_) {
            return;
        }
        if (ml307_release_requested_.load() ||
            (!force_4g_.load() && IsWifiConfigPendingOrActive())) {
            ESP_LOGI(TAG, "ML307R detected during WiFi config, drop UART to free SRAM");
            return;
        }
        ml307_modem_ = std::move(detected);
        ml307_rev_ = ml307_modem_->GetModuleRevision();
        ml307_imei_ = ml307_modem_->GetImei();
        ml307_iccid_ = ml307_modem_->GetIccid();
        ml307_csq_ = ml307_modem_->GetCsq();
        ESP_LOGI(TAG, "ML307R detected: rev=%s imei=%s iccid=%s csq=%d",
                 ml307_rev_.c_str(), ml307_imei_.c_str(), ml307_iccid_.c_str(), ml307_csq_);

        prefer_network_.SetModem(ml307_modem_.get());
        ESP_LOGI(TAG, "ML307R detected, PDP will be activated after WiFi like V0");
    }

    void DestroyMl307ForProvisioning() {
        ml307_release_requested_.store(true);
        auto& app = Application::GetInstance();
        if (app.HasProtocol()) {
            app.ReleaseProtocolTransport();
        }
        ESP_LOGW(TAG, "Release 4G SRAM for provisioning: free=%u largest=%u",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
        for (int i = 0; i < 320 &&
             (ml307_init_task_running_.load() || ml307_reg_task_running_.load() ||
              ml307_lbs_task_running_.load()); ++i) {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        {
            std::lock_guard<std::mutex> lock(ml307_init_mutex_);
            if (ml307_modem_) {
                prefer_network_.SetModem(nullptr);
                ml307_modem_.reset();
                ESP_LOGI(TAG, "ML307R UART/tasks released for provisioning");
            }
        }
        ESP_LOGW(TAG, "After 4G release: free=%u largest=%u",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    }
#else
#if ENABLE_BOARD_PRINTER
    /** UART0 打印机：921600 8N1, HW flow control CTS=GPIO2（打印机忙 → 暂停 TX）。 */
    void InitializeBoardUart0() {
        uart_config_t config = {};
        config.baud_rate = BOARD_UART0_BAUD;
        config.data_bits = UART_DATA_8_BITS;
        config.parity = UART_PARITY_DISABLE;
        config.stop_bits = UART_STOP_BITS_1;
        config.flow_ctrl = UART_HW_FLOWCTRL_CTS;
        config.rx_flow_ctrl_thresh = BOARD_UART0_RX_FLOW_THRESH;
        config.source_clk = UART_SCLK_DEFAULT;

        gpio_reset_pin(BOARD_UART0_TX_PIN);
        gpio_reset_pin(BOARD_UART0_RX_PIN);
        gpio_reset_pin(BOARD_UART0_CTS_PIN);

        const bool driver_exists = uart_is_driver_installed(BOARD_UART0_NUM);
        ESP_ERROR_CHECK(uart_param_config(BOARD_UART0_NUM, &config));
        ESP_ERROR_CHECK(uart_set_pin(BOARD_UART0_NUM,
                                     BOARD_UART0_TX_PIN,
                                     BOARD_UART0_RX_PIN,
                                     BOARD_UART0_RTS_PIN,
                                     BOARD_UART0_CTS_PIN));
        if (!driver_exists) {
            ESP_ERROR_CHECK(uart_driver_install(BOARD_UART0_NUM,
                                                BOARD_UART0_RX_BUF_SIZE,
                                                BOARD_UART0_TX_BUF_SIZE,
                                                0, nullptr, 0));
        }

        gpio_set_pull_mode(BOARD_UART0_RX_PIN, GPIO_PULLUP_ONLY);
        // CTS low = clear to send. Pull-down so floating pin does not freeze TX.
        gpio_set_pull_mode(BOARD_UART0_CTS_PIN, GPIO_PULLDOWN_ONLY);
        uart_flush_input(BOARD_UART0_NUM);
        uart0_ready_ = true;
        ESP_LOGI(TAG, "UART0 printer ready: baud=%d 8N1 hw_flow=CTS tx=GPIO%d rx=GPIO%d cts=GPIO%d cts_level=%d",
                 BOARD_UART0_BAUD,
                 static_cast<int>(BOARD_UART0_TX_PIN),
                 static_cast<int>(BOARD_UART0_RX_PIN),
                 static_cast<int>(BOARD_UART0_CTS_PIN),
                 gpio_get_level(BOARD_UART0_CTS_PIN));

        StartUart0RxLogTask();
#if ENABLE_PRINTER_HTTP_SERVER
        StartPrinterHttpServer();
#endif
    }
#endif /* ENABLE_BOARD_PRINTER */

#if ENABLE_PRINTER_HTTP_SERVER
    void StartPrinterHttpServer() {
        printer_http_.SetUartReady(uart0_ready_);
        esp_err_t err = printer_http_.Start(
            PRINTER_HTTP_PORT, PRINTER_HTTP_TOKEN, PRINTER_HTTP_MAX_BODY,
            [this](const uint8_t* data, size_t length) -> PrinterHttpJobResult {
                PrinterHttpJobResult result;
                result.bytes = length;
                if (data == nullptr || length == 0) {
                    result.error = "empty";
                    return result;
                }
                esp_err_t send_err = ESP_OK;
                if (length >= 4 && data[0] == 0x10 && data[1] == 0x22 && data[2] == 0x81) {
                    result.source = "http_job_framed";
                    send_err = WritePrinterJobFramed(data, length);
                } else {
                    result.source = "http_stream";
                    send_err = WritePrinterStream(data, length);
                }
                result.success = (send_err == ESP_OK);
                if (!result.success) {
                    result.error = esp_err_to_name(send_err);
                }
                return result;
            });
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Printer HTTP server start failed: %s", esp_err_to_name(err));
        }
    }
#endif

#if ENABLE_PRINTER_HTTP_CLIENT
    static uint8_t* AllocPrinterJobBuffer(size_t size) {
        uint8_t* p = static_cast<uint8_t*>(
            heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (p == nullptr) {
            p = static_cast<uint8_t*>(
                heap_caps_malloc(size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        }
        return p;
    }

    static uint8_t* ReallocPrinterJobBuffer(uint8_t* p, size_t size) {
        uint8_t* n = static_cast<uint8_t*>(
            heap_caps_realloc(p, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (n == nullptr) {
            n = static_cast<uint8_t*>(
                heap_caps_realloc(p, size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        }
        return n;
    }

    static void FreePrinterBin(PrinterBinBuffer* buf, unsigned get_ms = 0, unsigned uart_ms = 0) {
        if (buf == nullptr || buf->body == nullptr) {
            return;
        }
        const size_t freed = buf->length;
        heap_caps_free(buf->body);
        buf->body = nullptr;
        buf->length = 0;
        buf->content_length = 0;
        buf->url.clear();
        buf->job_id.clear();
        buf->source.clear();
        ESP_LOGI(TAG,
                 "[%ums] Printer job buffer deleted: freed=%u free_psram=%u "
                 "(get=%ums uart=%ums)",
                 static_cast<unsigned>(esp_timer_get_time() / 1000),
                 static_cast<unsigned>(freed),
                 static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)),
                 get_ms, uart_ms);
    }

    /** 拉取完成后在 log 中打印 bin 文件关键信息（大小、头尾、帧格式、包数量）。 */
    static void LogPrinterPulledBinInfo(const uint8_t* body, size_t total, size_t content_length) {
        if (body == nullptr || total == 0) {
            ESP_LOGW(TAG, "Printer bin info: empty");
            return;
        }

        char head_hex[3 * 32 + 1] = {};
        char tail_hex[3 * 16 + 1] = {};
        const size_t head_n = total < 32 ? total : 32;
        const size_t tail_n = total < 16 ? total : 16;
        size_t pos = 0;
        for (size_t i = 0; i < head_n && pos + 3 < sizeof(head_hex); ++i) {
            pos += static_cast<size_t>(
                snprintf(head_hex + pos, sizeof(head_hex) - pos, "%02X ", body[i]));
        }
        pos = 0;
        for (size_t i = 0; i < tail_n && pos + 3 < sizeof(tail_hex); ++i) {
            pos += static_cast<size_t>(snprintf(tail_hex + pos, sizeof(tail_hex) - pos, "%02X ",
                                                body[total - tail_n + i]));
        }

        const size_t frame_off = a4_proto_framed_offset(body, total);
        const bool framed = a4_proto_is_framed_job(body, total);
        const bool has_end = a4_proto_job_has_end_frame(body, total);
        size_t packet_count = 0;
        size_t offset = 0;
        while (offset < total) {
            const size_t pkt = a4_proto_packet_length(body + offset, total - offset);
            if (pkt == 0) {
                break;
            }
            ++packet_count;
            offset += pkt;
        }

        ESP_LOGI(TAG, "========== Printer bin pulled ==========");
        ESP_LOGI(TAG, "  size=%u content_length=%u free_psram=%u",
                 static_cast<unsigned>(total),
                 static_cast<unsigned>(content_length),
                 static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)));
        ESP_LOGI(TAG, "  framed=%d frame_off=%d has_end_frame=%d parsed_packets=%u parse_ok=%d",
                 framed ? 1 : 0,
                 frame_off == (size_t)-1 ? -1 : static_cast<int>(frame_off),
                 has_end ? 1 : 0,
                 static_cast<unsigned>(packet_count),
                 (offset == total) ? 1 : 0);
        ESP_LOGI(TAG, "  head32: %s", head_hex);
        ESP_LOGI(TAG, "  tail16: %s", tail_hex);
        ESP_LOGI(TAG, "========================================");
    }

    /** GET 打印流到 PSRAM；成功时 out 持有 body（调用方负责 FreePrinterBin）。 */
    esp_err_t HttpGetPrinterBin(const std::string& url, PrinterBinBuffer* out, unsigned* out_get_ms) {
        if (out == nullptr || url.empty()) {
            return ESP_ERR_INVALID_ARG;
        }
        out->body = nullptr;
        out->length = 0;
        out->content_length = 0;
        out->url = url;
        out->source.clear();

        ESP_LOGI(TAG, "[%ums] Printer HTTP client GET (PSRAM): %s",
                 static_cast<unsigned>(esp_timer_get_time() / 1000), url.c_str());
        auto network = GetNetwork();
        if (network == nullptr) {
            return ESP_ERR_INVALID_STATE;
        }
        auto http = network->CreateHttp(1);
        http->SetHeader("Device-Id", SystemInfo::GetMacAddress().c_str());
        http->SetHeader("Client-Id", GetUuid().c_str());
        http->SetHeader("access_token", PRINTER_HTTP_TOKEN);
        http->SetHeader("Accept", "application/octet-stream");

        const int64_t t_get0 = esp_timer_get_time();
        if (!http->Open("GET", url)) {
            ESP_LOGE(TAG, "[%ums] Printer HTTP open failed: %s",
                     static_cast<unsigned>(esp_timer_get_time() / 1000), url.c_str());
            return ESP_FAIL;
        }

        const int status = http->GetStatusCode();
        if (status != 200) {
            ESP_LOGE(TAG, "[%ums] Printer HTTP status=%d url=%s",
                     static_cast<unsigned>(esp_timer_get_time() / 1000), status, url.c_str());
            http->Close();
            return ESP_FAIL;
        }

        const size_t content_length = http->GetBodyLength();
        out->content_length = content_length;
        ESP_LOGI(TAG, "[%ums] Printer HTTP response: status=200 content_length=%u",
                 static_cast<unsigned>(esp_timer_get_time() / 1000),
                 static_cast<unsigned>(content_length));
        if (content_length > PRINTER_HTTP_MAX_JOB) {
            ESP_LOGE(TAG, "Printer HTTP Content-Length %u exceeds max job %u",
                     static_cast<unsigned>(content_length),
                     static_cast<unsigned>(PRINTER_HTTP_MAX_JOB));
            http->Close();
            return ESP_ERR_NO_MEM;
        }

        size_t capacity = content_length > 0 ? content_length : (64 * 1024);
        if (capacity > PRINTER_HTTP_MAX_JOB) {
            capacity = PRINTER_HTTP_MAX_JOB;
        }
        uint8_t* body = AllocPrinterJobBuffer(capacity);
        if (body == nullptr) {
            ESP_LOGE(TAG, "Printer PSRAM alloc failed: %u bytes (free_psram=%u)",
                     static_cast<unsigned>(capacity),
                     static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)));
            http->Close();
            return ESP_ERR_NO_MEM;
        }

        size_t total = 0;
        while (true) {
            if (total >= capacity) {
                if (capacity >= PRINTER_HTTP_MAX_JOB) {
                    ESP_LOGE(TAG, "Printer HTTP job exceeds max %u",
                             static_cast<unsigned>(PRINTER_HTTP_MAX_JOB));
                    heap_caps_free(body);
                    http->Close();
                    return ESP_ERR_NO_MEM;
                }
                size_t new_cap = capacity * 2;
                if (new_cap > PRINTER_HTTP_MAX_JOB) {
                    new_cap = PRINTER_HTTP_MAX_JOB;
                }
                uint8_t* grown = ReallocPrinterJobBuffer(body, new_cap);
                if (grown == nullptr) {
                    ESP_LOGE(TAG, "Printer PSRAM realloc failed: %u -> %u",
                             static_cast<unsigned>(capacity), static_cast<unsigned>(new_cap));
                    heap_caps_free(body);
                    http->Close();
                    return ESP_ERR_NO_MEM;
                }
                body = grown;
                capacity = new_cap;
            }

            const int n = http->Read(reinterpret_cast<char*>(body + total), capacity - total);
            if (n < 0) {
                ESP_LOGE(TAG, "Printer HTTP read failed");
                heap_caps_free(body);
                http->Close();
                return ESP_FAIL;
            }
            if (n == 0) {
                break;
            }
            total += static_cast<size_t>(n);
        }
        http->Close();
        const unsigned get_ms = static_cast<unsigned>((esp_timer_get_time() - t_get0) / 1000);
        if (out_get_ms) {
            *out_get_ms = get_ms;
        }

        if (total == 0) {
            ESP_LOGE(TAG, "[%ums] Printer HTTP empty body (get=%ums)",
                     static_cast<unsigned>(esp_timer_get_time() / 1000), get_ms);
            heap_caps_free(body);
            return ESP_ERR_INVALID_RESPONSE;
        }

        ESP_LOGI(TAG, "[%ums] Printer GET done: bytes=%u get=%ums",
                 static_cast<unsigned>(esp_timer_get_time() / 1000),
                 static_cast<unsigned>(total), get_ms);
        LogPrinterPulledBinInfo(body, total, content_length);

        const bool framed = a4_proto_is_framed_job(body, total);
        out->body = body;
        out->length = total;
        out->source = framed ? "http_client_psram_framed" : "http_client_psram_stream";
        return ESP_OK;
    }

    /**
     * 条件预取：Open 后先看 Content-Length；不够缓存则关闭不读 body；够则读入 out。
     * 返回 ESP_ERR_NO_MEM 表示刻意跳过（CL 未知/超限），ESP_OK 表示预取成功。
     */
    esp_err_t HttpGetPrinterBinIfFits(const std::string& url, PrinterBinBuffer* out,
                                      unsigned* out_get_ms) {
        if (out == nullptr || url.empty()) {
            return ESP_ERR_INVALID_ARG;
        }
        out->body = nullptr;
        out->length = 0;
        out->content_length = 0;
        out->url = url;
        out->source.clear();

        const size_t free_psram = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
        const size_t reserve = static_cast<size_t>(PRINTER_PREFETCH_PSRAM_RESERVE);
        ESP_LOGI(TAG, "[%ums] Printer prefetch try: url=%s free_psram=%u reserve=%u",
                 static_cast<unsigned>(esp_timer_get_time() / 1000), url.c_str(),
                 static_cast<unsigned>(free_psram), static_cast<unsigned>(reserve));

        auto network = GetNetwork();
        if (network == nullptr) {
            return ESP_ERR_INVALID_STATE;
        }
        auto http = network->CreateHttp(1);
        http->SetHeader("Device-Id", SystemInfo::GetMacAddress().c_str());
        http->SetHeader("Client-Id", GetUuid().c_str());
        http->SetHeader("access_token", PRINTER_HTTP_TOKEN);
        http->SetHeader("Accept", "application/octet-stream");

        const int64_t t_get0 = esp_timer_get_time();
        if (!http->Open("GET", url)) {
            ESP_LOGE(TAG, "Printer prefetch open failed: %s", url.c_str());
            return ESP_FAIL;
        }
        const int status = http->GetStatusCode();
        if (status != 200) {
            ESP_LOGE(TAG, "Printer prefetch status=%d url=%s", status, url.c_str());
            http->Close();
            return ESP_FAIL;
        }

        const size_t content_length = http->GetBodyLength();
        out->content_length = content_length;
        ESP_LOGI(TAG, "Printer prefetch CL=%u", static_cast<unsigned>(content_length));
        if (content_length == 0) {
            ESP_LOGI(TAG, "Printer prefetch skip (no_cl)");
            http->Close();
            return ESP_ERR_NO_MEM;
        }
        if (content_length > PRINTER_HTTP_MAX_JOB) {
            ESP_LOGI(TAG, "Printer prefetch skip (cl_over_max)");
            http->Close();
            return ESP_ERR_NO_MEM;
        }
        if (content_length + reserve > free_psram) {
            ESP_LOGI(TAG, "Printer prefetch skip (oom): need=%u+reserve free=%u",
                     static_cast<unsigned>(content_length), static_cast<unsigned>(free_psram));
            http->Close();
            return ESP_ERR_NO_MEM;
        }

        uint8_t* body = AllocPrinterJobBuffer(content_length);
        if (body == nullptr) {
            ESP_LOGI(TAG, "Printer prefetch skip (alloc_fail)");
            http->Close();
            return ESP_ERR_NO_MEM;
        }

        size_t total = 0;
        while (total < content_length) {
            const int n = http->Read(reinterpret_cast<char*>(body + total), content_length - total);
            if (n < 0) {
                ESP_LOGE(TAG, "Printer prefetch read failed");
                heap_caps_free(body);
                http->Close();
                return ESP_FAIL;
            }
            if (n == 0) {
                break;
            }
            total += static_cast<size_t>(n);
        }
        http->Close();
        const unsigned get_ms = static_cast<unsigned>((esp_timer_get_time() - t_get0) / 1000);
        if (out_get_ms) {
            *out_get_ms = get_ms;
        }
        if (total == 0) {
            heap_caps_free(body);
            return ESP_ERR_INVALID_RESPONSE;
        }

        LogPrinterPulledBinInfo(body, total, content_length);
        const bool framed = a4_proto_is_framed_job(body, total);
        out->body = body;
        out->length = total;
        out->source = framed ? "http_client_psram_framed" : "http_client_psram_stream";
        ESP_LOGI(TAG, "[%ums] Printer prefetch ok: bytes=%u get=%ums",
                 static_cast<unsigned>(esp_timer_get_time() / 1000),
                 static_cast<unsigned>(total), get_ms);
        return ESP_OK;
    }

    esp_err_t PrintPrinterBin(const PrinterBinBuffer& buf, unsigned* out_uart_ms) {
        if (!uart0_ready_) {
            return ESP_ERR_INVALID_STATE;
        }
        if (buf.body == nullptr || buf.length == 0) {
            return ESP_ERR_INVALID_ARG;
        }
        const size_t frame_off = a4_proto_framed_offset(buf.body, buf.length);
        const bool framed = a4_proto_is_framed_job(buf.body, buf.length);
        const char* source = framed ? "http_client_psram_framed" : "http_client_psram_stream";
        ESP_LOGI(TAG, "[%ums] Printer UART0 TX start: %u bytes source=%s frame_off=%d",
                 static_cast<unsigned>(esp_timer_get_time() / 1000),
                 static_cast<unsigned>(buf.length), source,
                 frame_off == (size_t)-1 ? -1 : static_cast<int>(frame_off));
        const int64_t t0 = esp_timer_get_time();
        esp_err_t err = framed ? WritePrinterJobFramed(buf.body, buf.length)
                               : WritePrinterStream(buf.body, buf.length);
        const unsigned uart_ms = static_cast<unsigned>((esp_timer_get_time() - t0) / 1000);
        if (out_uart_ms) {
            *out_uart_ms = uart_ms;
        }
        ESP_LOGI(TAG, "[%ums] Printer UART0 TX done: err=%s uart=%ums",
                 static_cast<unsigned>(esp_timer_get_time() / 1000), esp_err_to_name(err),
                 uart_ms);
        return err;
    }

    void ClearPrinterPrefetchLocked() {
        FreePrinterBin(&printer_prefetch_);
        printer_prefetch_.url.clear();
        printer_prefetch_.job_id.clear();
        printer_prefetch_.source.clear();
    }

    void EnsurePrinterWorkerStarted() {
        if (printer_job_sem_ == nullptr) {
            printer_job_sem_ = xSemaphoreCreateCounting(PRINTER_JOB_QUEUE_DEPTH, 0);
        }
        if (printer_prefetch_done_sem_ == nullptr) {
            printer_prefetch_done_sem_ = xSemaphoreCreateBinary();
        }
        if (printer_paper_confirm_sem_ == nullptr) {
            printer_paper_confirm_sem_ = xSemaphoreCreateBinary();
        }
        if (printer_worker_task_ != nullptr) {
            return;
        }
        BaseType_t ok = xTaskCreate(
            [](void* arg) {
                static_cast<LichuangDevBoard*>(arg)->PrinterWorkerLoop();
            },
            "prn_worker", 8192, this, 4, &printer_worker_task_);
        if (ok != pdPASS) {
            printer_worker_task_ = nullptr;
            ESP_LOGE(TAG, "Printer worker create failed");
        } else {
            ESP_LOGI(TAG, "Printer worker started (queue_depth=%d prefetch=%d)",
                     PRINTER_JOB_QUEUE_DEPTH, PRINTER_PREFETCH_ENABLE);
        }
    }

    size_t PrinterQueueDepthLocked() const { return printer_job_queue_.size(); }

    static std::string PrinterMacUrlPath() {
        const std::string mac = SystemInfo::GetMacAddress();
        std::string out;
        out.reserve(mac.size() * 3);
        for (char c : mac) {
            if (c == ':') {
                out += "%3A";
            } else {
                out.push_back(c);
            }
        }
        return out;
    }

    bool PrinterTaskIdBusyOrQueuedLocked(int64_t task_id, const std::string& url) const {
        if (task_id > 0) {
            if (printer_current_task_id_ == task_id) {
                return true;
            }
            for (const auto& j : printer_job_queue_) {
                if (j.task_id == task_id) {
                    return true;
                }
            }
            return false;
        }
        if (!url.empty()) {
            if (url == printer_current_url_) {
                return true;
            }
            for (const auto& j : printer_job_queue_) {
                if (j.url == url) {
                    return true;
                }
            }
        }
        return false;
    }

    /**
     * POST 打印结果到 MCP。
     * result_status: 0=未打印 1=打印成功 2=打印失败
     */
    esp_err_t PostPrinterTaskResult(int64_t task_id, int result_status) {
        if (task_id <= 0) {
            return ESP_OK;
        }
        if (result_status < PRINTER_RESULT_NOT_PRINTED ||
            result_status > PRINTER_RESULT_FAILED) {
            result_status = PRINTER_RESULT_FAILED;
        }
        auto network = GetNetwork();
        if (network == nullptr) {
            return ESP_ERR_INVALID_STATE;
        }
        const std::string mac_path = PrinterMacUrlPath();
        char url[320];
        snprintf(url, sizeof(url), "%s/api/print/client/%s/tasks/%d/result", PRINTER_MCP_API_BASE,
                 mac_path.c_str(), static_cast<int>(task_id));

        char body[64];
        snprintf(body, sizeof(body), "{\"result_status\":%d}", result_status);

        ESP_LOGI(TAG, "[%ums] Printer POST result task_id=%d result_status=%d url=%s",
                 static_cast<unsigned>(esp_timer_get_time() / 1000), static_cast<int>(task_id),
                 result_status, url);

        auto http = network->CreateHttp(1);
        http->SetHeader("Device-Id", SystemInfo::GetMacAddress().c_str());
        http->SetHeader("Client-Id", GetUuid().c_str());
        http->SetHeader("access_token", PRINTER_HTTP_TOKEN);
        http->SetHeader("Content-Type", "application/json");
        http->SetHeader("Accept", "application/json");
        http->SetContent(std::string(body));
        if (!http->Open("POST", url)) {
            ESP_LOGE(TAG, "Printer POST result open failed task_id=%d url=%s",
                     static_cast<int>(task_id), url);
            return ESP_FAIL;
        }
        const int status = http->GetStatusCode();
        std::string resp = http->ReadAll();
        http->Close();
        ESP_LOGI(TAG, "Printer POST result done: http=%d task_id=%d resp=%s", status,
                 static_cast<int>(task_id), resp.c_str());
        return (status >= 200 && status < 300) ? ESP_OK : ESP_FAIL;
    }

    /**
     * 入队立即返回。
     * task_id: 服务器 list 中的 id；>0 时按 task_id 去重并在打完后 POST result。
     * error: empty / queue_full / duplicate / not_ready / no_sem
     */
    bool EnqueuePrinterJob(const std::string& url, int64_t task_id, std::string* out_job_id,
                           std::string* out_error, size_t* out_depth) {
        if (url.empty()) {
            if (out_error) {
                *out_error = "empty";
            }
            return false;
        }
        if (!uart0_ready_) {
            if (out_error) {
                *out_error = "uart_not_ready";
            }
            return false;
        }
        EnsurePrinterWorkerStarted();
        if (printer_job_sem_ == nullptr) {
            if (out_error) {
                *out_error = "no_sem";
            }
            return false;
        }

        char job_id[32];
        snprintf(job_id, sizeof(job_id), "prn_%u",
                 static_cast<unsigned>(printer_job_seq_.fetch_add(1) + 1));

        {
            std::lock_guard<std::mutex> lock(printer_job_mutex_);
            if (PrinterTaskIdBusyOrQueuedLocked(task_id, url)) {
                if (out_error) {
                    *out_error = "duplicate";
                }
                if (out_depth) {
                    *out_depth = PrinterQueueDepthLocked();
                }
                ESP_LOGW(TAG, "Printer enqueue duplicate task_id=%d url=%s",
                         static_cast<int>(task_id), url.c_str());
                return false;
            }
            if (printer_job_queue_.size() >= PRINTER_JOB_QUEUE_DEPTH) {
                if (out_error) {
                    *out_error = "queue_full";
                }
                if (out_depth) {
                    *out_depth = PrinterQueueDepthLocked();
                }
                ESP_LOGW(TAG, "Printer enqueue queue_full depth=%u",
                         static_cast<unsigned>(printer_job_queue_.size()));
                return false;
            }
            printer_job_queue_.push_back(PrinterJob{url, task_id, job_id});
            if (out_depth) {
                *out_depth = PrinterQueueDepthLocked();
            }
        }
        if (out_job_id) {
            *out_job_id = job_id;
        }
        xSemaphoreGive(printer_job_sem_);
        ESP_LOGI(TAG, "[%ums] Printer enqueue ok task_id=%d job_id=%s depth=%u url=%s",
                 static_cast<unsigned>(esp_timer_get_time() / 1000), static_cast<int>(task_id),
                 job_id, static_cast<unsigned>(out_depth ? *out_depth : 0), url.c_str());
        return true;
    }

    /**
     * 解析 get_list_print_jobs 返回体。
     * 每项字段：id, status, publicStreamUrl, printerMac, ...
     * 仅 status=ready（或缺省 status）入队。
     */
    int EnqueuePrinterJobsFromListJson(const std::string& json_text, std::string* out_error) {
        cJSON* root = cJSON_Parse(json_text.c_str());
        if (root == nullptr) {
            if (out_error) {
                *out_error = "json_parse";
            }
            return -1;
        }
        cJSON* arr = nullptr;
        if (cJSON_IsArray(root)) {
            arr = root;
        } else if (cJSON_IsObject(root)) {
            const char* keys[] = {"data", "jobs", "list", "items", "tasks"};
            for (const char* k : keys) {
                cJSON* cand = cJSON_GetObjectItem(root, k);
                if (cJSON_IsArray(cand)) {
                    arr = cand;
                    break;
                }
            }
        }
        if (arr == nullptr) {
            if (out_error) {
                *out_error = "no_array";
            }
            cJSON_Delete(root);
            return -1;
        }

        int queued = 0;
        int index = 0;
        const cJSON* item = nullptr;
        cJSON_ArrayForEach(item, arr) {
            ++index;
            if (!cJSON_IsObject(item)) {
                continue;
            }
            const cJSON* id_item = cJSON_GetObjectItem(item, "id");
            const cJSON* status = cJSON_GetObjectItem(item, "status");
            const cJSON* mac_item = cJSON_GetObjectItem(item, "printerMac");
            const char* status_str =
                (cJSON_IsString(status) && status->valuestring) ? status->valuestring : "";
            const int task_id_i =
                cJSON_IsNumber(id_item) ? static_cast<int>(id_item->valuedouble) : -1;
            const std::string stream_url_str = PickPrinterStreamUrl(item);
            const char* stream_url = stream_url_str.c_str();
            const char* printer_mac =
                (cJSON_IsString(mac_item) && mac_item->valuestring) ? mac_item->valuestring : "";

            ESP_LOGI(TAG,
                     "Printer list[%d]: id=%d status=%s printerMac=%s streamUrl=%s", index - 1,
                     task_id_i, status_str[0] ? status_str : "(none)",
                     printer_mac[0] ? printer_mac : "(none)",
                     stream_url[0] ? stream_url : "(none)");

            if (status_str[0] != '\0' && strcmp(status_str, "ready") != 0) {
                continue;
            }
            if (task_id_i < 0 || stream_url[0] == '\0') {
                ESP_LOGW(TAG, "Printer list[%d] skip: missing id or streamUrl", index - 1);
                continue;
            }
            std::string job_id;
            std::string err;
            size_t depth = 0;
            if (EnqueuePrinterJob(stream_url, task_id_i, &job_id, &err, &depth)) {
                ++queued;
            } else if (err != "duplicate") {
                ESP_LOGW(TAG, "Printer list item skip task_id=%d err=%s", task_id_i, err.c_str());
            }
        }
        cJSON_Delete(root);
        ESP_LOGI(TAG, "Printer list enqueue done: queued=%d", queued);
        return queued;
    }

    static cJSON* PrinterListArrayFromRoot(cJSON* root) {
        if (root == nullptr) {
            return nullptr;
        }
        if (cJSON_IsArray(root)) {
            return root;
        }
        if (cJSON_IsObject(root)) {
            const char* keys[] = {"data", "jobs", "list", "items", "tasks"};
            for (const char* k : keys) {
                cJSON* cand = cJSON_GetObjectItem(root, k);
                if (cJSON_IsArray(cand)) {
                    return cand;
                }
            }
        }
        return nullptr;
    }

    /** 收集 get_list_print_jobs JSON 中全部任务 id（作 baseline）。 */
    bool CollectPrinterListTaskIds(const std::string& json_text, std::set<int64_t>* out_ids) {
        if (out_ids == nullptr) {
            return false;
        }
        out_ids->clear();
        if (json_text.empty()) {
            return true;
        }
        cJSON* root = cJSON_Parse(json_text.c_str());
        if (root == nullptr) {
            return false;
        }
        cJSON* arr = PrinterListArrayFromRoot(root);
        if (arr == nullptr) {
            cJSON_Delete(root);
            return false;
        }
        const cJSON* item = nullptr;
        cJSON_ArrayForEach(item, arr) {
            if (!cJSON_IsObject(item)) {
                continue;
            }
            const cJSON* id_item = cJSON_GetObjectItem(item, "id");
            if (cJSON_IsNumber(id_item)) {
                out_ids->insert(static_cast<int64_t>(id_item->valuedouble));
            }
        }
        cJSON_Delete(root);
        return true;
    }

    struct PrinterListReadyHit {
        int64_t task_id = 0;
        std::string source_type;
        std::string prompt;
        std::string status;
        std::string public_stream_url;
    };

    static std::string PickPrinterStreamUrl(const cJSON* item) {
        if (item == nullptr) {
            return {};
        }
        const char* keys[] = {"publicStreamUrl", "apiStreamUrl", "streamUrl"};
        for (const char* k : keys) {
            const cJSON* url_item = cJSON_GetObjectItem(item, k);
            if (cJSON_IsString(url_item) && url_item->valuestring && url_item->valuestring[0]) {
                return url_item->valuestring;
            }
        }
        return {};
    }

    /**
     * 在 get_list_print_jobs JSON 中找「相对 baseline 新增」且 status=ready 的任务。
     * source_type_filter 非空时要求 sourceType 匹配（如 ai_image）。
     */
    bool FindNewReadyPrinterJob(const std::string& json_text, const std::set<int64_t>& baseline,
                                const std::string& source_type_filter,
                                PrinterListReadyHit* out_hit) {
        if (out_hit == nullptr) {
            return false;
        }
        cJSON* root = cJSON_Parse(json_text.c_str());
        if (root == nullptr) {
            return false;
        }
        cJSON* arr = PrinterListArrayFromRoot(root);
        if (arr == nullptr) {
            cJSON_Delete(root);
            return false;
        }

        bool found = false;
        const cJSON* item = nullptr;
        cJSON_ArrayForEach(item, arr) {
            if (!cJSON_IsObject(item)) {
                continue;
            }
            const cJSON* id_item = cJSON_GetObjectItem(item, "id");
            const cJSON* status = cJSON_GetObjectItem(item, "status");
            const cJSON* src = cJSON_GetObjectItem(item, "sourceType");
            const cJSON* prompt = cJSON_GetObjectItem(item, "prompt");
            if (!cJSON_IsNumber(id_item)) {
                continue;
            }
            const int64_t task_id = static_cast<int64_t>(id_item->valuedouble);
            if (baseline.count(task_id) != 0) {
                continue;
            }
            const char* status_str =
                (cJSON_IsString(status) && status->valuestring) ? status->valuestring : "";
            const char* src_str =
                (cJSON_IsString(src) && src->valuestring) ? src->valuestring : "";
            ESP_LOGI(TAG, "Printer image-wait new id=%d status=%s sourceType=%s",
                     static_cast<int>(task_id), status_str[0] ? status_str : "(none)",
                     src_str[0] ? src_str : "(none)");
            /* ready / completed / success / 空状态均可视为可下载 */
            const bool status_ok =
                status_str[0] == '\0' || strcmp(status_str, "ready") == 0 ||
                strcmp(status_str, "completed") == 0 || strcmp(status_str, "success") == 0 ||
                strcmp(status_str, "done") == 0;
            if (!status_ok) {
                continue;
            }
            if (!source_type_filter.empty() &&
                strcmp(src_str, source_type_filter.c_str()) != 0) {
                continue;
            }
            out_hit->task_id = task_id;
            out_hit->source_type = src_str;
            out_hit->status = status_str[0] ? status_str : "ready";
            out_hit->prompt =
                (cJSON_IsString(prompt) && prompt->valuestring) ? prompt->valuestring : "";
            out_hit->public_stream_url = PickPrinterStreamUrl(item);
            found = true;
            break;
        }
        cJSON_Delete(root);
        return found;
    }

    void SetPrinterUiMessage(const char* status, const char* message) {
        auto display = GetDisplay();
        if (display == nullptr) {
            return;
        }
        if (status != nullptr && status[0] != '\0') {
            display->SetStatus(status);
        }
        if (message != nullptr && message[0] != '\0') {
            display->SetChatMessage("system", message);
        }
        ESP_LOGI(TAG, "Printer UI: %s | %s", status ? status : "", message ? message : "");
    }

    void ClearPrinterConfirmQr() {
        auto display = GetDisplay();
        if (display != nullptr) {
            display->SetPreviewImage(nullptr);
        }
        printer_confirm_qr_png_.clear();
        memset(&printer_confirm_qr_dsc_, 0, sizeof(printer_confirm_qr_dsc_));
    }

    static bool ParsePngSize(const uint8_t* data, size_t len, uint32_t* out_w, uint32_t* out_h) {
        if (data == nullptr || out_w == nullptr || out_h == nullptr || len < 24) {
            return false;
        }
        static const uint8_t kSig[8] = {0x89, 'P', 'N', 'G', 0x0d, 0x0a, 0x1a, 0x0a};
        if (memcmp(data, kSig, 8) != 0) {
            return false;
        }
        *out_w = (static_cast<uint32_t>(data[16]) << 24) | (static_cast<uint32_t>(data[17]) << 16) |
                 (static_cast<uint32_t>(data[18]) << 8) | static_cast<uint32_t>(data[19]);
        *out_h = (static_cast<uint32_t>(data[20]) << 24) | (static_cast<uint32_t>(data[21]) << 16) |
                 (static_cast<uint32_t>(data[22]) << 8) | static_cast<uint32_t>(data[23]);
        return *out_w > 0 && *out_h > 0;
    }

    static void StripBase64Whitespace(std::string* s) {
        if (s == nullptr || s->empty()) {
            return;
        }
        /* 空格常是 '+' 被 form 解码弄丢；只丢掉真正的换行/制表符 */
        std::string out;
        out.reserve(s->size());
        for (unsigned char c : *s) {
            if (c == ' ') {
                out.push_back('+');
                continue;
            }
            if (c == '\r' || c == '\n' || c == '\t') {
                continue;
            }
            out.push_back(static_cast<char>(c));
        }
        *s = std::move(out);
    }

    static void SanitizeBase64Alphabet(std::string* s) {
        if (s == nullptr || s->empty()) {
            return;
        }
        std::string out;
        out.reserve(s->size());
        for (unsigned char c : *s) {
            if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') ||
                c == '+' || c == '/' || c == '=' || c == '-' || c == '_') {
                out.push_back(static_cast<char>(c));
            }
        }
        *s = std::move(out);
    }

    static bool IsPngBinary(const std::string& bytes) {
        return bytes.size() >= 8 && static_cast<uint8_t>(bytes[0]) == 0x89 && bytes[1] == 'P' &&
               bytes[2] == 'N' && bytes[3] == 'G';
    }

    /** 从 HTTP body 抽出 base64：支持纯文本 / data URI / JSON（含 data.base64 嵌套）。 */
    static bool ExtractBase64Payload(const std::string& body, std::string* out_b64) {
        if (out_b64 == nullptr || body.empty()) {
            return false;
        }
        std::string text = body;
        while (!text.empty() &&
               (text.back() == '\0' || text.back() == '\r' || text.back() == '\n')) {
            text.pop_back();
        }
        if (text.size() >= 2 && text.front() == '"' && text.back() == '"') {
            text = text.substr(1, text.size() - 2);
        }
        if (!text.empty() && text.front() == '{') {
            cJSON* root = cJSON_Parse(text.c_str());
            if (root != nullptr) {
                const cJSON* candidates[8] = {};
                int n = 0;
                auto push = [&](const cJSON* it) {
                    if (it != nullptr && n < 8) {
                        candidates[n++] = it;
                    }
                };
                push(root);
                push(cJSON_GetObjectItem(root, "data"));
                push(cJSON_GetObjectItem(root, "result"));
                const cJSON* data_obj = cJSON_GetObjectItem(root, "data");
                if (cJSON_IsObject(data_obj)) {
                    push(data_obj);
                }
                const char* keys[] = {"base64", "data", "qrcode", "image", "content"};
                bool got = false;
                for (int i = 0; i < n && !got; ++i) {
                    const cJSON* obj = candidates[i];
                    if (!cJSON_IsObject(obj)) {
                        if (cJSON_IsString(obj) && obj->valuestring && obj->valuestring[0] == 'i') {
                            /* 偶发 data 直接是 base64 字符串 */
                            text = obj->valuestring;
                            got = true;
                            break;
                        }
                        continue;
                    }
                    for (const char* k : keys) {
                        const cJSON* item = cJSON_GetObjectItem(obj, k);
                        if (cJSON_IsString(item) && item->valuestring && item->valuestring[0]) {
                            /* 跳过 mime/encoding 等短字段，优先像 PNG base64 的长串 */
                            if (strcmp(k, "base64") == 0 || strlen(item->valuestring) > 64) {
                                text = item->valuestring;
                                got = true;
                                break;
                            }
                        }
                    }
                }
                cJSON_Delete(root);
            }
        }
        if (text.rfind("data:image/", 0) == 0) {
            const std::string marker = "base64,";
            const auto pos = text.find(marker);
            if (pos != std::string::npos) {
                text = text.substr(pos + marker.size());
            }
        }
        StripBase64Whitespace(&text);
        SanitizeBase64Alphabet(&text);
        if (text.empty()) {
            return false;
        }
        *out_b64 = std::move(text);
        return true;
    }

    static void NormalizeBase64InPlace(std::string* s) {
        if (s == nullptr || s->empty()) {
            return;
        }
        for (char& c : *s) {
            if (c == '-') {
                c = '+';
            } else if (c == '_') {
                c = '/';
            }
        }
        /* 去掉正文中的 '='，末尾按长度重新补齐，避免错误 padding 触发 INVALID_CHARACTER */
        s->erase(std::remove(s->begin(), s->end(), '='), s->end());
        while (s->size() % 4 != 0) {
            s->push_back('=');
        }
    }

    static esp_err_t DecodeBase64PayloadToBytes(const std::string& input_in, std::string& output) {
        std::string input = input_in;
        SanitizeBase64Alphabet(&input);
        NormalizeBase64InPlace(&input);
        if (input.empty()) {
            output.clear();
            return ESP_ERR_INVALID_ARG;
        }
        size_t decoded_len = 0;
        int ret = mbedtls_base64_decode(
            nullptr, 0, &decoded_len,
            reinterpret_cast<const unsigned char*>(input.data()), input.size());
        if (ret != MBEDTLS_ERR_BASE64_BUFFER_TOO_SMALL) {
            /* 定位首个非法字符便于对照云端数据 */
            int bad_at = -1;
            unsigned bad_ch = 0;
            for (size_t i = 0; i < input.size(); ++i) {
                unsigned char c = static_cast<unsigned char>(input[i]);
                const bool ok =
                    (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') ||
                    c == '+' || c == '/' || c == '=';
                if (!ok) {
                    bad_at = static_cast<int>(i);
                    bad_ch = c;
                    break;
                }
            }
            ESP_LOGE(TAG, "base64 measure failed ret=%d len=%u bad_at=%d bad_ch=0x%02x head=%.48s",
                     ret, static_cast<unsigned>(input.size()), bad_at, bad_ch, input.c_str());
            return ESP_ERR_INVALID_ARG;
        }
        output.resize(decoded_len);
        ret = mbedtls_base64_decode(
            reinterpret_cast<unsigned char*>(output.data()), output.size(), &decoded_len,
            reinterpret_cast<const unsigned char*>(input.data()), input.size());
        if (ret != 0) {
            ESP_LOGE(TAG, "base64 decode failed ret=%d len=%u", ret,
                     static_cast<unsigned>(input.size()));
            output.clear();
            return ESP_ERR_INVALID_ARG;
        }
        output.resize(decoded_len);
        return ESP_OK;
    }

    esp_err_t HttpGetTextBody(const std::string& url, std::string* out_body) {
        if (out_body == nullptr || url.empty()) {
            return ESP_ERR_INVALID_ARG;
        }
        out_body->clear();
        auto network = GetNetwork();
        if (network == nullptr) {
            return ESP_ERR_INVALID_STATE;
        }
        auto http = network->CreateHttp(1);
        http->SetHeader("Device-Id", SystemInfo::GetMacAddress().c_str());
        http->SetHeader("Client-Id", GetUuid().c_str());
        http->SetHeader("access_token", PRINTER_HTTP_TOKEN);
        http->SetHeader("Accept", "*/*");
        if (!http->Open("GET", url.c_str())) {
            ESP_LOGE(TAG, "Confirm QR URL open failed: %s", url.c_str());
            return ESP_FAIL;
        }
        const int status = http->GetStatusCode();
        std::string body = http->ReadAll();
        http->Close();
        if (status < 200 || status >= 300) {
            ESP_LOGE(TAG, "Confirm QR URL http=%d url=%s body_len=%u", status, url.c_str(),
                     static_cast<unsigned>(body.size()));
            return ESP_FAIL;
        }
        *out_body = std::move(body);
        return ESP_OK;
    }

    bool ShowPrinterConfirmQrPngBytes(std::string png) {
        uint32_t w = 0;
        uint32_t h = 0;
        if (!ParsePngSize(reinterpret_cast<const uint8_t*>(png.data()), png.size(), &w, &h)) {
            ESP_LOGE(TAG, "Confirm QR not PNG (sig=%02x %02x %02x %02x size=%u)",
                     png.size() > 0 ? static_cast<unsigned>(static_cast<uint8_t>(png[0])) : 0,
                     png.size() > 1 ? static_cast<unsigned>(static_cast<uint8_t>(png[1])) : 0,
                     png.size() > 2 ? static_cast<unsigned>(static_cast<uint8_t>(png[2])) : 0,
                     png.size() > 3 ? static_cast<unsigned>(static_cast<uint8_t>(png[3])) : 0,
                     static_cast<unsigned>(png.size()));
            return false;
        }

        ClearPrinterConfirmQr();
        printer_confirm_qr_png_ = std::move(png);
        memset(&printer_confirm_qr_dsc_, 0, sizeof(printer_confirm_qr_dsc_));
        /* data 为 PNG 压缩流，交给 LVGL LODEPNG 解码。动态描述符必须有 magic。 */
        printer_confirm_qr_dsc_.header.magic = LV_IMAGE_HEADER_MAGIC;
        printer_confirm_qr_dsc_.header.cf = LV_COLOR_FORMAT_RGB565A8;
        printer_confirm_qr_dsc_.header.flags = 0;
        printer_confirm_qr_dsc_.header.w = static_cast<uint32_t>(w);
        printer_confirm_qr_dsc_.header.h = static_cast<uint32_t>(h);
        printer_confirm_qr_dsc_.header.stride = 0;
        printer_confirm_qr_dsc_.data_size = printer_confirm_qr_png_.size();
        printer_confirm_qr_dsc_.data =
            reinterpret_cast<const uint8_t*>(printer_confirm_qr_png_.data());

        auto display = GetDisplay();
        if (display == nullptr) {
            return false;
        }
        display->SetPreviewImage(&printer_confirm_qr_dsc_);
        ESP_LOGI(TAG, "Confirm QR shown on LCD %ux%u png=%u", static_cast<unsigned>(w),
                 static_cast<unsigned>(h), static_cast<unsigned>(printer_confirm_qr_png_.size()));
        return true;
    }

    /** 将二维码数据上屏：支持 base64 原文、JSON、或 qrcode.base64 的 HTTP URL；也支持原始 PNG。 */
    bool ShowPrinterConfirmQrBase64(const std::string& payload_in) {
        ESP_LOGI(TAG, "Confirm QR input len=%u head=%.64s",
                 static_cast<unsigned>(payload_in.size()),
                 payload_in.empty() ? "" : payload_in.c_str());

        std::string payload = payload_in;
        const bool from_url =
            payload.rfind("http://", 0) == 0 || payload.rfind("https://", 0) == 0;
        const std::string url = from_url ? payload : std::string();
        constexpr int kFetchAttempts = 5;
        for (int attempt = 1; attempt <= (from_url ? kFetchAttempts : 1); ++attempt) {
            if (from_url) {
                ESP_LOGI(TAG, "Confirm QR GET url=%s", url.c_str());
                const std::string marker = "/confirm/";
                const auto pos = url.find(marker);
                if (pos != std::string::npos) {
                    size_t start = pos + marker.size();
                    size_t end = url.find('/', start);
                    if (end == std::string::npos) {
                        end = url.size();
                    }
                    if (end > start) {
                        ESP_LOGI(TAG, "Confirm QR confirm_id=%s",
                                 url.substr(start, end - start).c_str());
                    }
                }
                std::string body;
                if (HttpGetTextBody(url, &body) != ESP_OK) {
                    if (attempt < kFetchAttempts) {
                        ESP_LOGW(TAG, "Confirm QR fetch attempt %d/%d failed; retrying",
                                 attempt, kFetchAttempts);
                        vTaskDelay(pdMS_TO_TICKS(1000));
                        continue;
                    }
                    return false;
                }
                ESP_LOGI(TAG,
                         "Confirm QR fetched attempt=%d/%d body_len=%u head_hex=%02x%02x%02x%02x",
                         attempt, kFetchAttempts, static_cast<unsigned>(body.size()),
                         body.size() > 0 ? static_cast<unsigned>(static_cast<uint8_t>(body[0])) : 0,
                         body.size() > 1 ? static_cast<unsigned>(static_cast<uint8_t>(body[1])) : 0,
                         body.size() > 2 ? static_cast<unsigned>(static_cast<uint8_t>(body[2])) : 0,
                         body.size() > 3 ? static_cast<unsigned>(static_cast<uint8_t>(body[3])) : 0);
                payload = std::move(body);
            }

            if (IsPngBinary(payload)) {
                ESP_LOGI(TAG, "Confirm QR payload is raw PNG bytes");
                return ShowPrinterConfirmQrPngBytes(std::move(payload));
            }

            std::string b64;
            std::string png;
            const bool decoded =
                ExtractBase64Payload(payload, &b64) &&
                DecodeBase64PayloadToBytes(b64, png) == ESP_OK &&
                IsPngBinary(png);
            if (decoded) {
                ESP_LOGI(TAG, "Confirm QR b64_len=%u head=%.32s",
                         static_cast<unsigned>(b64.size()), b64.c_str());
                return ShowPrinterConfirmQrPngBytes(std::move(png));
            }

            ESP_LOGW(TAG, "Confirm QR content not ready/invalid attempt=%d/%d body_len=%u",
                     attempt, from_url ? kFetchAttempts : 1,
                     static_cast<unsigned>(payload.size()));
            if (!from_url || attempt == kFetchAttempts) {
                return false;
            }
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
        return false;
    }

    /** 递归 log JSON，并挑选二维码下载地址（优先 qrcode.base64）。 */
    static void WalkAiPrintJobStatusJson(const cJSON* node, const std::string& path,
                                         std::string* prefer_b64_url, std::string* fallback_png_url) {
        if (node == nullptr) {
            return;
        }
        if (cJSON_IsObject(node)) {
            for (const cJSON* child = node->child; child != nullptr; child = child->next) {
                const char* key = child->string ? child->string : "?";
                const std::string child_path = path.empty() ? key : (path + "." + key);
                if (cJSON_IsString(child) && child->valuestring) {
                    ESP_LOGI(TAG, "  %s = %s", child_path.c_str(), child->valuestring);
                    const std::string k = key;
                    const std::string v = child->valuestring;
                    if (v.empty()) {
                        continue;
                    }
                    const bool is_b64_url =
                        v.find("/qrcode.base64") != std::string::npos ||
                        k == "qrCodeBase64Url" || k == "qrBase64Url" || k == "qrcodeBase64Url";
                    const bool is_png_url =
                        v.find("/qrcode.png") != std::string::npos || k == "qrCodeImageUrl" ||
                        k == "qrImageUrl" || k == "displayImageUrl";
                    if (prefer_b64_url && prefer_b64_url->empty() && is_b64_url) {
                        *prefer_b64_url = v;
                    } else if (fallback_png_url && fallback_png_url->empty() && is_png_url) {
                        *fallback_png_url = v;
                    }
                } else if (cJSON_IsNumber(child)) {
                    ESP_LOGI(TAG, "  %s = %d", child_path.c_str(),
                             static_cast<int>(child->valuedouble));
                } else if (cJSON_IsBool(child)) {
                    ESP_LOGI(TAG, "  %s = %s", child_path.c_str(),
                             cJSON_IsTrue(child) ? "true" : "false");
                } else if (cJSON_IsNull(child)) {
                    ESP_LOGI(TAG, "  %s = null", child_path.c_str());
                } else if (cJSON_IsObject(child) || cJSON_IsArray(child)) {
                    WalkAiPrintJobStatusJson(child, child_path, prefer_b64_url, fallback_png_url);
                }
            }
            return;
        }
        if (cJSON_IsArray(node)) {
            int i = 0;
            const cJSON* child = nullptr;
            cJSON_ArrayForEach(child, node) {
                WalkAiPrintJobStatusJson(child, path + "[" + std::to_string(i++) + "]",
                                         prefer_b64_url, fallback_png_url);
            }
        }
    }

    /**
     * 解析并 log 云端 get_ai_print_job_status 返回。
     * 结构示例：{"result":{"success":true,"job":{...,"qrCodeBase64Url":"http://.../qrcode.base64"}}}
     */
    bool HandleAiPrintJobStatusJson(const std::string& status_json, std::string* out_qr_url) {
        if (out_qr_url) {
            out_qr_url->clear();
        }
        ESP_LOGI(TAG, "======= get_ai_print_job_status =======");
        ESP_LOGI(TAG, "status_json len=%u", static_cast<unsigned>(status_json.size()));
        if (status_json.empty()) {
            ESP_LOGW(TAG, "status_json empty");
            ESP_LOGI(TAG, "======= get_ai_print_job_status end =======");
            return false;
        }

        cJSON* root = cJSON_Parse(status_json.c_str());
        if (root == nullptr) {
            if (status_json.rfind("http://", 0) == 0 || status_json.rfind("https://", 0) == 0) {
                ESP_LOGI(TAG, "status payload is bare URL: %s", status_json.c_str());
                if (out_qr_url) {
                    *out_qr_url = status_json;
                }
                ESP_LOGI(TAG, "======= get_ai_print_job_status end =======");
                return true;
            }
            ESP_LOGW(TAG, "status_json parse failed");
            ESP_LOGI(TAG, "======= get_ai_print_job_status end =======");
            return false;
        }

        std::string b64_url;
        std::string png_url;
        WalkAiPrintJobStatusJson(root, "", &b64_url, &png_url);

        /* 也兼容直接点名 result.job */
        if (b64_url.empty() && png_url.empty() && cJSON_IsObject(root)) {
            const cJSON* result = cJSON_GetObjectItem(root, "result");
            const cJSON* job = cJSON_IsObject(result) ? cJSON_GetObjectItem(result, "job") : nullptr;
            if (cJSON_IsObject(job)) {
                const char* keys_b64[] = {"qrCodeBase64Url", "qrBase64Url", "qrcodeBase64Url"};
                for (const char* k : keys_b64) {
                    const cJSON* it = cJSON_GetObjectItem(job, k);
                    if (cJSON_IsString(it) && it->valuestring && it->valuestring[0]) {
                        b64_url = it->valuestring;
                        break;
                    }
                }
                if (b64_url.empty()) {
                    const char* keys_png[] = {"qrCodeImageUrl", "qrImageUrl", "displayImageUrl"};
                    for (const char* k : keys_png) {
                        const cJSON* it = cJSON_GetObjectItem(job, k);
                        if (cJSON_IsString(it) && it->valuestring && it->valuestring[0]) {
                            png_url = it->valuestring;
                            break;
                        }
                    }
                }
                const cJSON* token = cJSON_GetObjectItem(job, "confirmToken");
                if (cJSON_IsString(token) && token->valuestring) {
                    ESP_LOGI(TAG, "confirmToken=%s", token->valuestring);
                }
                const cJSON* id_item = cJSON_GetObjectItem(job, "id");
                if (cJSON_IsNumber(id_item)) {
                    ESP_LOGI(TAG, "job.id=%d", static_cast<int>(id_item->valuedouble));
                }
                const cJSON* st = cJSON_GetObjectItem(job, "status");
                if (cJSON_IsString(st) && st->valuestring) {
                    ESP_LOGI(TAG, "job.status=%s", st->valuestring);
                }
            }
        }

        const std::string qr_url = !b64_url.empty() ? b64_url : png_url;
        if (!qr_url.empty()) {
            ESP_LOGI(TAG, "qrcode download url: %s", qr_url.c_str());
            ESP_LOGI(TAG, "qrcode prefer=%s", !b64_url.empty() ? "base64" : "png");
            const std::string marker = "/confirm/";
            const auto pos = qr_url.find(marker);
            if (pos != std::string::npos) {
                size_t start = pos + marker.size();
                size_t end = qr_url.find('/', start);
                if (end == std::string::npos) {
                    end = qr_url.size();
                }
                if (end > start) {
                    ESP_LOGI(TAG, "confirm_id=%s", qr_url.substr(start, end - start).c_str());
                }
            }
            if (out_qr_url) {
                *out_qr_url = qr_url;
            }
        } else {
            ESP_LOGW(TAG, "no qrcode url field found in status");
        }

        cJSON_Delete(root);
        ESP_LOGI(TAG, "======= get_ai_print_job_status end =======");
        return !qr_url.empty();
    }

    bool ShowPrinterConfirmQrFromStatusJson(const std::string& status_json) {
        std::string qr_url;
        HandleAiPrintJobStatusJson(status_json, &qr_url);
        if (qr_url.empty()) {
            ESP_LOGE(TAG, "Show QR aborted: no download url in status_json");
            return false;
        }
        ESP_LOGI(TAG, "Fetching QR image for LCD from: %s", qr_url.c_str());
        return ShowPrinterConfirmQrBase64(qr_url);
    }

    void ClearPrinterImageWaitUi() {
        ClearPrinterConfirmQr();
        auto& app = Application::GetInstance();
        app.DismissAlert();
        auto display = GetDisplay();
        if (display != nullptr) {
            display->SetChatMessage("system", " ");
        }
    }

    static bool TextLooksLikeAiImageRequest(const std::string& text) {
        if (text.find("create_ai_image") != std::string::npos) {
            return true;
        }
        if (text.find("生成图片") != std::string::npos || text.find("画一张") != std::string::npos ||
            text.find("画一幅") != std::string::npos || text.find("做一张图") != std::string::npos) {
            return true;
        }
        return text.find("生成") != std::string::npos &&
               (text.find("图") != std::string::npos || text.find("画") != std::string::npos);
    }

    static bool TextLooksLikeCancelImageWait(const std::string& text) {
        return text.find("取消生成") != std::string::npos || text.find("别等了") != std::string::npos ||
               text.find("停止等待") != std::string::npos || text.find("不要打印") != std::string::npos ||
               text.find("取消打印") != std::string::npos;
    }

    static bool TextLooksLikeConfirmPrint(const std::string& text) {
        return text.find("打印") != std::string::npos || text.find("下载") != std::string::npos ||
               text.find("要打印") != std::string::npos || text.find("直接打") != std::string::npos ||
               text.find("开始打") != std::string::npos || text.find("确认打印") != std::string::npos;
    }

    bool TryEnqueueFoundImageJob() {
        int64_t task_id = 0;
        std::string url;
        {
            std::lock_guard<std::mutex> lock(printer_image_wait_mutex_);
            task_id = printer_image_wait_found_id_;
            url = printer_image_wait_found_url_;
        }
        if (task_id <= 0 || url.empty()) {
            return false;
        }
        std::string job_id;
        std::string err;
        size_t depth = 0;
        if (!EnqueuePrinterJob(url, task_id, &job_id, &err, &depth)) {
            ESP_LOGW(TAG, "Enqueue found image failed task_id=%d err=%s", static_cast<int>(task_id),
                     err.c_str());
            return false;
        }
        printer_image_wait_ready_.store(false);
        ClearPrinterConfirmQr();
        SetPrinterUiMessage("下载中", "图片正在下载中...");
        ESP_LOGI(TAG, "Enqueue found image ok task_id=%d job_id=%s", static_cast<int>(task_id),
                 job_id.c_str());
        return true;
    }

    /** GET /api/print/client/{mac}/tasks（设备本地每 2s 扫列表用）。 */
    esp_err_t HttpGetPrinterTaskList(std::string* out_json) {
        if (out_json == nullptr) {
            return ESP_ERR_INVALID_ARG;
        }
        out_json->clear();
        auto network = GetNetwork();
        if (network == nullptr) {
            return ESP_ERR_INVALID_STATE;
        }
        const std::string mac_path = PrinterMacUrlPath();
        char url[320];
        snprintf(url, sizeof(url), PRINTER_MCP_TASKS_PATH_FMT, PRINTER_MCP_API_BASE, mac_path.c_str());
        ESP_LOGI(TAG, "Printer list GET url=%s", url);

        auto http = network->CreateHttp(1);
        http->SetHeader("Device-Id", SystemInfo::GetMacAddress().c_str());
        http->SetHeader("Client-Id", GetUuid().c_str());
        http->SetHeader("access_token", PRINTER_HTTP_TOKEN);
        http->SetHeader("Accept", "application/json");
        if (!http->Open("GET", url)) {
            ESP_LOGE(TAG, "Printer list GET open failed url=%s", url);
            return ESP_FAIL;
        }
        const int status = http->GetStatusCode();
        std::string body = http->ReadAll();
        http->Close();
        if (status < 200 || status >= 300) {
            ESP_LOGE(TAG, "Printer list GET http=%d len=%u url=%s", status,
                     static_cast<unsigned>(body.size()), url);
            return ESP_FAIL;
        }
        if (body.size() > PRINTER_IMAGE_WAIT_LIST_MAX) {
            body.resize(PRINTER_IMAGE_WAIT_LIST_MAX);
        }
        *out_json = std::move(body);
        return ESP_OK;
    }

    /** 轮询诊断：任务总数、最大 id、相对 baseline 的新增数。 */
    void SummarizePrinterListForWait(const std::string& json_text, size_t* out_count,
                                     int64_t* out_max_id, int* out_new_count) {
        if (out_count) {
            *out_count = 0;
        }
        if (out_max_id) {
            *out_max_id = 0;
        }
        if (out_new_count) {
            *out_new_count = 0;
        }
        cJSON* root = cJSON_Parse(json_text.c_str());
        if (root == nullptr) {
            return;
        }
        cJSON* arr = PrinterListArrayFromRoot(root);
        if (arr == nullptr) {
            cJSON_Delete(root);
            return;
        }
        std::set<int64_t> baseline;
        {
            std::lock_guard<std::mutex> lock(printer_image_wait_mutex_);
            baseline = printer_image_wait_baseline_ids_;
        }
        size_t n = 0;
        int64_t max_id = 0;
        int new_n = 0;
        const cJSON* item = nullptr;
        cJSON_ArrayForEach(item, arr) {
            if (!cJSON_IsObject(item)) {
                continue;
            }
            const cJSON* id_item = cJSON_GetObjectItem(item, "id");
            if (!cJSON_IsNumber(id_item)) {
                continue;
            }
            const int64_t task_id = static_cast<int64_t>(id_item->valuedouble);
            ++n;
            if (task_id > max_id) {
                max_id = task_id;
            }
            if (printer_image_wait_baseline_armed_.load() && baseline.count(task_id) == 0) {
                ++new_n;
                const cJSON* status = cJSON_GetObjectItem(item, "status");
                const cJSON* src = cJSON_GetObjectItem(item, "sourceType");
                const char* status_str =
                    (cJSON_IsString(status) && status->valuestring) ? status->valuestring : "(none)";
                const char* src_str =
                    (cJSON_IsString(src) && src->valuestring) ? src->valuestring : "(none)";
                ESP_LOGI(TAG, "Printer image-wait seen-new id=%d status=%s sourceType=%s",
                         static_cast<int>(task_id), status_str, src_str);
            }
        }
        cJSON_Delete(root);
        if (out_count) {
            *out_count = n;
        }
        if (out_max_id) {
            *out_max_id = max_id;
        }
        if (out_new_count) {
            *out_new_count = new_n;
        }
    }

    /** 用一份 list JSON 推进等待状态；命中则置 ready 并保存 url。 */
    int ApplyPrinterImageWaitListJson(const std::string& jobs_json, PrinterListReadyHit* out_hit,
                                      std::string* out_error) {
        if (!printer_image_wait_active_.load()) {
            if (out_error) {
                *out_error = "not_waiting";
            }
            return -1;
        }
        if (printer_image_wait_ready_.load()) {
            if (out_hit != nullptr) {
                std::lock_guard<std::mutex> lock(printer_image_wait_mutex_);
                out_hit->task_id = printer_image_wait_found_id_;
                out_hit->public_stream_url = printer_image_wait_found_url_;
            }
            return 1;
        }
        if (jobs_json.empty()) {
            if (out_error) {
                *out_error = "empty_jobs";
            }
            return -1;
        }

        if (!printer_image_wait_baseline_armed_.load()) {
            std::set<int64_t> baseline;
            if (!CollectPrinterListTaskIds(jobs_json, &baseline)) {
                if (out_error) {
                    *out_error = "baseline_json_parse";
                }
                return -1;
            }
            {
                std::lock_guard<std::mutex> lock(printer_image_wait_mutex_);
                printer_image_wait_baseline_ids_ = std::move(baseline);
            }
            printer_image_wait_baseline_armed_.store(true);
            ESP_LOGI(TAG, "Printer image-wait baseline armed count=%u",
                     static_cast<unsigned>(printer_image_wait_baseline_ids_.size()));
            return 0;
        }

        std::set<int64_t> baseline;
        std::string source_filter;
        {
            std::lock_guard<std::mutex> lock(printer_image_wait_mutex_);
            baseline = printer_image_wait_baseline_ids_;
            source_filter = printer_image_wait_source_type_;
        }
        PrinterListReadyHit hit;
        bool found = FindNewReadyPrinterJob(jobs_json, baseline, source_filter, &hit);
        if (!found && !source_filter.empty()) {
            /* sourceType 字段不一致时，放宽为任意新增 ready */
            found = FindNewReadyPrinterJob(jobs_json, baseline, "", &hit);
        }
        if (!found) {
            return 0;
        }
        {
            std::lock_guard<std::mutex> lock(printer_image_wait_mutex_);
            printer_image_wait_found_id_ = hit.task_id;
            printer_image_wait_found_url_ = hit.public_stream_url;
        }
        printer_image_wait_ready_.store(true);
        ESP_LOGI(TAG, "Printer image-wait hit task_id=%d source=%s url=%s",
                 static_cast<int>(hit.task_id), hit.source_type.c_str(),
                 hit.public_stream_url.c_str());
        if (out_hit != nullptr) {
            *out_hit = std::move(hit);
        }
        return 1;
    }

    void PrinterImageWaitTaskEntry() {
        ESP_LOGI(TAG, "Printer image-wait task running poll=%dms first_delay=%dms",
                 PRINTER_IMAGE_WAIT_POLL_MS, PRINTER_IMAGE_WAIT_FIRST_POLL_DELAY_MS);
        // Do not poll immediately: STT starts this task before TTS speaking state is set.
        // An early TCP connect steals WiFi from the websocket and causes mid-word repeats
        // like 「相 / 相关」.
        int64_t next_poll_us =
            esp_timer_get_time() + static_cast<int64_t>(PRINTER_IMAGE_WAIT_FIRST_POLL_DELAY_MS) * 1000;
        bool timed_out = false;
        unsigned poll_n = 0;
        int fail_backoff_ms = PRINTER_IMAGE_WAIT_POLL_MS;
        int64_t quiet_since_us = 0;

        while (!printer_image_wait_cancel_.load() && !printer_image_wait_ready_.load()) {
            int64_t deadline = 0;
            {
                std::lock_guard<std::mutex> lock(printer_image_wait_mutex_);
                deadline = printer_image_wait_deadline_us_;
            }
            if (esp_timer_get_time() >= deadline) {
                timed_out = true;
                break;
            }

            /* 禁止 AbortSpeaking：会打断云端 create_ai_image，导致列表永远没有新图 */

            // TCP connect to the printer API contends with the audio websocket.
            auto& app = Application::GetInstance();
            auto& audio = app.GetAudioService();
            const DeviceState state = app.GetDeviceState();
            const bool audio_busy =
                state == kDeviceStateSpeaking || state == kDeviceStateConnecting ||
                !audio.IsPlaybackIdle();
            if (audio_busy) {
                quiet_since_us = 0;
                // Keep pushing the deadline so a "due" poll cannot fire in the
                // tiny idle gap between TTS sentences.
                const int64_t defer =
                    esp_timer_get_time() + static_cast<int64_t>(PRINTER_IMAGE_WAIT_POLL_MS) * 1000;
                if (next_poll_us < defer) {
                    next_poll_us = defer;
                }
                vTaskDelay(pdMS_TO_TICKS(200));
                continue;
            }
            if (quiet_since_us == 0) {
                quiet_since_us = esp_timer_get_time();
            }
            if (esp_timer_get_time() - quiet_since_us <
                static_cast<int64_t>(PRINTER_IMAGE_WAIT_QUIET_MS) * 1000) {
                vTaskDelay(pdMS_TO_TICKS(100));
                continue;
            }

            const int64_t now = esp_timer_get_time();
            if (now >= next_poll_us) {
                ++poll_n;
                std::string list_json;
                if (HttpGetPrinterTaskList(&list_json) == ESP_OK) {
                    fail_backoff_ms = PRINTER_IMAGE_WAIT_POLL_MS;
                    next_poll_us = esp_timer_get_time() +
                                   static_cast<int64_t>(PRINTER_IMAGE_WAIT_POLL_MS) * 1000;
                    size_t list_n = 0;
                    int64_t max_id = 0;
                    int new_n = 0;
                    SummarizePrinterListForWait(list_json, &list_n, &max_id, &new_n);
                    const int rc = ApplyPrinterImageWaitListJson(list_json, nullptr, nullptr);
                    ESP_LOGI(TAG,
                             "Printer image-wait poll#%u rc=%d armed=%d ready=%d list=%u max_id=%d new=%d",
                             poll_n, rc, printer_image_wait_baseline_armed_.load() ? 1 : 0,
                             printer_image_wait_ready_.load() ? 1 : 0, static_cast<unsigned>(list_n),
                             static_cast<int>(max_id), new_n);
                } else {
                    fail_backoff_ms = std::min(fail_backoff_ms * 2, PRINTER_IMAGE_WAIT_FAIL_BACKOFF_MAX_MS);
                    next_poll_us = esp_timer_get_time() + static_cast<int64_t>(fail_backoff_ms) * 1000;
                    ESP_LOGW(TAG, "Printer image-wait poll#%u list GET failed, retry in %dms",
                             poll_n, fail_backoff_ms);
                }
            }
            vTaskDelay(pdMS_TO_TICKS(200));
        }

        printer_image_wait_active_.store(false);
        printer_image_wait_task_ = nullptr;

        if (printer_image_wait_cancel_.load()) {
            ClearPrinterImageWaitUi();
            ESP_LOGI(TAG, "Printer image-wait cancelled");
        } else if (printer_image_wait_ready_.load()) {
            /* 出图完成：等云端 MCP 调 show_confirm_qr 传 base64 上屏；提示扫码由 MCP 说 */
            SetPrinterUiMessage("出图完成", "图片已生成");
            ESP_LOGI(TAG, "Printer image-wait ready, waiting MCP show_confirm_qr");
        } else if (timed_out) {
            ClearPrinterImageWaitUi();
            SetPrinterUiMessage("超时", "出图等待超时");
            ESP_LOGW(TAG, "Printer image-wait timeout");
        }
        vTaskDelete(nullptr);
    }

    /**
     * 开始等待 AI 出图：屏幕「图片正在生成中...」，本地每 2s 扫任务列表。
     * 不在这里 AbortSpeaking，以免打断云端 create_ai_image。
     */
    bool StartPrinterImageWait(const std::string& baseline_jobs, const std::string& source_type,
                               int timeout_ms, std::string* out_error) {
        if (printer_image_wait_active_.load()) {
            SetPrinterUiMessage("生成中", "图片正在生成中...");
            if (out_error) {
                *out_error = "already_waiting";
            }
            return false;
        }

        std::set<int64_t> baseline;
        bool armed = false;
        if (!baseline_jobs.empty()) {
            if (!CollectPrinterListTaskIds(baseline_jobs, &baseline)) {
                if (out_error) {
                    *out_error = "baseline_json_parse";
                }
                return false;
            }
            armed = true;
        }
        if (timeout_ms <= 0) {
            timeout_ms = PRINTER_IMAGE_WAIT_TIMEOUT_MS;
        }
        {
            std::lock_guard<std::mutex> lock(printer_image_wait_mutex_);
            printer_image_wait_baseline_ids_ = std::move(baseline);
            printer_image_wait_source_type_ =
                source_type.empty() ? std::string("ai_image") : source_type;
            printer_image_wait_deadline_us_ =
                esp_timer_get_time() + static_cast<int64_t>(timeout_ms) * 1000;
            printer_image_wait_found_id_ = 0;
            printer_image_wait_found_url_.clear();
        }
        printer_image_wait_baseline_armed_.store(armed);

        /*
         * 新一轮出图开始时再清理上一单二维码。
         * 不要在 OnUserSpeechText 中无条件清理：STT 回调由主线程异步执行，
         * 可能晚于 show_confirm_qr，导致刚下载并显示的二维码被立即清掉。
         */
        if (!printer_confirm_qr_png_.empty()) {
            ClearPrinterConfirmQr();
            ESP_LOGI(TAG, "Previous confirm QR cleared on new image request");
        }
        printer_image_wait_cancel_.store(false);
        printer_image_wait_ready_.store(false);
        printer_image_wait_active_.store(true);
        SetPrinterUiMessage("生成中", "图片正在生成中...");

        BaseType_t ok = xTaskCreate(
            [](void* raw) {
                static_cast<LichuangDevBoard*>(raw)->PrinterImageWaitTaskEntry();
            },
            "prn_img_wait", 8192, this, 3, &printer_image_wait_task_);
        if (ok != pdPASS) {
            printer_image_wait_active_.store(false);
            printer_image_wait_task_ = nullptr;
            if (out_error) {
                *out_error = "task_create_failed";
            }
            return false;
        }

        ESP_LOGI(TAG, "Printer image-wait started UI+poll2s source=%s timeout_ms=%d armed=%d",
                 printer_image_wait_source_type_.c_str(), timeout_ms, armed ? 1 : 0);
        return true;
    }

    int PollPrinterImageWait(const std::string& jobs_json, PrinterListReadyHit* out_hit,
                             std::string* out_error) {
        return ApplyPrinterImageWaitListJson(jobs_json, out_hit, out_error);
    }

    void CancelPrinterImageWait() {
        if (!printer_image_wait_active_.load() && printer_image_wait_task_ == nullptr &&
            !printer_image_wait_ready_.load()) {
            return;
        }
        ESP_LOGI(TAG, "Printer image-wait cancel requested");
        printer_image_wait_cancel_.store(true);
        printer_image_wait_active_.store(false);
        printer_image_wait_ready_.store(false);
        ClearPrinterImageWaitUi();
    }

    void StartPrefetchTask(const PrinterJob& next) {
#if !PRINTER_PREFETCH_ENABLE
        (void)next;
        return;
#else
        if (printer_prefetch_pending_.load()) {
            return;
        }
        {
            std::lock_guard<std::mutex> lock(printer_prefetch_mutex_);
            ClearPrinterPrefetchLocked();
            printer_prefetch_.url = next.url;
            printer_prefetch_.job_id = next.job_id;
        }
        printer_prefetch_pending_.store(true);
        printer_prefetch_done_.store(false);
        xSemaphoreTake(printer_prefetch_done_sem_, 0);  // clear

        struct PrefetchArg {
            LichuangDevBoard* self;
            std::string url;
            std::string job_id;
        };
        auto* arg = new PrefetchArg{this, next.url, next.job_id};
        BaseType_t ok = xTaskCreate(
            [](void* raw) {
                std::unique_ptr<PrefetchArg> a(static_cast<PrefetchArg*>(raw));
                auto* self = a->self;
                PrinterBinBuffer buf;
                unsigned get_ms = 0;
                esp_err_t err = self->HttpGetPrinterBinIfFits(a->url, &buf, &get_ms);
                {
                    std::lock_guard<std::mutex> lock(self->printer_prefetch_mutex_);
                    if (err == ESP_OK && buf.body != nullptr &&
                        self->printer_prefetch_.url == a->url) {
                        self->ClearPrinterPrefetchLocked();
                        self->printer_prefetch_ = std::move(buf);
                        self->printer_prefetch_.job_id = a->job_id;
                        ESP_LOGI(TAG, "Printer prefetch stored job_id=%s bytes=%u",
                                 a->job_id.c_str(),
                                 static_cast<unsigned>(self->printer_prefetch_.length));
                    } else {
                        FreePrinterBin(&buf, get_ms, 0);
                        if (err == ESP_ERR_NO_MEM) {
                            ESP_LOGI(TAG, "Printer prefetch skipped for job_id=%s",
                                     a->job_id.c_str());
                        } else if (err != ESP_OK) {
                            ESP_LOGW(TAG, "Printer prefetch failed job_id=%s err=%s",
                                     a->job_id.c_str(), esp_err_to_name(err));
                        }
                    }
                }
                self->printer_prefetch_done_.store(true);
                self->printer_prefetch_pending_.store(false);
                xSemaphoreGive(self->printer_prefetch_done_sem_);
                vTaskDelete(nullptr);
            },
            "prn_prefetch", 8192, arg, 3, nullptr);
        if (ok != pdPASS) {
            delete arg;
            printer_prefetch_pending_.store(false);
            printer_prefetch_done_.store(true);
            xSemaphoreGive(printer_prefetch_done_sem_);
            ESP_LOGE(TAG, "Printer prefetch task create failed");
        }
#endif
    }

    bool TakePrefetchIfMatch(const PrinterJob& job, PrinterBinBuffer* out) {
        std::lock_guard<std::mutex> lock(printer_prefetch_mutex_);
        if (printer_prefetch_.body == nullptr || printer_prefetch_.url != job.url) {
            return false;
        }
        *out = std::move(printer_prefetch_);
        printer_prefetch_ = PrinterBinBuffer{};
        return true;
    }

    void PrinterWorkerLoop() {
        ESP_LOGI(TAG, "Printer worker loop running");
        while (true) {
            if (xSemaphoreTake(printer_job_sem_, portMAX_DELAY) != pdTRUE) {
                continue;
            }

            PrinterJob job;
            {
                std::lock_guard<std::mutex> lock(printer_job_mutex_);
                if (printer_job_queue_.empty()) {
                    continue;
                }
                job = printer_job_queue_.front();
                printer_job_queue_.pop_front();
                printer_current_url_ = job.url;
                printer_current_job_id_ = job.job_id;
                printer_current_task_id_ = job.task_id;
            }
            printer_worker_busy_.store(true);
            ESP_LOGI(TAG, "[%ums] Printer worker start task_id=%d job_id=%s url=%s",
                     static_cast<unsigned>(esp_timer_get_time() / 1000),
                     static_cast<int>(job.task_id), job.job_id.c_str(), job.url.c_str());

            if (printer_prefetch_pending_.load() && printer_prefetch_done_sem_ != nullptr) {
                xSemaphoreTake(printer_prefetch_done_sem_, pdMS_TO_TICKS(120000));
            }

            PrinterBinBuffer current;
            unsigned get_ms = 0;
            const bool from_prefetch = TakePrefetchIfMatch(job, &current);
            if (!from_prefetch) {
                {
                    std::lock_guard<std::mutex> lock(printer_prefetch_mutex_);
                    if (printer_prefetch_.body != nullptr && printer_prefetch_.url != job.url) {
                        ClearPrinterPrefetchLocked();
                    }
                }
                SetPrinterUiMessage("下载中", "图片正在下载中...");
                esp_err_t get_err = HttpGetPrinterBin(job.url, &current, &get_ms);
                if (get_err != ESP_OK) {
                    ESP_LOGE(TAG, "Printer worker GET failed task_id=%d job_id=%s err=%s",
                             static_cast<int>(job.task_id), job.job_id.c_str(),
                             esp_err_to_name(get_err));
                    SetPrinterUiMessage("下载失败", "图片下载失败");
                    PostPrinterTaskResult(job.task_id, PRINTER_RESULT_NOT_PRINTED);
                    {
                        std::lock_guard<std::mutex> lock(printer_job_mutex_);
                        printer_current_url_.clear();
                        printer_current_job_id_.clear();
                        printer_current_task_id_ = 0;
                    }
                    printer_worker_busy_.store(false);
                    continue;
                }
            } else {
                ESP_LOGI(TAG, "Printer worker using prefetch task_id=%d job_id=%s bytes=%u",
                         static_cast<int>(job.task_id), job.job_id.c_str(),
                         static_cast<unsigned>(current.length));
            }
            current.job_id = job.job_id;

            // Kick conditional prefetch of the next queued job while we print.
            PrinterJob next_job;
            bool have_next = false;
            {
                std::lock_guard<std::mutex> lock(printer_job_mutex_);
                if (!printer_job_queue_.empty()) {
                    next_job = printer_job_queue_.front();
                    have_next = true;
                }
            }
#if PRINTER_PREFETCH_ENABLE
            if (have_next) {
                StartPrefetchTask(next_job);
            }
#else
            (void)have_next;
            (void)next_job;
#endif

            SetPrinterUiMessage("打印中", "正在打印...");
            unsigned uart_ms = 0;
            esp_err_t print_err = PrintPrinterBin(current, &uart_ms);
            const bool aborted = printer_abort_req_.exchange(false);
            const bool deleted = printer_abort_as_deleted_.exchange(false);
            int result_status = PRINTER_RESULT_SUCCESS;
            if (print_err != ESP_OK) {
                ESP_LOGE(TAG, "Printer worker UART failed task_id=%d job_id=%s err=%s aborted=%d deleted=%d",
                         static_cast<int>(job.task_id), job.job_id.c_str(),
                         esp_err_to_name(print_err), aborted ? 1 : 0, deleted ? 1 : 0);
                result_status = deleted ? PRINTER_RESULT_NOT_PRINTED : PRINTER_RESULT_FAILED;
                SetPrinterUiMessage("打印失败", "打印失败");
            } else {
                SetPrinterUiMessage("打印完成", "打印完成！");
            }

#if PRINTER_PREFETCH_ENABLE
            if (have_next && printer_prefetch_pending_.load() &&
                printer_prefetch_done_sem_ != nullptr) {
                xSemaphoreTake(printer_prefetch_done_sem_, pdMS_TO_TICKS(120000));
            }
#endif

            FreePrinterBin(&current, get_ms, uart_ms);
            PostPrinterTaskResult(job.task_id, result_status);
            bool more_jobs = false;
            {
                std::lock_guard<std::mutex> lock(printer_job_mutex_);
                printer_current_url_.clear();
                printer_current_job_id_.clear();
                printer_current_task_id_ = 0;
                more_jobs = !printer_job_queue_.empty();
            }
            printer_worker_busy_.store(false);
            ESP_LOGI(TAG, "[%ums] Printer worker done task_id=%d job_id=%s result_status=%d",
                     static_cast<unsigned>(esp_timer_get_time() / 1000),
                     static_cast<int>(job.task_id), job.job_id.c_str(), result_status);
            if (more_jobs) {
#if PRINTER_PAPER_CONFIRM_ENABLE
                if (result_status == PRINTER_RESULT_SUCCESS) {
                    size_t remain = 0;
                    {
                        std::lock_guard<std::mutex> lock(printer_job_mutex_);
                        remain = PrinterQueueDepthLocked();
                    }
                    const esp_err_t conf_err = WaitPrinterPaperConfirm(remain);
                    if (conf_err == ESP_ERR_TIMEOUT) {
                        ESP_LOGW(TAG, "Paper confirm timeout: clear remaining queue as not printed");
                        PrinterAbort(/*as_deleted=*/true);
                        printer_abort_req_.store(false);
                        printer_abort_as_deleted_.store(false);
                        continue;
                    }
                    if (conf_err == ESP_ERR_INVALID_STATE || printer_abort_req_.load()) {
                        ESP_LOGW(TAG, "Paper confirm aborted");
                        printer_abort_req_.store(false);
                        printer_abort_as_deleted_.store(false);
                        continue;
                    }
                }
#endif
                /* 确认后再等 CTS/有纸，再 gap */
                const esp_err_t ready_err = WaitPrinterReadyForNextJob(PRINTER_NEXT_JOB_READY_MS);
                if (ready_err != ESP_OK) {
                    ESP_LOGW(TAG, "Printer not fully ready before next job: %s (continue)",
                             esp_err_to_name(ready_err));
                }
                if (PRINTER_JOB_GAP_MS > 0) {
                    vTaskDelay(pdMS_TO_TICKS(PRINTER_JOB_GAP_MS));
                }
            }
        }
    }

    size_t GetPrinterQueueDepth() {
        std::lock_guard<std::mutex> lock(printer_job_mutex_);
        return PrinterQueueDepthLocked();
    }

#if ENABLE_PRINTER_HTTP_TEST_PULL
    void StartPrinterHttpTestPullTask() {
        xTaskCreate(
            [](void* arg) {
                auto* self = static_cast<LichuangDevBoard*>(arg);
                vTaskDelay(pdMS_TO_TICKS(3000));
                std::string job_id;
                std::string error;
                size_t depth = 0;
                const bool ok = self->EnqueuePrinterJob(PRINTER_HTTP_TEST_PULL_URL, /*task_id=*/0,
                                                       &job_id, &error, &depth);
                ESP_LOGI(TAG,
                         "[%ums] Printer HTTP test enqueue: ok=%d job_id=%s depth=%u err=%s url=%s",
                         static_cast<unsigned>(esp_timer_get_time() / 1000), ok ? 1 : 0,
                         job_id.empty() ? "-" : job_id.c_str(), static_cast<unsigned>(depth),
                         error.empty() ? "-" : error.c_str(), PRINTER_HTTP_TEST_PULL_URL);
                vTaskDelete(nullptr);
            },
            "prn_http_test", 4096, this, 3, nullptr);
    }
#endif
#endif

    /** CTS 低 = 打印机可接收。上一单未走完纸时常为高，需等到空闲再发下一单。 */
    esp_err_t WaitPrinterCtsClear(int timeout_ms) {
        const int64_t deadline =
            esp_timer_get_time() + static_cast<int64_t>(timeout_ms) * 1000;
        int level = gpio_get_level(BOARD_UART0_CTS_PIN);
        if (level == 0) {
            return ESP_OK;
        }
        ESP_LOGI(TAG, "Printer wait CTS clear (now=%d), timeout=%dms", level, timeout_ms);
        while (esp_timer_get_time() < deadline) {
            level = gpio_get_level(BOARD_UART0_CTS_PIN);
            if (level == 0) {
                ESP_LOGI(TAG, "Printer CTS clear");
                return ESP_OK;
            }
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        ESP_LOGW(TAG, "Printer CTS still busy after %dms (level=%d)", timeout_ms,
                 gpio_get_level(BOARD_UART0_CTS_PIN));
        return ESP_ERR_TIMEOUT;
    }

    /**
     * 下一单开打前：CTS 空闲 + 状态非 printing（可选要求有纸）。
     * 仅看 CTS 不够：第一单 a4_done 时电机可能仍在走，第二单会被吞掉。
     */
    esp_err_t WaitPrinterReadyForNextJob(int timeout_ms = PRINTER_NEXT_JOB_READY_MS) {
        const bool require_paper = (PRINTER_NEXT_JOB_REQUIRE_PAPER != 0);
        ESP_LOGI(TAG, "Printer wait ready for next job: timeout=%dms require_paper=%d cts=%d",
                 timeout_ms, require_paper ? 1 : 0, gpio_get_level(BOARD_UART0_CTS_PIN));
        if (WaitPrinterCtsClear(timeout_ms) != ESP_OK) {
            return ESP_ERR_TIMEOUT;
        }
        const int64_t deadline = esp_timer_get_time() + static_cast<int64_t>(timeout_ms) * 1000;
        uint8_t last_b1 = 0xFF;
        unsigned idle_hits = 0;
        while (esp_timer_get_time() < deadline) {
#if ENABLE_PRINTER_HTTP_CLIENT
            if (printer_abort_req_.load()) {
                return ESP_ERR_INVALID_STATE;
            }
#endif
            uint8_t b1 = 0;
            uint8_t b2 = 0;
            esp_err_t err = QueryPrinterStatus(&b1, &b2, 500);
            if (err == ESP_OK) {
                if (b1 != last_b1) {
                    ESP_LOGI(TAG,
                             "Printer next-job status B1=0x%02X (no_paper=%d printing=%d a4_done=%d)",
                             b1, a4_proto_status_no_paper(b1) ? 1 : 0,
                             a4_proto_status_printing(b1) ? 1 : 0,
                             a4_proto_status_a4_done(b1) ? 1 : 0);
                    last_b1 = b1;
                }
                if (a4_proto_status_ready_for_next(b1, require_paper) &&
                    gpio_get_level(BOARD_UART0_CTS_PIN) == 0) {
                    idle_hits++;
                    if (idle_hits >= 3) {
                        ESP_LOGI(TAG, "Printer ready for next job (B1=0x%02X)", b1);
                        return ESP_OK;
                    }
                } else {
                    idle_hits = 0;
                }
            }
            vTaskDelay(pdMS_TO_TICKS(PRINTER_A4_STATUS_POLL_INTERVAL_MS));
        }
        ESP_LOGW(TAG, "Printer not ready for next job (last B1=0x%02X)", last_b1);
        return ESP_ERR_TIMEOUT;
    }

    esp_err_t WritePrinterRaw(const uint8_t* data, size_t length,
                              int tx_timeout_ms = PRINTER_UART_TX_TIMEOUT_MS) {
        size_t offset = 0;
        while (offset < length) {
            // 硬件流控：CTS 高=忙，先等到可发再 write，避免 FIFO 塞满后 wait_tx_done 超时
            if (WaitPrinterCtsClear(tx_timeout_ms) != ESP_OK) {
                return ESP_ERR_TIMEOUT;
            }
            const size_t chunk = std::min(length - offset, static_cast<size_t>(BOARD_UART0_TX_CHUNK));
            const int written = uart_write_bytes(BOARD_UART0_NUM, data + offset, chunk);
            if (written < 0) {
                return ESP_FAIL;
            }
            offset += static_cast<size_t>(written);
            const esp_err_t wait_err =
                uart_wait_tx_done(BOARD_UART0_NUM, pdMS_TO_TICKS(tx_timeout_ms));
            if (wait_err != ESP_OK) {
                ESP_LOGW(TAG, "Printer uart_wait_tx_done: %s cts=%d", esp_err_to_name(wait_err),
                         gpio_get_level(BOARD_UART0_CTS_PIN));
                return wait_err;
            }
        }
        return ESP_OK;
    }

    esp_err_t WaitPrinterAck(uint8_t expect_cmd, uint8_t* status_out, int timeout_ms) {
        uint8_t ack[4] = {};
        size_t got = 0;
        const int64_t deadline = esp_timer_get_time() + static_cast<int64_t>(timeout_ms) * 1000;
        while (got < sizeof(ack) && esp_timer_get_time() < deadline) {
            const int n = uart_read_bytes(BOARD_UART0_NUM, ack + got, sizeof(ack) - got,
                                          pdMS_TO_TICKS(50));
            if (n > 0) {
                got += static_cast<size_t>(n);
            }
        }
        if (got != sizeof(ack)) {
            ESP_LOGW(TAG, "Printer ACK timeout: got %u/4 expect_cmd=0x%02X",
                     static_cast<unsigned>(got), expect_cmd);
            return ESP_ERR_TIMEOUT;
        }
        ESP_LOGI(TAG, "Printer ACK: %02X %02X %02X %02X", ack[0], ack[1], ack[2], ack[3]);
        if (ack[0] != 0x10 || ack[1] != 0x22 || ack[2] != expect_cmd) {
            ESP_LOGW(TAG, "Printer ACK unexpected (want 10 22 %02X xx)", expect_cmd);
            return ESP_ERR_INVALID_RESPONSE;
        }
        if (status_out) {
            *status_out = ack[3];
        }
        return ESP_OK;
    }

    /** 等待固定长度应答（黑度/速度配置回包） */
    esp_err_t WaitPrinterBytes(uint8_t* out, size_t want, int timeout_ms) {
        size_t got = 0;
        const int64_t deadline = esp_timer_get_time() + static_cast<int64_t>(timeout_ms) * 1000;
        while (got < want && esp_timer_get_time() < deadline) {
            const int n = uart_read_bytes(BOARD_UART0_NUM, out + got, want - got, pdMS_TO_TICKS(50));
            if (n > 0) {
                got += static_cast<size_t>(n);
            }
        }
        return (got == want) ? ESP_OK : ESP_ERR_TIMEOUT;
    }

#if ENABLE_PRINTER_HTTP_CLIENT
    /** 发送黑度 10 02 15 57 01 D，应答 10 02 15 57 Rt */
    esp_err_t SendPrinterDensity(int density) {
        if (density < 0 || density > 4) {
            return ESP_ERR_INVALID_ARG;
        }
        if (!uart0_ready_) {
            return ESP_ERR_INVALID_STATE;
        }
        const uint8_t cmd[6] = {0x10, 0x02, 0x15, 0x57, 0x01, static_cast<uint8_t>(density)};
        std::lock_guard<std::mutex> lock(printer_uart_mutex_);
        printer_rx_paused_.store(true);
        vTaskDelay(pdMS_TO_TICKS(10));
        uart_flush_input(BOARD_UART0_NUM);
        const int wr = uart_write_bytes(BOARD_UART0_NUM, cmd, sizeof(cmd));
        if (wr != static_cast<int>(sizeof(cmd))) {
            printer_rx_paused_.store(false);
            return ESP_FAIL;
        }
        (void)uart_wait_tx_done(BOARD_UART0_NUM, pdMS_TO_TICKS(1000));
        uint8_t ack[5] = {};
        esp_err_t err = WaitPrinterBytes(ack, sizeof(ack), 1500);
        printer_rx_paused_.store(false);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Printer density ACK timeout");
            return err;
        }
        ESP_LOGI(TAG, "Printer density ACK: %02X %02X %02X %02X %02X",
                 ack[0], ack[1], ack[2], ack[3], ack[4]);
        if (ack[0] != 0x10 || ack[1] != 0x02 || ack[2] != 0x15 || ack[3] != 0x57) {
            return ESP_ERR_INVALID_RESPONSE;
        }
        if (ack[4] != 0x00) {
            return ESP_FAIL;
        }
        printer_density_.store(density);
        printer_pending_density_.store(-1);
        return ESP_OK;
    }

    /** 发送速度/质量 10 02 16 57 01 D，应答 10 02 16 57 Rt */
    esp_err_t SendPrinterSpeed(int speed) {
        if (speed < 0 || speed > 2) {
            return ESP_ERR_INVALID_ARG;
        }
        if (!uart0_ready_) {
            return ESP_ERR_INVALID_STATE;
        }
        const uint8_t cmd[6] = {0x10, 0x02, 0x16, 0x57, 0x01, static_cast<uint8_t>(speed)};
        std::lock_guard<std::mutex> lock(printer_uart_mutex_);
        printer_rx_paused_.store(true);
        vTaskDelay(pdMS_TO_TICKS(10));
        uart_flush_input(BOARD_UART0_NUM);
        const int wr = uart_write_bytes(BOARD_UART0_NUM, cmd, sizeof(cmd));
        if (wr != static_cast<int>(sizeof(cmd))) {
            printer_rx_paused_.store(false);
            return ESP_FAIL;
        }
        (void)uart_wait_tx_done(BOARD_UART0_NUM, pdMS_TO_TICKS(1000));
        uint8_t ack[5] = {};
        esp_err_t err = WaitPrinterBytes(ack, sizeof(ack), 1500);
        printer_rx_paused_.store(false);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Printer speed ACK timeout");
            return err;
        }
        ESP_LOGI(TAG, "Printer speed ACK: %02X %02X %02X %02X %02X",
                 ack[0], ack[1], ack[2], ack[3], ack[4]);
        if (ack[0] != 0x10 || ack[1] != 0x02 || ack[2] != 0x16 || ack[3] != 0x57) {
            return ESP_ERR_INVALID_RESPONSE;
        }
        if (ack[4] != 0x00) {
            return ESP_FAIL;
        }
        printer_speed_.store(speed);
        printer_pending_speed_.store(-1);
        return ESP_OK;
    }

    /** 在持有 printer_uart_mutex_ 时下发待生效的黑度/速度（分包间隙） */
    void ApplyPendingPrinterParamsLocked() {
        const int d = printer_pending_density_.exchange(-1);
        if (d >= 0 && d <= 4) {
            const uint8_t cmd[6] = {0x10, 0x02, 0x15, 0x57, 0x01, static_cast<uint8_t>(d)};
            uart_flush_input(BOARD_UART0_NUM);
            if (uart_write_bytes(BOARD_UART0_NUM, cmd, sizeof(cmd)) == static_cast<int>(sizeof(cmd))) {
                (void)uart_wait_tx_done(BOARD_UART0_NUM, pdMS_TO_TICKS(1000));
                uint8_t ack[5] = {};
                if (WaitPrinterBytes(ack, sizeof(ack), 1500) == ESP_OK && ack[4] == 0x00) {
                    printer_density_.store(d);
                    ESP_LOGI(TAG, "Printer density applied mid-job: %d", d);
                }
            }
        }
        const int s = printer_pending_speed_.exchange(-1);
        if (s >= 0 && s <= 2) {
            const uint8_t cmd[6] = {0x10, 0x02, 0x16, 0x57, 0x01, static_cast<uint8_t>(s)};
            uart_flush_input(BOARD_UART0_NUM);
            if (uart_write_bytes(BOARD_UART0_NUM, cmd, sizeof(cmd)) == static_cast<int>(sizeof(cmd))) {
                (void)uart_wait_tx_done(BOARD_UART0_NUM, pdMS_TO_TICKS(1000));
                uint8_t ack[5] = {};
                if (WaitPrinterBytes(ack, sizeof(ack), 1500) == ESP_OK && ack[4] == 0x00) {
                    printer_speed_.store(s);
                    ESP_LOGI(TAG, "Printer speed applied mid-job: %d", s);
                }
            }
        }
    }

    /** 分包间隙：响应暂停/中止；返回 false 表示应中止当前发送 */
    bool PrinterControlGateLocked() {
        while (printer_pause_req_.load() && !printer_abort_req_.load()) {
            printer_paused_.store(true);
            ApplyPendingPrinterParamsLocked();
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        printer_paused_.store(false);
        if (printer_abort_req_.load()) {
            return false;
        }
        ApplyPendingPrinterParamsLocked();
        return true;
    }

    void PrinterPause() {
        printer_pause_req_.store(true);
        ESP_LOGI(TAG, "Printer pause requested");
    }

    void PrinterResume() {
        printer_pause_req_.store(false);
        printer_paused_.store(false);
        ESP_LOGI(TAG, "Printer resume requested");
        /* 换纸等待中说「继续打印」也视为确认 */
        if (printer_awaiting_paper_confirm_.load()) {
            PrinterConfirmPaper();
        }
    }

    /** 用户确认已放好下一张纸：解除多单之间的等待。 */
    void PrinterConfirmPaper() {
        ESP_LOGI(TAG, "Printer paper confirm (awaiting=%d)",
                 printer_awaiting_paper_confirm_.load() ? 1 : 0);
        printer_awaiting_paper_confirm_.store(false);
        if (printer_paper_confirm_sem_ != nullptr) {
            xSemaphoreGive(printer_paper_confirm_sem_);
        }
    }

    /**
     * 上一单成功且队列仍有任务：语音提示换纸，等待确认后再开下一单。
     * 确认来源：MCP self.printer.confirm_paper / resume，或对话键。
     */
    esp_err_t WaitPrinterPaperConfirm(size_t remaining_jobs) {
        if (printer_paper_confirm_sem_ == nullptr) {
            return ESP_ERR_INVALID_STATE;
        }
        while (xSemaphoreTake(printer_paper_confirm_sem_, 0) == pdTRUE) {
        }

        printer_awaiting_paper_confirm_.store(true);
        ESP_LOGI(TAG, "Printer waiting paper confirm, remaining_jobs=%u",
                 static_cast<unsigned>(remaining_jobs));

        auto& app = Application::GetInstance();
        char prompt[192];
        snprintf(prompt, sizeof(prompt),
                 "这一份已经打印完成。还剩%u份，请放好新的打印纸后说「纸放好了」或「继续打印」，"
                 "也可以按一下对话键确认。",
                 static_cast<unsigned>(remaining_jobs));
        app.Alert("换纸", prompt, "printer");
        app.Schedule([prompt_str = std::string(prompt)]() {
            auto& a = Application::GetInstance();
            if (a.GetDeviceState() == kDeviceStateIdle) {
                a.ToggleChatState();
            }
            a.SendNotifyMessage(prompt_str, true);
        });

        const int64_t deadline =
            esp_timer_get_time() + static_cast<int64_t>(PRINTER_PAPER_CONFIRM_TIMEOUT_MS) * 1000;
        int64_t next_reprompt =
            esp_timer_get_time() + static_cast<int64_t>(PRINTER_PAPER_CONFIRM_REPROMPT_MS) * 1000;

        while (esp_timer_get_time() < deadline) {
            if (printer_abort_req_.load()) {
                printer_awaiting_paper_confirm_.store(false);
                ESP_LOGW(TAG, "Printer paper confirm aborted");
                return ESP_ERR_INVALID_STATE;
            }
            if (xSemaphoreTake(printer_paper_confirm_sem_, pdMS_TO_TICKS(200)) == pdTRUE) {
                printer_awaiting_paper_confirm_.store(false);
                if (printer_abort_req_.load()) {
                    app.DismissAlert();
                    ESP_LOGW(TAG, "Printer paper confirm aborted after signal");
                    return ESP_ERR_INVALID_STATE;
                }
                app.DismissAlert();
                ESP_LOGI(TAG, "Printer paper confirmed, continue next job");
                app.SendNotifyMessage("好的，开始打印下一份。", true);
                return ESP_OK;
            }
            if (esp_timer_get_time() >= next_reprompt) {
                next_reprompt = esp_timer_get_time() +
                                static_cast<int64_t>(PRINTER_PAPER_CONFIRM_REPROMPT_MS) * 1000;
                ESP_LOGI(TAG, "Printer paper confirm re-prompt");
                app.SendNotifyMessage(prompt, true);
            }
        }

        printer_awaiting_paper_confirm_.store(false);
        app.DismissAlert();
        app.SendNotifyMessage("等待换纸超时，后面的打印任务已取消，需要的话请再说一次打印。", true);
        ESP_LOGW(TAG, "Printer paper confirm timeout after %dms", PRINTER_PAPER_CONFIRM_TIMEOUT_MS);
        return ESP_ERR_TIMEOUT;
    }

    /**
     * 停止：清队列、清预取、中止当前发送；队列中未开打的任务 POST result_status=0。
     * as_deleted=true：当前正在打的任务也按未打印(0)上报（delete/清空语义）。
     */
    size_t PrinterAbort(bool as_deleted = false) {
        printer_abort_req_.store(true);
        printer_abort_as_deleted_.store(as_deleted);
        printer_pause_req_.store(false);
        printer_paused_.store(false);
        printer_awaiting_paper_confirm_.store(false);
        if (printer_paper_confirm_sem_ != nullptr) {
            xSemaphoreGive(printer_paper_confirm_sem_);
        }
        std::deque<PrinterJob> dropped;
        {
            std::lock_guard<std::mutex> lock(printer_job_mutex_);
            dropped.swap(printer_job_queue_);
        }
        for (const auto& j : dropped) {
            PostPrinterTaskResult(j.task_id, PRINTER_RESULT_NOT_PRINTED);
        }
        {
            std::lock_guard<std::mutex> lock(printer_prefetch_mutex_);
            ClearPrinterPrefetchLocked();
        }
        printer_prefetch_pending_.store(false);
        if (printer_prefetch_done_sem_ != nullptr) {
            xSemaphoreGive(printer_prefetch_done_sem_);
        }
        ESP_LOGI(TAG, "Printer abort: cleared_queue=%u", static_cast<unsigned>(dropped.size()));
        return dropped.size();
    }

    /**
     * 对接云端 delete_print_job：按 task_id 删除。
     * - 在队列中：移出并 POST result_status=0
     * - 正在打印该 id：中止当前 TX，worker POST result_status=0
     * - 预取命中：丢弃预取缓冲
     */
    bool DeletePrinterJobByTaskId(int64_t task_id, bool* out_was_printing, bool* out_was_queued,
                                  bool* out_cleared_prefetch) {
        if (out_was_printing) {
            *out_was_printing = false;
        }
        if (out_was_queued) {
            *out_was_queued = false;
        }
        if (out_cleared_prefetch) {
            *out_cleared_prefetch = false;
        }
        if (task_id <= 0) {
            return false;
        }

        bool found = false;
        PrinterJob removed{};
        bool is_current = false;
        {
            std::lock_guard<std::mutex> lock(printer_job_mutex_);
            if (printer_current_task_id_ == task_id) {
                is_current = true;
                found = true;
            }
            for (auto it = printer_job_queue_.begin(); it != printer_job_queue_.end(); ++it) {
                if (it->task_id == task_id) {
                    removed = *it;
                    printer_job_queue_.erase(it);
                    found = true;
                    if (out_was_queued) {
                        *out_was_queued = true;
                    }
                    break;
                }
            }
        }

        if (is_current) {
            printer_abort_as_deleted_.store(true);
            printer_abort_req_.store(true);
            printer_pause_req_.store(false);
            printer_paused_.store(false);
            if (out_was_printing) {
                *out_was_printing = true;
            }
            ESP_LOGI(TAG, "Printer delete_print_job: abort current task_id=%d",
                     static_cast<int>(task_id));
        }

        if (removed.task_id == task_id && !is_current) {
            PostPrinterTaskResult(task_id, PRINTER_RESULT_NOT_PRINTED);
            ESP_LOGI(TAG, "Printer delete_print_job: removed queued task_id=%d",
                     static_cast<int>(task_id));
        }

        {
            std::lock_guard<std::mutex> lock(printer_prefetch_mutex_);
            if (printer_prefetch_.body != nullptr) {
                // 预取无 task_id 字段时：当前单被删或队列项被删都清预取更安全
                if (is_current || removed.task_id == task_id) {
                    ClearPrinterPrefetchLocked();
                    if (out_cleared_prefetch) {
                        *out_cleared_prefetch = true;
                    }
                }
            }
        }
        if (out_cleared_prefetch && *out_cleared_prefetch) {
            printer_prefetch_pending_.store(false);
            if (printer_prefetch_done_sem_ != nullptr) {
                xSemaphoreGive(printer_prefetch_done_sem_);
            }
        }

        return found;
    }
#endif /* ENABLE_PRINTER_HTTP_CLIENT */

    /** A4 协议：查询状态 10 04 05 → B1 B2（短命令，不强制等 CTS，避免走纸忙时卡死） */
    esp_err_t QueryPrinterStatus(uint8_t* b1_out, uint8_t* b2_out, int timeout_ms = 500) {
        const uint8_t cmd[3] = {A4_PROTO_STATUS_B0, A4_PROTO_STATUS_B1, A4_PROTO_STATUS_B2};
        uart_flush_input(BOARD_UART0_NUM);
        const int written = uart_write_bytes(BOARD_UART0_NUM, cmd, sizeof(cmd));
        if (written != static_cast<int>(sizeof(cmd))) {
            return ESP_FAIL;
        }
        (void)uart_wait_tx_done(BOARD_UART0_NUM, pdMS_TO_TICKS(timeout_ms));
        uint8_t st[2] = {};
        size_t got = 0;
        const int64_t deadline = esp_timer_get_time() + static_cast<int64_t>(timeout_ms) * 1000;
        while (got < sizeof(st) && esp_timer_get_time() < deadline) {
            const int n = uart_read_bytes(BOARD_UART0_NUM, st + got, sizeof(st) - got,
                                          pdMS_TO_TICKS(50));
            if (n > 0) {
                got += static_cast<size_t>(n);
            }
        }
        if (got != sizeof(st)) {
            return ESP_ERR_TIMEOUT;
        }
        if (b1_out) {
            *b1_out = st[0];
        }
        if (b2_out) {
            *b2_out = st[1];
        }
        return ESP_OK;
    }

    /**
     * 说明书流程第 4 步：结束定位后轮询状态，直到 A4 打印完成（可选要求缺纸）。
     * 见 docs/printer-a4-protocol-v1.2.md
     */
    esp_err_t WaitPrinterA4PrintComplete(int timeout_ms = PRINTER_A4_STATUS_POLL_MS) {
        const bool require_no_paper = (PRINTER_A4_DONE_REQUIRE_NO_PAPER != 0);
        ESP_LOGI(TAG, "Printer A4 status poll: timeout=%dms require_no_paper=%d",
                 timeout_ms, require_no_paper ? 1 : 0);
        const int64_t deadline = esp_timer_get_time() + static_cast<int64_t>(timeout_ms) * 1000;
        uint8_t last_b1 = 0xFF;
        bool saw_a4_done = false;
        while (esp_timer_get_time() < deadline) {
#if ENABLE_PRINTER_HTTP_CLIENT
            if (printer_abort_req_.load()) {
                ESP_LOGW(TAG, "Printer A4 status poll aborted");
                return ESP_ERR_INVALID_STATE;
            }
            while (printer_pause_req_.load() && !printer_abort_req_.load()) {
                printer_paused_.store(true);
                vTaskDelay(pdMS_TO_TICKS(50));
            }
            printer_paused_.store(false);
#endif
            uint8_t b1 = 0;
            uint8_t b2 = 0;
            esp_err_t err = QueryPrinterStatus(&b1, &b2, 500);
            if (err == ESP_OK) {
                if (b1 != last_b1) {
                    ESP_LOGI(TAG,
                             "Printer status B1=0x%02X B2=0x%02X (no_paper=%d printing=%d a4_done=%d)",
                             b1, b2, a4_proto_status_no_paper(b1) ? 1 : 0,
                             a4_proto_status_printing(b1) ? 1 : 0,
                             a4_proto_status_a4_done(b1) ? 1 : 0);
                    last_b1 = b1;
                }
                if (a4_proto_status_a4_done(b1)) {
                    saw_a4_done = true;
                }
                /* a4_done 且仍 printing：继续等电机停，不能立刻开下一单 */
                if (a4_proto_status_job_complete(b1, require_no_paper)) {
                    ESP_LOGI(TAG, "Printer A4 job complete (B1=0x%02X)", b1);
                    return ESP_OK;
                }
                /* 已见 a4_done，随后回到空闲但位被清：也算完成 */
                if (saw_a4_done && !a4_proto_status_printing(b1) &&
                    !a4_proto_status_a4_done(b1)) {
                    ESP_LOGI(TAG, "Printer A4 job complete after settle (B1=0x%02X)", b1);
                    return ESP_OK;
                }
            }
            vTaskDelay(pdMS_TO_TICKS(PRINTER_A4_STATUS_POLL_INTERVAL_MS));
        }
        ESP_LOGW(TAG, "Printer A4 status poll timeout (last B1=0x%02X saw_a4_done=%d)",
                 last_b1, saw_a4_done ? 1 : 0);
        return ESP_ERR_TIMEOUT;
    }

    /**
     * A4 协议成帧发送（docs/printer-a4-protocol-v1.2.md）：
     *   10 22 81 30          前定位（须 ACK）
     *   10 22 00/04 W H L…  图像分包
     *   10 22 81 40          结束定位（须 ACK）
     *   再轮询 10 04 05 直至 A4 打完
     */
    esp_err_t WritePrinterJobFramed(const uint8_t* data, size_t length) {
        if (!uart0_ready_) {
            return ESP_ERR_INVALID_STATE;
        }
        if (data == nullptr || length == 0) {
            return ESP_ERR_INVALID_ARG;
        }

        std::lock_guard<std::mutex> lock(printer_uart_mutex_);
        printer_rx_paused_.store(true);
        vTaskDelay(pdMS_TO_TICKS(20));
        uart_flush_input(BOARD_UART0_NUM);

        // 上一单可能仍在走纸，CTS 忙会导致后续帧 uart_wait_tx_done TIMEOUT
        if (WaitPrinterCtsClear(PRINTER_CTS_WAIT_MS) != ESP_OK) {
            printer_rx_paused_.store(false);
            return ESP_ERR_TIMEOUT;
        }

        ESP_LOGI(TAG, "Printer framed TX begin (A4 v1.2): %u bytes first4=%02X %02X %02X %02X cts=%d",
                 static_cast<unsigned>(length), data[0], data[1], data[2], data[3],
                 gpio_get_level(BOARD_UART0_CTS_PIN));

        if (a4_proto_framed_offset(data, length) == (size_t)-1) {
            ESP_LOGW(TAG, "Printer job missing start 10 22 81 30");
        }
        if (!a4_proto_job_has_end_frame(data, length)) {
            ESP_LOGW(TAG, "Printer job missing end 10 22 81 40");
        }

#if ENABLE_PRINTER_HTTP_CLIENT
        // 开打前下发待生效黑度/速度
        ApplyPendingPrinterParamsLocked();
#endif

        size_t offset = 0;
        unsigned frame_index = 0;
        unsigned ack_ok = 0;
        unsigned ack_fail = 0;
        bool saw_end_ack = false;
        esp_err_t result = ESP_OK;

        while (offset < length) {
#if ENABLE_PRINTER_HTTP_CLIENT
            if (!PrinterControlGateLocked()) {
                ESP_LOGW(TAG, "Printer TX aborted at frame#%u offset=%u",
                         frame_index, static_cast<unsigned>(offset));
                result = ESP_ERR_INVALID_STATE;
                break;
            }
#endif
            const size_t pkt_len = a4_proto_packet_length(data + offset, length - offset);
            if (pkt_len == 0) {
                ESP_LOGE(TAG, "Printer bad frame at offset=%u remain=%u head=%02X %02X",
                         static_cast<unsigned>(offset),
                         static_cast<unsigned>(length - offset),
                         data[offset], offset + 1 < length ? data[offset + 1] : 0);
                result = ESP_ERR_INVALID_ARG;
                break;
            }

            const size_t cfg_len = a4_proto_config_cmd_length(data + offset, pkt_len);
            const uint8_t cmd = data[offset + 2];
            const bool is_end = a4_proto_is_ctrl_end(data + offset, pkt_len);
            const bool is_start = a4_proto_is_ctrl_start(data + offset, pkt_len);

            if (cfg_len == 0 && a4_proto_is_img_cmd(cmd) && pkt_len >= 9) {
                const uint16_t w = static_cast<uint16_t>(data[offset + 3]) |
                                   (static_cast<uint16_t>(data[offset + 4]) << 8);
                const uint16_t h = static_cast<uint16_t>(data[offset + 5]) |
                                   (static_cast<uint16_t>(data[offset + 6]) << 8);
                const uint16_t L = static_cast<uint16_t>(data[offset + 7]) |
                                   (static_cast<uint16_t>(data[offset + 8]) << 8);
                const size_t expect = static_cast<size_t>(w) * static_cast<size_t>(h);
                if (static_cast<size_t>(L) != expect) {
                    ESP_LOGW(TAG, "Printer img frame#%u L=%u != W*H=%u*%u",
                             frame_index, static_cast<unsigned>(L),
                             static_cast<unsigned>(w), static_cast<unsigned>(h));
                }
            }

            esp_err_t send_err = WritePrinterRaw(data + offset, pkt_len);
            if (send_err != ESP_OK) {
                ESP_LOGE(TAG, "Printer frame#%u send failed at offset=%u: %s",
                         frame_index, static_cast<unsigned>(offset), esp_err_to_name(send_err));
                result = send_err;
                break;
            }

            if (cfg_len == 6) {
                /* 黑度/速度：应答 10 02 15/16 57 Rt */
                uint8_t ack[5] = {};
                esp_err_t ack_err = WaitPrinterBytes(ack, sizeof(ack), 1500);
                if (ack_err == ESP_OK && ack[0] == 0x10 && ack[1] == 0x02 && ack[3] == 0x57 &&
                    ack[4] == 0x00) {
                    ack_ok++;
                    ESP_LOGI(TAG, "Printer config frame#%u %02X %02X ack=ok val=%u",
                             frame_index, data[offset + 2], data[offset + 3],
                             static_cast<unsigned>(data[offset + 5]));
                } else {
                    ack_fail++;
                    ESP_LOGW(TAG, "Printer config ACK miss/fail frame#%u", frame_index);
                    /* 不中断整单，继续打图像 */
                }
            } else if (cmd == A4_PROTO_CMD_CTRL) {
                uint8_t status = 0xFF;
                esp_err_t ack_err = WaitPrinterAck(A4_PROTO_CMD_CTRL, &status, PRINTER_A4_CTRL_ACK_MS);
                if (ack_err == ESP_OK) {
                    ack_ok++;
                    if (status != A4_PROTO_ACK_OK) {
                        ESP_LOGW(TAG, "Printer ctrl ACK status=0x%02X (frame#%u)", status, frame_index);
                    }
                    if (is_end) {
                        saw_end_ack = true;
                    }
                } else {
                    ack_fail++;
                    result = ack_err;
                    ESP_LOGE(TAG, "Printer ctrl %s ACK failed frame#%u: %s",
                             is_start ? "START(81 30)" : (is_end ? "END(81 40)" : "CTRL"),
                             frame_index, esp_err_to_name(ack_err));
                    break;
                }
                ESP_LOGI(TAG, "Printer ctrl frame#%u %s len=%u status=0x%02X ack=ok",
                         frame_index,
                         is_start ? "START" : (is_end ? "END" : "CTRL"),
                         static_cast<unsigned>(pkt_len), status);
            } else if ((frame_index % 20) == 0) {
                ESP_LOGI(TAG, "Printer data frame#%u len=%u offset=%u",
                         frame_index, static_cast<unsigned>(pkt_len),
                         static_cast<unsigned>(offset));
            }

            offset += pkt_len;
            frame_index++;
        }

        if (result == ESP_OK && offset == length && saw_end_ack) {
            // 说明书流程：结束定位 ACK 后轮询 10 04 05，确认 A4 打印完成
            esp_err_t poll_err = WaitPrinterA4PrintComplete(PRINTER_A4_STATUS_POLL_MS);
            if (poll_err != ESP_OK) {
                ESP_LOGE(TAG, "Printer A4 complete poll failed: %s (mark job failed)",
                         esp_err_to_name(poll_err));
                result = poll_err;
            }
            (void)WaitPrinterCtsClear(PRINTER_CTS_WAIT_MS);
        } else if (result == ESP_OK && a4_proto_job_has_end_frame(data, length) && !saw_end_ack) {
            ESP_LOGW(TAG, "Printer end frame present but END ACK missing");
            result = ESP_ERR_TIMEOUT;
        }

        printer_rx_paused_.store(false);
        ESP_LOGI(TAG, "Printer framed TX done: sent=%u/%u frames=%u ack_ok=%u ack_fail=%u end_ack=%d result=%s",
                 static_cast<unsigned>(offset), static_cast<unsigned>(length),
                 frame_index, ack_ok, ack_fail, saw_end_ack ? 1 : 0, esp_err_to_name(result));
        return result;
    }

    /** 将打印数据流分片写入 UART0 TX（原始流，无帧 ACK）。 */
    esp_err_t WritePrinterStream(const uint8_t* data, size_t length) {
        if (!uart0_ready_) {
            return ESP_ERR_INVALID_STATE;
        }
        if (data == nullptr && length > 0) {
            return ESP_ERR_INVALID_ARG;
        }
        if (length == 0) {
            return ESP_OK;
        }

        std::lock_guard<std::mutex> lock(printer_uart_mutex_);
        printer_rx_paused_.store(true);
        vTaskDelay(pdMS_TO_TICKS(20));
        uart_flush_input(BOARD_UART0_NUM);

        ESP_LOGI(TAG, "Printer UART0 TX begin: %u bytes, first4=%02X %02X %02X %02X, cts_level=%d",
                 static_cast<unsigned>(length),
                 length > 0 ? data[0] : 0, length > 1 ? data[1] : 0,
                 length > 2 ? data[2] : 0, length > 3 ? data[3] : 0,
                 gpio_get_level(BOARD_UART0_CTS_PIN));

        const esp_err_t err = WritePrinterRaw(data, length);
        printer_rx_paused_.store(false);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Printer UART0 TX failed: %s", esp_err_to_name(err));
            return err;
        }
        ESP_LOGI(TAG, "Printer UART0 TX stream done: %u bytes, cts_level=%d",
                 static_cast<unsigned>(length), gpio_get_level(BOARD_UART0_CTS_PIN));
        return ESP_OK;
    }

    esp_err_t WritePrinterStream(const std::string& data) {
        return WritePrinterStream(reinterpret_cast<const uint8_t*>(data.data()), data.size());
    }

    static esp_err_t DecodeBase64ToBytes(const std::string& input, std::string& output) {
        if (input.empty()) {
            output.clear();
            return ESP_OK;
        }
        size_t decoded_len = 0;
        int ret = mbedtls_base64_decode(
            nullptr, 0, &decoded_len,
            reinterpret_cast<const unsigned char*>(input.data()), input.size());
        if (ret != MBEDTLS_ERR_BASE64_BUFFER_TOO_SMALL) {
            return ESP_ERR_INVALID_ARG;
        }
        output.resize(decoded_len);
        ret = mbedtls_base64_decode(
            reinterpret_cast<unsigned char*>(output.data()), output.size(), &decoded_len,
            reinterpret_cast<const unsigned char*>(input.data()), input.size());
        if (ret != 0) {
            output.clear();
            return ESP_ERR_INVALID_ARG;
        }
        output.resize(decoded_len);
        return ESP_OK;
    }

    /** 打印机挂在 UART0：持续读 RX，文本/十六进制打到 log。 */
    void StartUart0RxLogTask() {
        PsramTaskCreate([](void* arg) {
            auto* board = static_cast<LichuangDevBoard*>(arg);
            uint8_t buf[256];
            char text[256];
            ESP_LOGI(TAG, "UART0 RX log task started (printer)");
            while (true) {
                if (board->printer_rx_paused_.load()) {
                    vTaskDelay(pdMS_TO_TICKS(20));
                    continue;
                }
                const int n = uart_read_bytes(BOARD_UART0_NUM, buf, sizeof(buf), pdMS_TO_TICKS(100));
                if (n <= 0) {
                    continue;
                }

                const int text_len = (n < static_cast<int>(sizeof(text) - 1)) ? n
                                                                              : static_cast<int>(sizeof(text) - 1);
                for (int i = 0; i < text_len; ++i) {
                    const uint8_t c = buf[i];
                    text[i] = (c >= 0x20 && c < 0x7f) ? static_cast<char>(c) : '.';
                }
                text[text_len] = '\0';
                ESP_LOGI(TAG, "UART0 RX %d bytes: %s", n, text);
                ESP_LOG_BUFFER_HEX_LEVEL(TAG, buf, n, ESP_LOG_INFO);
            }
        }, "uart0_rx_log", 3072, this, 1, nullptr);
    }
#endif

    void InitializeTools();

    /** 补光灯在 GPIO1 PWM 上，高电平点亮。 */
    bool IsFillLightOn() {
        return led_state;
    }

    /** 语音/MCP 灯控：GPIO1 PWM。 */
    void ApplyFillLightVoice(bool on) {
        if (power_ctrl_is_shutting_down()) {
            return;
        }
        const bool was_on = IsFillLightOn();
        ESP_LOGI(TAG, "voice light: was %s, set light %s",
                 was_on ? "ON" : "OFF", on ? "ON" : "OFF");

        if (led_) {
            if (on) {
                led_->SetBrightness(40);
                led_->TurnOn();
            } else {
                led_->TurnOff();
            }
            led_state = on;
        } else if (on) {
            ESP_LOGW(TAG, "GPIO fill light unavailable");
        }
    }

public:
    void SetCellularLowPower(bool enabled) override {
#if ENABLE_ML307_4G
        SetMl307UartLowPower(enabled);
#else
        (void)enabled;
#endif
    }

    LichuangDevBoard()
        : boot_button_(BOOT_BUTTON_GPIO, false, WIFI_MODE_SWITCH_HOLD_MS)
    {
        BOARD_LOCAL_BOOT_TRACE("TRACE: LichuangDevBoard ctor enter\n");
        if (LIGHT_CONTROL_GPIO != GPIO_NUM_NC) {
            gpio_config_t light_io = {};
            light_io.pin_bit_mask = 1ULL << LIGHT_CONTROL_GPIO;
            light_io.mode = GPIO_MODE_OUTPUT;
            light_io.pull_up_en = GPIO_PULLUP_DISABLE;
            light_io.pull_down_en = GPIO_PULLDOWN_DISABLE;
            light_io.intr_type = GPIO_INTR_DISABLE;
            gpio_config(&light_io);
            gpio_set_level(LIGHT_CONTROL_GPIO, 0);
        }
        gpio_config_t int_io = {};
        int_io.pin_bit_mask = 1ULL << EXT_IO_INT_GPIO;
        int_io.mode = GPIO_MODE_INPUT;
        int_io.pull_up_en = GPIO_PULLUP_ENABLE;
        int_io.pull_down_en = GPIO_PULLDOWN_DISABLE;
        int_io.intr_type = GPIO_INTR_DISABLE;
        gpio_config(&int_io);
        ESP_LOGI(TAG, "========== LichuangDevBoard Constructor START ==========");
        ESP_LOGI(TAG, "Board product: %s (pca9557=%d printer=%d 4g=%d led_btn=%d)",
                 BOARD_PRODUCT_NAME, ENABLE_PCA9557, ENABLE_BOARD_PRINTER,
                 ENABLE_ML307_4G, ENABLE_LED_BUTTON);
#if ENABLE_ML307_4G
        ResolveBootNetworkPreference();
#endif
        DetectBootChatKeyImmediately();
        LoadCachedLocation();
        
        ESP_LOGI(TAG, "[Step 01] Calling InitializeI2c()...");
        InitializeI2c();
        ESP_LOGI(TAG, "[Step 01] InitializeI2c() done");
        
        ESP_LOGI(TAG, "[Step 02] Calling InitializePca9557()...");
        // 启用摄像头时延后启动 PCA9557 轮询（摄像头释放 SCCB 后再启动）；
        // 不启用摄像头时直接启动运行时任务。
        InitializePca9557(ENABLE_CAMERA ? false : true);
        ESP_LOGI(TAG, "[Step 02] InitializePca9557() done");
        
        ESP_LOGI(TAG, "[Step 03] Calling InitializeSpi()...");
        InitializeSpi();
        ESP_LOGI(TAG, "[Step 03] InitializeSpi() done");
        
        ESP_LOGI(TAG, "[Step 04] Calling InitializeSt7789Display()...");
        InitializeSt7789Display();
        ESP_LOGI(TAG, "[Step 04] InitializeSt7789Display() done");
        
        // ESP_LOGI(TAG, "[Step 05] Calling InitializeTouch()...");
        // InitializeTouch();
        // ESP_LOGI(TAG, "[Step 05] InitializeTouch() done");
        
        ESP_LOGI(TAG, "[Step 06] Calling InitializeButtons()...");
        InitializeButtons();
        ESP_LOGI(TAG, "[Step 06] InitializeButtons() done");
        
#if ENABLE_CAMERA
        ESP_LOGI(TAG, "[Step 08] Calling InitializeCamera()...");
        InitializeCamera();   // 共享板级 I2C 总线（sccb-ng），不动总线
        ESP_LOGI(TAG, "[Step 08] InitializeCamera() done");

        // 摄像头探测（占用 SCCB）完成后再启动 PCA9557 轮询任务，避免初始化期争用。
        ESP_LOGI(TAG, "[Step 08b] Starting PCA9557 runtime tasks after camera...");
        StartPca9557RuntimeTasks();
        ESP_LOGI(TAG, "[Step 08b] PCA9557 runtime tasks done");
#else
        ESP_LOGW(TAG, "[Step 08] Camera DISABLED by ENABLE_CAMERA=0 (audio isolation test)");
#endif

        ESP_LOGI(TAG, "[Step 09] Calling InitializeLed()...");
        InitializeLed();
        ESP_LOGI(TAG, "[Step 09] InitializeLed() done");
        
        ESP_LOGI(TAG, "[Step 10] Calling InitializePowerManager()...");
        InitializePowerManager();
        ESP_LOGI(TAG, "[Step 10] InitializePowerManager() done");
#if ENABLE_PULSE_WAKE
        StartPulseWakeTask();
        ESP_LOGI(TAG, "[Step 10b] Pulse wake task started on GPIO%d", PULSE_WAKE_GPIO);
#endif

#if ENABLE_PCA9557
        power_ctrl_set_shutdown_callback([](void* arg) {
            auto* board = static_cast<LichuangDevBoard*>(arg);
            // Do not wait for Application::Schedule: 4G detect / OTA retry can
            // keep the main loop busy for tens of seconds.
            xTaskCreate([](void* p) {
                auto* b = static_cast<LichuangDevBoard*>(p);
                b->ShutdownForPowerOff();
                power_ctrl_finish_shutdown();
                s_power_off_guard = 0;
                /* 5V-IN 经二极管维持供电时主板还活着，停在充电界面。
                 * 这次长按的电源键要先松开，再按一次才开机。 */
                vTaskDelay(pdMS_TO_TICKS(300));
                ESP_LOGI(TAG, "power still on after IO4 LOW, enter charge-only");
                b->WaitPowerKeyReleased(5000);
                b->RunChargeOnlyMode(true);
            }, "pwr_off", 4096, board, 8, nullptr);
        }, this);
#endif
        
        ESP_LOGI(TAG, "[Step 11] Calling InitializeTools()...");
        InitializeTools();
        ESP_LOGI(TAG, "[Step 11] InitializeTools() done");
        
        ESP_LOGI(TAG, "[Step 12] Calling RestoreBrightness()...");
        if (power_manager_ && power_manager_->IsEmptyBatteryLocked()) {
            ApplyLowBatteryBacklight(true);
            ESP_LOGW(TAG, "[Step 12] empty-battery lock, keep min backlight");
        } else {
            GetBacklight()->RestoreBrightness();
        }
        ESP_LOGI(TAG, "[Step 12] RestoreBrightness() done");
        
        ESP_LOGI(TAG, "========== LichuangDevBoard Constructor END ==========");
        ArmWifiConfigIfRequested();
    }

    void PrepareNetworkStart() override {
        ArmWifiConfigIfRequested();
    }

    int GetWifiConnectTimeoutMs() override {
        return WifiBoard::GetWifiConnectTimeoutMs();
    }

    bool OnWifiConnectFailed() override {
#if ENABLE_ML307_4G
        ESP_LOGW(TAG, "WiFi not connected, keep selected WiFi (no 4G auto fallback)");
        return false;
#else
        return WifiBoard::OnWifiConnectFailed();
#endif
    }

#if ENABLE_ML307_4G
    void ReleaseCellularForProvisioning() override {
        DestroyMl307ForProvisioning();
    }

    void RestoreAfterProvisioning() override {
        ml307_release_requested_.store(false);
        if (!ml307_modem_ && !IsWifiConfigPendingOrActive()) {
            ESP_LOGI(TAG, "Restore ML307R after provisioning");
            StartMl307InitTask();
        }
    }
#endif

    void StartNetwork() override {
#if ENABLE_ML307_4G
        // 【唯一的“是否进配网”决策点】
        // 需求：任何时候切换 4G/WiFi 网络模式，都不允许进配网——切模式不是配网请求。
        // 唯一例外是“目标就是 WiFi 且从来没有配过网”，那时用户确实需要填 SSID/密码。
        //
        // 放在这里而不是各个触发点，是为了兜住所有上游路径（NVS 的 force_ap、
        // 开机按键电平、开机点击检测）：不管是谁把 wifi_config_mode_ 立起来的，
        // 只要本次重启来自切模式，就一律拦掉。
        if (wifi_config_mode_ && boot_from_network_switch_) {
            const bool target_is_4g = force_4g_.load();
            const auto& saved_ssid_list = SsidManager::GetInstance().GetSsidList();
            const bool has_saved_wifi = !saved_ssid_list.empty();
            if (target_is_4g || has_saved_wifi) {
                ESP_LOGW(TAG,
                         "忽略本次配网请求：本次重启来自网络模式切换（目标=%s，已保存 WiFi=%u 条）",
                         target_is_4g ? "4G" : "WiFi",
                         static_cast<unsigned>(saved_ssid_list.size()));
                wifi_config_mode_ = false;
            }
        }
        if (wifi_config_mode_) {
            // 用户明确要求配网（语音键 5s / 开机对话键 / force_ap）：配网界面必须走 WiFi。
            // NVS 里仍然是 4G，配网没成功时关机再开机就回到 4G 模式。
            if (force_4g_.load()) {
                force_4g_.store(false);
                prefer_network_.SetForce4g(false);
                ESP_LOGI(TAG, "StartNetwork: WiFi provisioning requested, 4G kept in NVS");
            }
            ArmWifiModeTrial();
        } else if (force_4g_.load()) {
            StartCellularOnlyNetwork();
            return;
        } else if (SsidManager::GetInstance().GetSsidList().empty()) {
            // WiFi 模式但一个 SSID 都没有：不弹配网，回到 4G 模式。
            ESP_LOGI(TAG, "StartNetwork: WiFi mode without saved SSID, back to 4G");
            PersistForce4g(true);
            StartCellularOnlyNetwork();
            return;
        }
        if (ShouldDeferMl307ForWifiConfig()) {
            ESP_LOGI(TAG, "StartNetwork: WiFi config, defer ML307R");
            WifiBoard::StartNetwork();
            if (!ml307_modem_ && !IsWifiConfigPendingOrActive()) {
                ESP_LOGI(TAG, "StartNetwork: WiFi config finished, initialize ML307R in background");
                StartMl307InitTask();
            }
            return;
        }
        if (!ml307_modem_) {
            ESP_LOGI(TAG, "StartNetwork: WiFi first, ML307 stays quiet until WiFi is up");
        }
        WifiBoard::StartNetwork();
        FinishWifiModeTrial(WifiStation::GetInstance().IsConnected());
#else
        WifiBoard::StartNetwork();
#endif
    }

#if ENABLE_ML307_4G
    void StartMl307BackupPrepareTask() {
        BaseType_t created = xTaskCreate([](void* arg) {
            auto* board = static_cast<LichuangDevBoard*>(arg);
            if (board->WaitForMl307Detected(ML307_DETECT_WAIT_MS)) {
                board->prefer_network_.SetModem(board->ml307_modem_.get());
                // WiFi 正在连服务器时再做 CFUN/PDP，LTE 射频会把 WiFi 的 TLS 握手冲掉。
                // 这里只确认模块在，然后休眠。真要切 4G 时再入网。
                if (!board->force_4g_.load() && WifiStation::GetInstance().IsConnected()) {
                    board->SleepMl307ForWifi();
                    ESP_LOGI(TAG, "WiFi in use, ML307 asleep without PDP");
                }
            } else {
                ESP_LOGW(TAG, "ML307R backup detect failed, WiFi only");
            }
            board->StartWifiLinkWatch();
            vTaskDelete(nullptr);
        }, "ml307_backup", 6144, this, 3, nullptr);
        if (created != pdPASS) {
            ESP_LOGE(TAG, "Failed to create ML307 backup task");
            StartWifiLinkWatch();
        }
    }
#endif

    void AfterNetworkReady() override {
#if ENABLE_ML307_4G
        ESP_LOGI(TAG, "AfterNetworkReady: initialize China Mobile ML307R");
        if (!ml307_modem_) {
            StartMl307InitTask();
        }
        if (!force_4g_.load() && WifiStation::GetInstance().IsConnected()) {
            // WiFi 已经能用：4G 只是备用，放到后台准备（检测、PDP、降到 115200 休眠要十几秒），
            // 不挡 OTA 和连服务器。
            StartMl307BackupPrepareTask();
            return;
        }
        if (WaitForMl307Detected(ML307_DETECT_WAIT_MS) &&
            EnsureCellularDataReady(ML307_NETWORK_TIMEOUT_MS)) {
            prefer_network_.SetModem(ml307_modem_.get());
            ESP_LOGI(TAG, "AfterNetworkReady: ML307R PDP ready force_4g=%d",
                     force_4g_.load() ? 1 : 0);
            if (force_4g_.load()) {
                StopWifiStationIfRunning();
            } else if (WifiStation::GetInstance().IsConnected()) {
                SleepMl307ForWifi();
                StartWifiLinkWatch();
            }
        } else if (force_4g_.load() && !ml307_modem_) {
            ESP_LOGW(TAG, "AfterNetworkReady: 4G module not detected, switch to WiFi");
            FallbackToWifiAfterCellularFailure(true);
        } else if (force_4g_.load()) {
            ESP_LOGW(TAG, "AfterNetworkReady: 4G module found but not registered, stay on 4G and retry");
            if (auto* display = GetDisplay()) {
                display->ShowNotification("4G仍在连接，请稍候...");
            }
            StartCellularSignalWatch();
            StartCellularRetryTask();
        } else if (WifiStation::GetInstance().IsConnected()) {
            StartWifiLinkWatch();
        }
#elif ENABLE_BOARD_PRINTER
        ESP_LOGI(TAG, "AfterNetworkReady: initialize UART0 printer (921600 8N1 CTS=GPIO2)");
        InitializeBoardUart0();
#if ENABLE_PRINTER_HTTP_CLIENT
        ESP_LOGI(TAG, "AfterNetworkReady: printer queue ready (list via cloud MCP, bin via HTTP)");
        EnsurePrinterWorkerStarted();
#if ENABLE_PRINTER_HTTP_TEST_PULL
        StartPrinterHttpTestPullTask();
#endif
#endif
#else
        ESP_LOGI(TAG, "AfterNetworkReady: UART0 unused on product %s", BOARD_PRODUCT_NAME);
#endif
    }

    NetworkInterface* GetNetwork() override {
#if ENABLE_ML307_4G
        prefer_network_.SetModem(ml307_modem_ ? ml307_modem_.get() : nullptr);
        prefer_network_.SetForce4g(force_4g_.load());
        return &prefer_network_;
#else
        return WifiBoard::GetNetwork();
#endif
    }

    bool IsLinkReady() const override {
#if ENABLE_ML307_4G
        if (prefer_network_.IsPreferCellular()) {
            return ml307_modem_ && ml307_modem_->network_ready();
        }
#endif
        return WifiStation::GetInstance().IsConnected();
    }

    std::string GetBoardJson() override {
#if ENABLE_ML307_4G
        if (prefer_network_.IsPreferCellular() && ml307_modem_) {
            std::string board_json = R"({)";
            board_json += R"("type":")" + std::string(BOARD_TYPE) + R"(",)";
            board_json += R"("name":")" + std::string(BOARD_NAME) + R"(",)";
            board_json += R"("revision":")" + ml307_rev_ + R"(",)";
            board_json += R"("carrier":")" + ml307_carrier_ + R"(",)";
            board_json += R"("csq":")" + std::to_string(ml307_csq_) + R"(",)";
            board_json += R"("imei":")" + ml307_imei_ + R"(",)";
            board_json += R"("iccid":")" + ml307_iccid_ + R"(",)";
            board_json += R"("mac":")" + SystemInfo::GetMacAddress() + R"(")";
            board_json += R"(})";
            return AddLocationToBoardJson(std::move(board_json));
        }
#endif
        return AddLocationToBoardJson(WifiBoard::GetBoardJson());
    }

    std::string GetLocationJson() const override {
        std::lock_guard<std::mutex> lock(location_mutex_);
        return location_json_;
    }

    const char* GetNetworkStateIcon() override {
#if ENABLE_ML307_4G
        if (prefer_network_.IsPreferCellular()) {
            if (!ml307_modem_) {
                return FONT_AWESOME_SIGNAL_OFF;
            }
            return CsqToSignalIcon(ml307_csq_);
        }
#endif
        return WifiBoard::GetNetworkStateIcon();
    }

    const char* GetNetworkTypeLabel() override {
#if ENABLE_ML307_4G
        return prefer_network_.IsPreferCellular() ? "4G" : nullptr;
#else
        return nullptr;
#endif
    }

    bool IsCellularNetwork() const override {
#if ENABLE_ML307_4G
        return IsUsingCellular();
#else
        return false;
#endif
    }

    std::string GetImei() const override {
#if ENABLE_ML307_4G
        return ml307_imei_;
#else
        return std::string();
#endif
    }

    std::string GetLocalIp() const override {
#if ENABLE_ML307_4G
        // 4G 走 ML307 内部协议栈，ESP32 侧没有这条链路的 IP 地址，
        // 由心跳模块按协议兜底传 127.0.0.1。
        if (prefer_network_.IsPreferCellular()) {
            return std::string();
        }
#endif
        if (WifiStation::GetInstance().IsConnected()) {
            return WifiStation::GetInstance().GetIpAddress();
        }
        return std::string();
    }

    void OnProtocolConnected() override {
#if ENABLE_ML307_4G
        server_link_reboot_cooldown_us_.store(0);
        AnnounceActiveNetwork();
        StartMl307Lbs();
#endif
    }

    void OnServerUnreachable() override {
#if ENABLE_ML307_4G
        StartServerLinkRecover();
#endif
    }

    virtual AudioCodec* GetAudioCodec() override {
        static bool codec_diag_done = false;
        if (!codec_diag_done) {
            DiagnoseCodecI2c(i2c_bus_, "before BoxAudioCodec init (once)");
            ESP_LOGI(TAG, "ES7210 fixed I2C addr: 7-bit=0x%02X, codec-dev 8-bit=0x%02X",
                     AUDIO_CODEC_ES7210_ADDR, (uint8_t)(AUDIO_CODEC_ES7210_ADDR << 1));
            codec_diag_done = true;
        }
#if ENABLE_PCA9557
        static XiaohuiAudioCodec audio_codec(
#else
        static BoxAudioCodec audio_codec(
#endif
            i2c_bus_, 
            AUDIO_INPUT_SAMPLE_RATE, 
            AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_MCLK, 
            AUDIO_I2S_GPIO_BCLK, 
            AUDIO_I2S_GPIO_WS, 
            AUDIO_I2S_GPIO_DOUT, 
            AUDIO_I2S_GPIO_DIN,
            GPIO_NUM_NC,
            AUDIO_CODEC_ES8311_ADDR, 
            (uint8_t)(AUDIO_CODEC_ES7210_ADDR << 1),
            AUDIO_INPUT_REFERENCE);
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }
    
    virtual Backlight* GetBacklight() override {
        static PwmBacklight backlight(DISPLAY_BACKLIGHT_PIN, DISPLAY_BACKLIGHT_OUTPUT_INVERT);
        return &backlight;
    }

    virtual Camera* GetCamera() override {
        return camera_;
    }

    virtual bool GetBatteryLevel(int& level, bool& charging, bool& discharging) override {
#if !ENABLE_BATTERY_ADC
        return false;
#endif
        charging = power_manager_->IsCharging();
        discharging = power_manager_->IsDischarging();
        level = power_manager_->GetBatteryLevel();
        return true;
    }

    bool HandleLowBatteryBootPolicy() override {
        if (power_manager_ == nullptr) {
            return false;
        }
#if !ENABLE_BATTERY_ADC
        return false;
#endif
        power_manager_->PrimeBatteryReading();
        if (!power_manager_->HasRawSoc()) {
            ESP_LOGW(TAG, "boot battery ADC not ready, allow start");
            return false;
        }

        const int raw_soc = power_manager_->GetRawBatteryLevel();
        if (raw_soc > 2) {
            power_manager_->ClearEmptyBatteryLock();
            if (raw_soc <= 5) {
                ApplyLowBatteryBacklight(true);
            } else {
                ApplyLowBatteryBacklight(false);
                GetBacklight()->RestoreBrightness();
            }
            ESP_LOGI(TAG, "boot battery raw=%d, allow start", raw_soc);
            return false;
        }

        ESP_LOGW(TAG, "block boot: raw SOC=%d", raw_soc);
        if (low_battery_shutdown_.exchange(true)) {
            return true;
        }
        ShutdownForLowBattery();
        return true;
    }

    void OnPhotoCaptured() override {
        // Photo job owns TF queueing now (see EnqueuePhotoTfSave).
    }

    void OnUserSpeechText(const std::string& text) override {
#if ENABLE_PRINTER_HTTP_CLIENT
        if (TextLooksLikeCancelImageWait(text)) {
            CancelPrinterImageWait();
            return;
        }
        /* 出图完成后用户说「打印/下载」→ 入队下载打印 */
        if (printer_image_wait_ready_.load() && TextLooksLikeConfirmPrint(text)) {
            if (TryEnqueueFoundImageJob()) {
                return;
            }
        }
        if (TextLooksLikeAiImageRequest(text)) {
            std::string err;
            StartPrinterImageWait("", "ai_image", PRINTER_IMAGE_WAIT_TIMEOUT_MS, &err);
        }
#else
        (void)text;
#endif
    }

    void OnAssistantSpeechText(const std::string& text) override {
#if ENABLE_PRINTER_HTTP_CLIENT
        /* 云端 create_ai_image：补启等待 UI，并开始压制后续闲聊 TTS（不打断出图本身） */
        if (text.find("create_ai_image") != std::string::npos) {
            std::string err;
            StartPrinterImageWait("", "ai_image", PRINTER_IMAGE_WAIT_TIMEOUT_MS, &err);
        }
#else
        (void)text;
#endif
    }

    bool ShouldKeepAudioChannelAlive() const override {
#if ENABLE_PRINTER_HTTP_CLIENT
        return printer_image_wait_active_.load() || printer_image_wait_ready_.load() ||
               printer_image_wait_task_ != nullptr;
#else
        return false;
#endif
    }
};

void LichuangDevBoard::InitializeTools() {
    auto& mcp_server = McpServer::GetInstance();

    // 中国移动灵犀 AI 平台心跳：仅用户可手动触发，便于不等待周期即可验证联通性
    mcp_server.AddUserOnlyTool("self.cmcc.report_heartbeat",
        "立即向中国移动灵犀 AI 泛终端管理平台上报一次设备心跳，并返回上报结果。",
        PropertyList(),
        [](const PropertyList& properties) -> ReturnValue {
            return CmccHeartbeat::GetInstance().ReportNow();
        });

    // 开灯
    mcp_server.AddTool("self.light.turn_on",
        "打开灯/开灯. MUST call this tool to turn on the light. Do not just say you will do it, actually call this tool.",
        PropertyList(),
        [this](const PropertyList& properties) -> ReturnValue {
            ApplyFillLightVoice(true);
            return true;
        });

    // 关灯
    mcp_server.AddTool("self.light.turn_off",
        "关闭灯/关灯. MUST call this tool to turn off the light. Do not just say you will do it, actually call this tool.",
        PropertyList(),
        [this](const PropertyList& properties) -> ReturnValue {
            ApplyFillLightVoice(false);
            return true;
        });

    // 调亮
    mcp_server.AddTool("self.light.increase_brightness",
        "调亮灯光/变亮一点/亮度调高. Increase light brightness by 20%. MUST call this tool to change brightness.",
        PropertyList(),
        [this](const PropertyList& properties) -> ReturnValue {
            if (led_) {
                led_->IncreaseBrightness(20);
            } else {
                ESP_LOGW(TAG, "GPIO fill light is unavailable; brightness control skipped");
            }
            ApplyFillLightVoice(true);
            return true;
        });

    // 调暗
    mcp_server.AddTool("self.light.decrease_brightness",
        "调暗灯光/变暗一点/亮度调低. Decrease light brightness by 20%. MUST call this tool to change brightness.",
        PropertyList(),
        [this](const PropertyList& properties) -> ReturnValue {
            if (led_) {
                led_->DecreaseBrightness(20);
            } else {
                ESP_LOGW(TAG, "GPIO fill light is unavailable; brightness control skipped");
            }
            return true;
        });

    // 获取灯光状态
    mcp_server.AddTool("self.light.get_state",
        "获取灯光状态/灯是开还是关/当前亮度是多少. Get the current light state and brightness.",
        PropertyList(),
        [this](const PropertyList& properties) -> ReturnValue {
            const bool on = IsFillLightOn();
            char json[64];
            snprintf(json, sizeof(json), "{\"power\": %s, \"brightness\": %d}",
                on ? "true" : "false", led_ ? led_->GetBrightness() : (on ? 40 : 0));
            return std::string(json);
        });

    // 设置屏幕亮度
    // mcp_server.AddTool("self.screen.set_brightness",
    //     "设置屏幕亮度/调整屏幕亮度. Set screen brightness (0-100). MUST call this tool to change screen brightness.",
    //     PropertyList({Property("brightness", kPropertyTypeInteger, 0, 100)}),
    //     [this](const PropertyList& properties) -> ReturnValue {
    //         int brightness = properties["brightness"].value<int>();
    //         if (brightness < 0) brightness = 0;
    //         if (brightness > 100) brightness = 100;
    //         GetBacklight()->SetBrightness(brightness, true);
    //         return true;
    //     });

    // 获取屏幕亮度
    mcp_server.AddTool("self.screen.get_brightness",
        "获取屏幕亮度/屏幕亮度是多少. Get current screen brightness.",
        PropertyList(),
        [this](const PropertyList& properties) -> ReturnValue {
            char json[64];
            snprintf(json, sizeof(json), "{\"brightness\": %d}",
                GetBacklight()->brightness());
            return std::string(json);
        });

#if !ENABLE_ML307_4G
#if ENABLE_PRINTER_HTTP_CLIENT
    // 云端先调 MCP get_list_print_jobs，再把整段 JSON 交给本工具入队（设备不再 HTTP 拉 list）。
    mcp_server.AddTool("self.printer.enqueue_jobs",
        "MUST call after cloud MCP get_list_print_jobs. "
        "Enqueue ready print jobs. Args: jobs = JSON array from get_list_print_jobs "
        "(each item: id, status, publicStreamUrl, ...). Only status=ready is queued. "
        "Device then GETs publicStreamUrl, prints UART0, POSTs result by id.",
        PropertyList({
            Property("jobs", kPropertyTypeString)
        }),
        [this](const PropertyList& properties) -> ReturnValue {
            const std::string jobs = properties["jobs"].value<std::string>();
            std::string error;
            const int n = EnqueuePrinterJobsFromListJson(jobs, &error);
            char json[256];
            snprintf(json, sizeof(json),
                     "{\"ok\":%s,\"queued\":%d,\"queue_depth\":%u,\"error\":\"%s\"}",
                     n >= 0 ? "true" : "false", n < 0 ? 0 : n,
                     static_cast<unsigned>(GetPrinterQueueDepth()),
                     error.empty() ? "" : error.c_str());
            return std::string(json);
        });

    // 出图等待：本地识别后显示「图片正在生成中...」，设备每2s拉列表；命中后语音询问是否下载打印。
    mcp_server.AddTool("self.printer.start_image_wait",
        "Optional (device auto-starts on user 生成图片 / create_ai_image). "
        "Shows '图片正在生成中...' and polls print task list every 2s. "
        "When a new ready image appears, device asks user whether to download and print.",
        PropertyList({
            Property("jobs", kPropertyTypeString, std::string("")),
            Property("source_type", kPropertyTypeString, std::string("ai_image")),
            Property("timeout_ms", kPropertyTypeInteger, PRINTER_IMAGE_WAIT_TIMEOUT_MS)
        }),
        [this](const PropertyList& properties) -> ReturnValue {
            const std::string jobs = properties["jobs"].value<std::string>();
            const std::string source_type = properties["source_type"].value<std::string>();
            const int timeout_ms = properties["timeout_ms"].value<int>();
            std::string error;
            const bool ok = StartPrinterImageWait(jobs, source_type, timeout_ms, &error);
            char json[256];
            snprintf(json, sizeof(json),
                     "{\"ok\":%s,\"waiting\":%s,\"error\":\"%s\"}",
                     ok ? "true" : "false",
                     printer_image_wait_active_.load() ? "true" : "false",
                     error.empty() ? "" : error.c_str());
            return std::string(json);
        });

    mcp_server.AddTool("self.printer.poll_image_wait",
        "Optional. Device already polls list every 2s. "
        "Cloud may also pass get_list_print_jobs JSON here.",
        PropertyList({
            Property("jobs", kPropertyTypeString)
        }),
        [this](const PropertyList& properties) -> ReturnValue {
            const std::string jobs = properties["jobs"].value<std::string>();
            PrinterListReadyHit hit;
            std::string error;
            const int rc = PollPrinterImageWait(jobs, &hit, &error);
            char json[384];
            if (rc < 0) {
                snprintf(json, sizeof(json),
                         "{\"ok\":false,\"ready\":false,\"waiting\":%s,\"error\":\"%s\"}",
                         printer_image_wait_active_.load() ? "true" : "false",
                         error.empty() ? "error" : error.c_str());
            } else if (rc == 0) {
                snprintf(json, sizeof(json),
                         "{\"ok\":true,\"ready\":false,\"waiting\":true}");
            } else {
                snprintf(json, sizeof(json),
                         "{\"ok\":true,\"ready\":true,\"waiting\":false,\"task_id\":%d,"
                         "\"source_type\":\"%s\",\"status\":\"%s\"}",
                         static_cast<int>(hit.task_id),
                         hit.source_type.c_str(), hit.status.c_str());
            }
            return std::string(json);
        });

    mcp_server.AddTool("self.printer.cancel_image_wait",
        "Cancel image-generation waiting UI.",
        PropertyList(),
        [this](const PropertyList& properties) -> ReturnValue {
            (void)properties;
            CancelPrinterImageWait();
            return std::string("{\"ok\":true,\"waiting\":false}");
        });

    mcp_server.AddTool("self.printer.confirm_found_print",
        "After image-wait finds a new ready AI image and asks the user, call this when user "
        "confirms download+print (用户说打印/下载/要). Enqueues the found task.",
        PropertyList(),
        [this](const PropertyList& properties) -> ReturnValue {
            (void)properties;
            const bool ok = TryEnqueueFoundImageJob();
            char json[192];
            snprintf(json, sizeof(json),
                     "{\"ok\":%s,\"ready\":%s,\"error\":\"%s\"}",
                     ok ? "true" : "false",
                     printer_image_wait_ready_.load() ? "true" : "false",
                     ok ? "" : "no_found_job");
            return std::string(json);
        });

    mcp_server.AddTool("self.printer.show_confirm_qr",
        "Show print-confirm QR on device LCD. Pass either: "
        "1) base64 = raw body from GET .../qrcode.base64, or "
        "2) url = full http(s) URL to qrcode.base64 (from get_ai_print_job_status), or "
        "3) status_json = full JSON returned by cloud get_ai_print_job_status "
        "(device logs all fields and shows QR if url present).",
        PropertyList({
            Property("base64", kPropertyTypeString, std::string("")),
            Property("url", kPropertyTypeString, std::string("")),
            Property("status_json", kPropertyTypeString, std::string(""))
        }),
        [this](const PropertyList& properties) -> ReturnValue {
            const std::string base64 = properties["base64"].value<std::string>();
            const std::string url = properties["url"].value<std::string>();
            const std::string status_json = properties["status_json"].value<std::string>();

            ESP_LOGI(TAG, "show_confirm_qr recv url_len=%u base64_len=%u status_json_len=%u",
                     static_cast<unsigned>(url.size()), static_cast<unsigned>(base64.size()),
                     static_cast<unsigned>(status_json.size()));
            if (!url.empty()) {
                ESP_LOGI(TAG, "show_confirm_qr url=%s", url.c_str());
            }

            bool ok = false;
            if (!status_json.empty()) {
                ok = ShowPrinterConfirmQrFromStatusJson(status_json);
            } else {
                const std::string& payload = !url.empty() ? url : base64;
                if (!payload.empty() &&
                    (payload.front() == '{' || payload.find("\"qrcode") != std::string::npos ||
                     payload.find("get_ai_print_job_status") != std::string::npos)) {
                    ok = ShowPrinterConfirmQrFromStatusJson(payload);
                } else {
                    ok = ShowPrinterConfirmQrBase64(payload);
                }
            }

            char json[192];
            snprintf(json, sizeof(json),
                     "{\"ok\":%s,\"error\":\"%s\"}",
                     ok ? "true" : "false",
                     ok ? "" : "decode_or_display_or_empty");
            return std::string(json);
        });

    mcp_server.AddTool("self.printer.log_ai_print_job_status",
        "Pass the JSON result of cloud MCP get_ai_print_job_status. "
        "Device logs every field (including qrcode url). Does not require display.",
        PropertyList({
            Property("status_json", kPropertyTypeString)
        }),
        [this](const PropertyList& properties) -> ReturnValue {
            const std::string status_json = properties["status_json"].value<std::string>();
            std::string qr_url;
            const bool parsed = HandleAiPrintJobStatusJson(status_json, &qr_url);
            char json[256];
            snprintf(json, sizeof(json),
                     "{\"ok\":%s,\"has_qrcode_url\":%s,\"qrcode_url\":\"%.160s\"}",
                     parsed ? "true" : "false",
                     qr_url.empty() ? "false" : "true",
                     qr_url.c_str());
            return std::string(json);
        });

    // 也可对 get_list_print_jobs 的每一项单独入队。
    mcp_server.AddTool("self.printer.print_url",
        "Enqueue one job from get_list_print_jobs item. "
        "Args: task_id = job.id, url = job.publicStreamUrl. Returns immediately; "
        "device GETs bin, prints, POSTs result_status.",
        PropertyList({
            Property("url", kPropertyTypeString),
            Property("task_id", kPropertyTypeInteger, 0)
        }),
        [this](const PropertyList& properties) -> ReturnValue {
            const std::string url = properties["url"].value<std::string>();
            const int64_t task_id = properties["task_id"].value<int>();
            std::string job_id;
            std::string error;
            size_t depth = 0;
            const bool ok = EnqueuePrinterJob(url, task_id, &job_id, &error, &depth);
            char json[384];
            snprintf(json, sizeof(json),
                     "{\"queued\":%s,\"task_id\":%d,\"job_id\":\"%s\",\"queue_depth\":%u,"
                     "\"error\":\"%s\"}",
                     ok ? "true" : "false", static_cast<int>(task_id),
                     job_id.empty() ? "" : job_id.c_str(), static_cast<unsigned>(depth),
                     error.empty() ? "" : error.c_str());
            return std::string(json);
        });
#endif

    mcp_server.AddTool("self.printer.get_status",
        "获取UART0打印机串口与打印队列状态. Get printer UART/queue/pause/density/speed status.",
        PropertyList(),
        [this](const PropertyList& properties) -> ReturnValue {
            (void)properties;
#if ENABLE_PRINTER_HTTP_CLIENT
            size_t depth = 0;
            std::string cur_url;
            std::string cur_job;
            int cur_task = 0;
            {
                std::lock_guard<std::mutex> lock(printer_job_mutex_);
                depth = PrinterQueueDepthLocked();
                cur_url = printer_current_url_;
                cur_job = printer_current_job_id_;
                cur_task = static_cast<int>(printer_current_task_id_);
            }
            if (cur_url.size() > 96) {
                cur_url.resize(96);
            }
            char json[704];
            snprintf(json, sizeof(json),
                     "{\"ready\":%s,\"mode\":\"http_client\",\"busy\":%s,"
                     "\"paused\":%s,\"pause_req\":%s,\"abort_req\":%s,"
                     "\"awaiting_paper\":%s,\"waiting_image\":%s,"
                     "\"density\":%d,\"speed\":%d,"
                     "\"queue_depth\":%u,\"prefetch_pending\":%s,"
                     "\"current_task_id\":%d,\"current_job_id\":\"%s\",\"current_url\":\"%s\","
                     "\"uart\":%d,\"baud\":%d,\"tx\":%d,\"rx\":%d,\"cts\":%d,\"cts_level\":%d}",
                     uart0_ready_ ? "true" : "false",
                     printer_worker_busy_.load() ? "true" : "false",
                     printer_paused_.load() ? "true" : "false",
                     printer_pause_req_.load() ? "true" : "false",
                     printer_abort_req_.load() ? "true" : "false",
                     printer_awaiting_paper_confirm_.load() ? "true" : "false",
                     printer_image_wait_active_.load() ? "true" : "false",
                     printer_density_.load(), printer_speed_.load(),
                     static_cast<unsigned>(depth),
                     printer_prefetch_pending_.load() ? "true" : "false",
                     cur_task, cur_job.c_str(), cur_url.c_str(),
                     static_cast<int>(BOARD_UART0_NUM),
                     BOARD_UART0_BAUD,
                     static_cast<int>(BOARD_UART0_TX_PIN),
                     static_cast<int>(BOARD_UART0_RX_PIN),
                     static_cast<int>(BOARD_UART0_CTS_PIN),
                     gpio_get_level(BOARD_UART0_CTS_PIN));
            return std::string(json);
#else
            char json[280];
            snprintf(json, sizeof(json),
                     "{\"ready\":%s,\"mode\":\"%s\",\"uart\":%d,\"baud\":%d,"
                     "\"tx\":%d,\"rx\":%d,\"cts\":%d,\"cts_level\":%d}",
                     uart0_ready_ ? "true" : "false",
#if ENABLE_PRINTER_HTTP_SERVER
                     "http_server",
#else
                     "uart_only",
#endif
                     static_cast<int>(BOARD_UART0_NUM),
                     BOARD_UART0_BAUD,
                     static_cast<int>(BOARD_UART0_TX_PIN),
                     static_cast<int>(BOARD_UART0_RX_PIN),
                     static_cast<int>(BOARD_UART0_CTS_PIN),
                     gpio_get_level(BOARD_UART0_CTS_PIN));
            return std::string(json);
#endif
        });

#if ENABLE_PRINTER_HTTP_CLIENT
    mcp_server.AddTool("self.printer.set_density",
        "设置打印黑度/浓度. Use when user says 太浅/太淡/太深/加深/颜色浅/字太淡. "
        "Args: density 0..4 (0 lightest, 4 darkest). Mid=2. "
        "If busy, applies between frames or while paused.",
        PropertyList({
            Property("density", kPropertyTypeInteger, 2, 0, 4)
        }),
        [this](const PropertyList& properties) -> ReturnValue {
            const int density = properties["density"].value<int>();
            char json[192];
            if (printer_worker_busy_.load() || printer_pause_req_.load()) {
                printer_pending_density_.store(density);
                snprintf(json, sizeof(json),
                         "{\"ok\":true,\"pending\":true,\"density\":%d}", density);
                return std::string(json);
            }
            const esp_err_t err = SendPrinterDensity(density);
            snprintf(json, sizeof(json),
                     "{\"ok\":%s,\"pending\":false,\"density\":%d,\"error\":\"%s\"}",
                     err == ESP_OK ? "true" : "false", density,
                     err == ESP_OK ? "" : esp_err_to_name(err));
            return std::string(json);
        });

    mcp_server.AddTool("self.printer.set_speed",
        "设置打印速度/质量. Use when user says 打慢点/打快点/质量差一点. "
        "Args: speed 0..2 (0 fastest/lowest quality, 2 slowest/best).",
        PropertyList({
            Property("speed", kPropertyTypeInteger, 1, 0, 2)
        }),
        [this](const PropertyList& properties) -> ReturnValue {
            const int speed = properties["speed"].value<int>();
            char json[192];
            if (printer_worker_busy_.load() || printer_pause_req_.load()) {
                printer_pending_speed_.store(speed);
                snprintf(json, sizeof(json),
                         "{\"ok\":true,\"pending\":true,\"speed\":%d}", speed);
                return std::string(json);
            }
            const esp_err_t err = SendPrinterSpeed(speed);
            snprintf(json, sizeof(json),
                     "{\"ok\":%s,\"pending\":false,\"speed\":%d,\"error\":\"%s\"}",
                     err == ESP_OK ? "true" : "false", speed,
                     err == ESP_OK ? "" : esp_err_to_name(err));
            return std::string(json);
        });

    mcp_server.AddTool("self.printer.pause",
        "暂停打印. Use when user says 暂停打印/先停一下/等等. "
        "Stops sending next UART frame; residual buffered paper may still move briefly.",
        PropertyList(),
        [this](const PropertyList& properties) -> ReturnValue {
            (void)properties;
            PrinterPause();
            return std::string("{\"ok\":true,\"paused\":true}");
        });

    mcp_server.AddTool("self.printer.resume",
        "继续打印. Use when user says 接着打/继续打印/恢复打印. "
        "Also confirms paper loaded when device is waiting between multi jobs.",
        PropertyList(),
        [this](const PropertyList& properties) -> ReturnValue {
            (void)properties;
            const bool was_awaiting = printer_awaiting_paper_confirm_.load();
            PrinterResume();
            char json[128];
            snprintf(json, sizeof(json),
                     "{\"ok\":true,\"paused\":false,\"paper_confirmed\":%s}",
                     was_awaiting ? "true" : "false");
            return std::string(json);
        });

    mcp_server.AddTool("self.printer.confirm_paper",
        "确认已放好打印纸，开始下一份. Use when device asked to load new paper and user says "
        "纸放好了/放好了/换好了/可以打了/继续打印/好了. "
        "Only needed between multi print jobs after a sheet finishes.",
        PropertyList(),
        [this](const PropertyList& properties) -> ReturnValue {
            (void)properties;
            const bool was_awaiting = printer_awaiting_paper_confirm_.load();
            PrinterConfirmPaper();
            char json[128];
            snprintf(json, sizeof(json),
                     "{\"ok\":true,\"awaiting_was\":%s,\"confirmed\":true}",
                     was_awaiting ? "true" : "false");
            return std::string(json);
        });

    // 与云端 MCP delete_print_job 同名能力：删单条或清空全部（不再单独提供 abort）。
    mcp_server.AddTool("self.printer.delete_print_job",
        "删除打印/停止打印/清空队列. Same tool for cloud delete_print_job and voice "
        "删除打印/停止打印/别打了/取消. "
        "Args: task_id = job.id to delete one job; omit or task_id=0 to abort current "
        "and clear entire queue. result_status=0 for removed/not-printed jobs.",
        PropertyList({
            Property("task_id", kPropertyTypeInteger, 0)
        }),
        [this](const PropertyList& properties) -> ReturnValue {
            const int64_t task_id = properties["task_id"].value<int>();
            char json[320];
            if (task_id <= 0) {
                // 停止并清空队列（含当前正在打的）→ 与「删除全部」同一 MCP
                const size_t cleared = PrinterAbort(/*as_deleted=*/true);
                snprintf(json, sizeof(json),
                         "{\"ok\":true,\"mode\":\"clear_all\",\"task_id\":0,"
                         "\"cleared_queue\":%u,\"queue_depth\":%u}",
                         static_cast<unsigned>(cleared),
                         static_cast<unsigned>(GetPrinterQueueDepth()));
                return std::string(json);
            }
            bool was_printing = false;
            bool was_queued = false;
            bool cleared_prefetch = false;
            const bool found =
                DeletePrinterJobByTaskId(task_id, &was_printing, &was_queued, &cleared_prefetch);
            snprintf(json, sizeof(json),
                     "{\"ok\":%s,\"mode\":\"by_id\",\"task_id\":%d,\"was_printing\":%s,"
                     "\"was_queued\":%s,\"cleared_prefetch\":%s,\"queue_depth\":%u}",
                     found ? "true" : "false", static_cast<int>(task_id),
                     was_printing ? "true" : "false", was_queued ? "true" : "false",
                     cleared_prefetch ? "true" : "false",
                     static_cast<unsigned>(GetPrinterQueueDepth()));
            return std::string(json);
        });
#endif
#endif

#if ENABLE_TF_CARD
    // TF 卡状态：懒挂载，避免开机直接抢占相机 VSYNC / I2C SCL/SDA 复用引脚
    mcp_server.AddTool("self.tf_card.get_status",
        "获取TF卡状态/SD卡状态. Returns TF card mount status, SPI pins and capacity when mounted.",
        PropertyList(),
        [this](const PropertyList& properties) -> ReturnValue {
            return tf_card_.StatusJson();
        });

    // 注意：TF 卡 SPI 物理复用 PCA9557 的 I2C 脚(GPIO12/13)，挂载期间电源键/音量键/
    // 补光灯/相机都不可用。因此绝不能常驻挂载——挂载必须是原子操作，用完立即卸载并归还总线。
    mcp_server.AddTool("self.tf_card.mount",
        "检测TF卡是否可用并返回状态. Verifies the TF card can be mounted and returns its status. "
        "It does NOT keep the card mounted (write/read/list are self-contained and mount on demand).",
        PropertyList(),
        [this](const PropertyList& properties) -> ReturnValue {
            (void)properties;
            // Manual tools run on the main loop; serialize against the photo
            // task / TF worker, which own the same GPIO12/13 bus.
            std::lock_guard<std::mutex> lock(photo_bus_mutex_);
            AcquireTfCardSharedPins();
            esp_err_t err = tf_card_.Mount();
            std::string result;
            if (err != ESP_OK) {
                char json[96];
                snprintf(json, sizeof(json), "{\"success\":false,\"error\":\"%s\"}", esp_err_to_name(err));
                result = json;
            } else {
                result = tf_card_.StatusJson();
            }
            tf_card_.Unmount();
            ReleaseTfCardSharedPins();
            return result;
        });

    // 安全兜底：无论如何都卸载并归还共享总线，恢复电源键/相机等外设。
    mcp_server.AddTool("self.tf_card.unmount",
        "卸载TF卡并恢复共享总线. Unmount the TF card and restore the shared bus (power key/camera).",
        PropertyList(),
        [this](const PropertyList& properties) -> ReturnValue {
            (void)properties;
            std::lock_guard<std::mutex> lock(photo_bus_mutex_);
            tf_card_.Unmount();
            ReleaseTfCardSharedPins();
            return true;
        });

    mcp_server.AddTool("self.tf_card.write_file",
        "写入TF卡文件. Args: path relative to /sdcard, content, format=text/json/base64/jpg/png/binary, append. "
        "Use base64/jpg/png/binary when storing image or other binary data.",
        PropertyList({
            Property("path", kPropertyTypeString),
            Property("content", kPropertyTypeString),
            Property("format", kPropertyTypeString, std::string("text")),
            Property("append", kPropertyTypeBoolean, false)
        }),
        [this](const PropertyList& properties) -> ReturnValue {
            std::lock_guard<std::mutex> lock(photo_bus_mutex_);
            std::string path = properties["path"].value<std::string>();
            std::string content = properties["content"].value<std::string>();
            std::string format = properties["format"].value<std::string>();
            bool append = properties["append"].value<bool>();
            bool was_mounted = tf_card_.IsMounted();
            if (!was_mounted) {
                AcquireTfCardSharedPins();
            }
            esp_err_t err = tf_card_.WriteFormattedFile(
                path, content, TfCardStorage::ParseFormat(format), append);
            if (!was_mounted) {
                tf_card_.Unmount();
                ReleaseTfCardSharedPins();
            }
            char json[160];
            snprintf(json, sizeof(json),
                     "{\"success\":%s,\"content_type\":\"%s\",\"error\":\"%s\"}",
                     err == ESP_OK ? "true" : "false",
                     TfCardStorage::GuessContentType(path),
                     err == ESP_OK ? "" : esp_err_to_name(err));
            return std::string(json);
        });

    mcp_server.AddTool("self.tf_card.read_text",
        "读取TF卡文本文件. Args: path relative to /sdcard, max_bytes up to 65536.",
        PropertyList({
            Property("path", kPropertyTypeString),
            Property("max_bytes", kPropertyTypeInteger, 4096, 1, 65536)
        }),
        [this](const PropertyList& properties) -> ReturnValue {
            std::lock_guard<std::mutex> lock(photo_bus_mutex_);
            std::string output;
            bool was_mounted = tf_card_.IsMounted();
            if (!was_mounted) {
                AcquireTfCardSharedPins();
            }
            esp_err_t err = tf_card_.ReadTextFile(
                properties["path"].value<std::string>(),
                static_cast<size_t>(properties["max_bytes"].value<int>()),
                output);
            if (!was_mounted) {
                tf_card_.Unmount();
                ReleaseTfCardSharedPins();
            }
            if (err != ESP_OK) {
                char json[96];
                snprintf(json, sizeof(json), "{\"success\":false,\"error\":\"%s\"}", esp_err_to_name(err));
                return std::string(json);
            }
            return output;
        });

    mcp_server.AddTool("self.tf_card.list",
        "列出TF卡目录. Args: path relative to /sdcard, empty or / for root.",
        PropertyList({
            Property("path", kPropertyTypeString, std::string("/"))
        }),
        [this](const PropertyList& properties) -> ReturnValue {
            std::lock_guard<std::mutex> lock(photo_bus_mutex_);
            std::string output;
            bool was_mounted = tf_card_.IsMounted();
            if (!was_mounted) {
                AcquireTfCardSharedPins();
            }
            esp_err_t err = tf_card_.ListDirectory(properties["path"].value<std::string>(), output);
            if (!was_mounted) {
                tf_card_.Unmount();
                ReleaseTfCardSharedPins();
            }
            if (err != ESP_OK) {
                char json[96];
                snprintf(json, sizeof(json), "{\"success\":false,\"error\":\"%s\"}", esp_err_to_name(err));
                return std::string(json);
            }
            return output;
        });
#endif

}

DECLARE_BOARD(LichuangDevBoard);
