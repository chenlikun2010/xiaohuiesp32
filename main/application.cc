#include "application.h"
#include "wake_echo.h"
#include "board.h"
#include "display.h"
#include "system_info.h"
#include "audio_codec.h"
#include "mqtt_protocol.h"
#include "websocket_protocol.h"
#include "assets/lang_config.h"
#include "mcp_server.h"
#include "http_new.h"
#include "cmcc_heartbeat.h"
#include "boards/xiaohuiwulala/Deepsleep.h"
#include "boards/xiaohuiwulala/config.h"
#if ENABLE_PCA9557
#include "boards/xiaohuiwulala/pca9557.h"
#include "boards/xiaohuiwulala/power_ctrl.h"
#endif

#include <cstring>
#include <esp_log.h>
#include <esp_rom_sys.h>
#include <esp_system.h>
#include <esp_heap_caps.h>
#if CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH
#include <esp_core_dump.h>
#endif
#include <cJSON.h>
#include <driver/gpio.h>
#include <driver/usb_serial_jtag.h>
#include <nvs.h>
#include <arpa/inet.h>
#include <font_awesome.h>
#include <time.h>

#define TAG "Application"

static bool ContainsXiaohuiWake(const std::string& text) {
    const std::string syllable = "小慧";
    const auto first = text.find(syllable);
    if (first == std::string::npos) {
        return false;
    }
    return text.find(syllable, first + syllable.size()) != std::string::npos;
}

static bool IsWakeWordOnlyEcho(const std::string& text) {
    return wake_echo::WakeOnly(text);
}

#if ENABLE_PCA9557
static bool IsChargerCharging() {
    if (!pca9557_is_initialized()) {
        return false;
    }
    uint16_t input = 0;
    if (pca9557_input_cache_valid()) {
        input = pca9557_get_input_cached();
    } else if (pca9557_read_input(&input) != ESP_OK) {
        return false;
    }
    /* TP4056 CHRG（FCA9555 P10）低=正在充电。 */
    return (input & (1U << PCA9557_PIN_CHARGING)) == 0;
}

static void SetPowerIndicatorForIdle(void) {
    if (!pca9557_is_initialized() || power_ctrl_is_shutting_down()) {
        return;
    }
    /* 充电中常亮，充满/未充电熄灭 */
    pca9557_indicator_set(IsChargerCharging());
}
#endif
#if ENABLE_BOOT_TRACE
#define APP_BOOT_TRACE(...) esp_rom_printf(__VA_ARGS__)
#else
#define APP_BOOT_TRACE(...) do {} while (0)
#endif
extern Timer_Task timer_tasks;

// 产品要求：除关机外，语音唤醒必须一直可用。空闲不再关麦、不再进入浅睡
// （浅睡会停掉 I2S/AFE，唤醒词无法识别）。改回省电策略时把这里置 false。
static constexpr bool kAlwaysOnVoiceWake = true;

static const char* const STATE_STRINGS[] = {
    "unknown",
    "starting",
    "configuring",
    "idle",
    "connecting",
    "listening",
    "speaking",
    "upgrading",
    "activating",
    "audio_testing",
    "fatal_error",
    "invalid_state"
};

Application::Application() {
    event_group_ = xEventGroupCreate();

#if CONFIG_PM_ENABLE
    // 待机降到 80MHz 省电。下限不能再低：APB 要保持 80MHz，ML307 串口才不掉波特率。
    esp_pm_config_t pm_config = {
        .max_freq_mhz = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ,
        .min_freq_mhz = 80,
        .light_sleep_enable = false,
    };
    esp_err_t pm_err = esp_pm_configure(&pm_config);
    if (pm_err == ESP_OK) {
        pm_err = esp_pm_lock_create(ESP_PM_CPU_FREQ_MAX, 0, "app_active", &cpu_full_lock_);
    }
    if (pm_err == ESP_OK) {
        esp_pm_lock_acquire(cpu_full_lock_);
        cpu_full_held_ = true;
    } else {
        ESP_LOGW(TAG, "DFS setup failed: %s", esp_err_to_name(pm_err));
    }
#endif

#if CONFIG_USE_DEVICE_AEC && CONFIG_USE_SERVER_AEC
#error "CONFIG_USE_DEVICE_AEC and CONFIG_USE_SERVER_AEC cannot be enabled at the same time"
#elif CONFIG_USE_DEVICE_AEC
    // Compile AEC support, but default OFF. Enabling with a bad REF channel
    // cancels near-end speech and breaks normal recognition.
    aec_mode_ = kAecOff;
#elif CONFIG_USE_SERVER_AEC
    aec_mode_ = kAecOnServerSide;
#else
    aec_mode_ = kAecOff;
#endif

    esp_timer_create_args_t clock_timer_args = {
        .callback = [](void* arg) {
            Application* app = (Application*)arg;
            xEventGroupSetBits(app->event_group_, MAIN_EVENT_CLOCK_TICK);
        },
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "clock_timer",
        .skip_unhandled_events = true
    };
    esp_timer_create(&clock_timer_args, &clock_timer_handle_);

    esp_timer_create_args_t caption_timer_args = {
        .callback = [](void* arg) {
            auto* app = static_cast<Application*>(arg);
            app->Schedule([app]() { app->UpdateSpeechCaption(); });
        },
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "caption_tick",
        .skip_unhandled_events = true,
    };
    esp_timer_create(&caption_timer_args, &speech_caption_timer_);
}

Application::~Application() {
    if (clock_timer_handle_ != nullptr) {
        esp_timer_stop(clock_timer_handle_);
        esp_timer_delete(clock_timer_handle_);
    }
    if (speech_caption_timer_ != nullptr) {
        esp_timer_stop(speech_caption_timer_);
        esp_timer_delete(speech_caption_timer_);
    }
    vEventGroupDelete(event_group_);
}

void Application::CheckNewVersion(Ota& ota) {
    const int MAX_RETRY = 10;
    int retry_count = 0;
    int retry_delay = 10; // 初始重试延迟为10秒

    auto& board = Board::GetInstance();
    ESP_LOGI(TAG, "Current device version: %s", ota.GetCurrentVersion().c_str());
    while (true) {
        SetDeviceState(kDeviceStateActivating);
        auto display = board.GetDisplay();
        display->SetStatus(Lang::Strings::CHECKING_NEW_VERSION);

        if (!ota.CheckVersion()) {
            retry_count++;
            if (retry_count >= MAX_RETRY) {
                ESP_LOGE(TAG, "Too many retries, exit version check");
                return;
            }

            char buffer[256];
            snprintf(buffer, sizeof(buffer), Lang::Strings::CHECK_NEW_VERSION_FAILED, retry_delay, ota.GetCheckVersionUrl().c_str());
            Alert(Lang::Strings::ERROR, buffer, "cloud_slash", Lang::Sounds::OGG_EXCLAMATION);

            ESP_LOGW(TAG, "Check new version failed, retry in %d seconds (%d/%d)", retry_delay, retry_count, MAX_RETRY);
            for (int i = 0; i < retry_delay; i++) {
                vTaskDelay(pdMS_TO_TICKS(1000));
                if (device_state_ == kDeviceStateIdle) {
                    break;
                }
            }
            retry_delay *= 2; // 每次重试后延迟时间翻倍
            continue;
        }
        retry_count = 0;
        retry_delay = 10; // 重置重试延迟时间

        if (ota.HasNewVersion()) {
            Alert(Lang::Strings::OTA_UPGRADE, Lang::Strings::UPGRADING, "download", Lang::Sounds::OGG_UPGRADE);

            vTaskDelay(pdMS_TO_TICKS(3000));

            SetDeviceState(kDeviceStateUpgrading);
            
            std::string message = std::string(Lang::Strings::NEW_VERSION) + ota.GetFirmwareVersion();
            display->SetChatMessage("system", message.c_str());

            board.SetPowerSaveMode(false);
            audio_service_.Stop();
            vTaskDelay(pdMS_TO_TICKS(1000));

            bool upgrade_success = ota.StartUpgrade([display](int progress, size_t speed) {
                std::thread([display, progress, speed]() {
                    char buffer[32];
                    snprintf(buffer, sizeof(buffer), "%d%% %uKB/s", progress, speed / 1024);
                    display->SetChatMessage("system", buffer);
                }).detach();
            });

            if (!upgrade_success) {
                // Upgrade failed, restart audio service and continue running
                ESP_LOGE(TAG, "Firmware upgrade failed, restarting audio service and continuing operation...");
                audio_service_.Start(); // Restart audio service
                board.SetPowerSaveMode(true); // Restore power save mode
                Alert(Lang::Strings::ERROR, Lang::Strings::UPGRADE_FAILED, "circle_xmark", Lang::Sounds::OGG_EXCLAMATION);
                vTaskDelay(pdMS_TO_TICKS(3000));
                // Continue to normal operation (don't break, just fall through)
            } else {
                // Upgrade success, reboot immediately
                ESP_LOGI(TAG, "Firmware upgrade successful, rebooting...");
                display->SetChatMessage("system", "Upgrade successful, rebooting...");
                vTaskDelay(pdMS_TO_TICKS(1000)); // Brief pause to show message
                Reboot();
                return; // This line will never be reached after reboot
            }
        }

        // No new version, mark the current version as valid
        ota.MarkCurrentVersionValid();
        if (!ota.HasActivationCode() && !ota.HasActivationChallenge()) {
            xEventGroupSetBits(event_group_, MAIN_EVENT_CHECK_NEW_VERSION_DONE);
            // Exit the loop if done checking new version
            break;
        }

        display->SetStatus(Lang::Strings::ACTIVATION);
        // Activation code is shown to the user and waiting for the user to input
        if (ota.HasActivationCode()) {
            ShowActivationCode(ota.GetActivationCode(), ota.GetActivationMessage());
        }

        // This will block the loop until the activation is done or timeout
        for (int i = 0; i < 10; ++i) {
            ESP_LOGI(TAG, "Activating... %d/%d", i + 1, 10);
            esp_err_t err = ota.Activate();
            if (err == ESP_OK) {
                // 200 只表示请求成功。服务端连续三次明确不再下发激活信息才算绑定完成，
                // 避免一次不完整/瞬时响应误显示“绑定完成”。
                bool confirmed = true;
                for (int confirm = 0; confirm < 3; ++confirm) {
                    if (!ota.CheckVersion() ||
                        ota.HasActivationCode() || ota.HasActivationChallenge()) {
                        confirmed = false;
                        break;
                    }
                    if (confirm < 2) {
                        vTaskDelay(pdMS_TO_TICKS(1000));
                    }
                }
                if (!confirmed) {
                    ESP_LOGW(TAG, "Device is not bound yet, keep activation page");
                    vTaskDelay(pdMS_TO_TICKS(3000));
                    continue;
                }
                Alert("SUCCESS", "绑定完成", "link", Lang::Sounds::OGG_BINDINGSUCCEEDED);
                xEventGroupSetBits(event_group_, MAIN_EVENT_CHECK_NEW_VERSION_DONE);
                vTaskDelay(pdMS_TO_TICKS(2000));
                // “link”使用独立图片控件，状态文字变化不会自动将其隐藏。
                display->SetEmotion("neutral");
                display->SetChatMessage("system", "");
                return;
            } else if (err == ESP_ERR_TIMEOUT) {
                vTaskDelay(pdMS_TO_TICKS(3000));
            } else {
                vTaskDelay(pdMS_TO_TICKS(10000));
            }
            if (device_state_ == kDeviceStateIdle) {
                break;
            }
        }
    }
}

void Application::ShowActivationCode(const std::string& code, const std::string& message) {
    struct digit_sound {
        char digit;
        const std::string_view& sound;
    };
    static const std::array<digit_sound, 10> digit_sounds{{
        digit_sound{'0', Lang::Sounds::OGG_0},
        digit_sound{'1', Lang::Sounds::OGG_1}, 
        digit_sound{'2', Lang::Sounds::OGG_2},
        digit_sound{'3', Lang::Sounds::OGG_3},
        digit_sound{'4', Lang::Sounds::OGG_4},
        digit_sound{'5', Lang::Sounds::OGG_5},
        digit_sound{'6', Lang::Sounds::OGG_6},
        digit_sound{'7', Lang::Sounds::OGG_7},
        digit_sound{'8', Lang::Sounds::OGG_8},
        digit_sound{'9', Lang::Sounds::OGG_9}
    }};

   std::string digit_message;
    for (char c : message) {
        if (c >= '0' && c <= '9') {
            digit_message += c;
        }
    }
    // 没有配网界面（4G 模式）时，这里是用户唯一能看到绑定码和 MAC 的地方。
    std::string activation_hint = digit_message;
    const std::string mac = SystemInfo::GetMacAddress();
    // 320px 屏宽放得下 "MAC 3c:0f:02:c8:7a:f8" 一整行；拆成两行会把
    // "02" 和 "c8" 之间的冒号切掉，看起来像漏了一个冒号。
    activation_hint += "\nMAC ";
    activation_hint += mac;
    Alert(Lang::Strings::ACTIVATION, activation_hint.c_str(), "link", Lang::Sounds::OGG_SECONDSTEP);

    for (const auto& digit : code) {
        auto it = std::find_if(digit_sounds.begin(), digit_sounds.end(),
            [digit](const digit_sound& ds) { return ds.digit == digit; });
        if (it != digit_sounds.end()) {
            audio_service_.PlaySound(it->sound);
        }
    }
}

void Application::Alert(const char* status, const char* message, const char* emotion, const std::string_view& sound) {
    ESP_LOGW(TAG, "Alert [%s] %s: %s", emotion, status, message);
    auto display = Board::GetInstance().GetDisplay();
    display->SetStatus(status);
    display->SetEmotion(emotion);
    display->SetChatMessage("system", message);
    if (!sound.empty()) {
        audio_service_.PlaySound(sound);
    }
}

void Application::DismissAlert() {
    if (device_state_ == kDeviceStateIdle) {
        auto display = Board::GetInstance().GetDisplay();
        display->SetStatus(Lang::Strings::STANDBY);
        display->SetEmotion("neutral");
        display->SetChatMessage("system", "");
    }
}

void Application::ToggleChatState() {
    if (device_state_ == kDeviceStateActivating) {
        SetDeviceState(kDeviceStateIdle);
        return;
    } else if (device_state_ == kDeviceStateWifiConfiguring) {
        audio_service_.EnableAudioTesting(true);
        SetDeviceState(kDeviceStateAudioTesting);
        return;
    } else if (device_state_ == kDeviceStateAudioTesting) {
        audio_service_.EnableAudioTesting(false);
        SetDeviceState(kDeviceStateWifiConfiguring);
        return;
    }

    if (!protocol_) {
        ESP_LOGE(TAG, "Protocol not initialized");
        return;
    }

    if (device_state_ == kDeviceStateIdle) {
        Schedule([this]() {
            if (device_state_ != kDeviceStateIdle) {
                return;
            }
            NoteUserWake();
            CancelPendingIdle();
            audio_service_.BeginListenPreRollCapture();
            if (!protocol_->IsAudioChannelOpened()) {
                SetDeviceState(kDeviceStateConnecting);
                if (!protocol_->OpenAudioChannel()) {
                    audio_service_.CancelListenPreRollCapture();
                    Board::GetInstance().SetCellularLowPower(false);
                    Board::GetInstance().OnServerUnreachable();
                    ESP_LOGW(TAG, "Chat key connect failed, back to idle");
                    SetDeviceState(kDeviceStateIdle);
                    return;
                }
            }
            SetListeningMode(PrepareListeningModeForChat());
        });
    } else if (device_state_ == kDeviceStateConnecting) {
        Schedule([this]() {
            if (device_state_ == kDeviceStateConnecting) {
                audio_service_.CancelListenPreRollCapture();
                SetDeviceState(kDeviceStateIdle);
            }
        });
    } else if (device_state_ == kDeviceStateSpeaking) {
        Schedule([this]() {
            CancelPendingIdle();
            AbortSpeaking(kAbortReasonNone);
        });
    } else if (device_state_ == kDeviceStateListening) {
        Schedule([this]() {
            CancelPendingIdle();
            // ToggleChatState();
            // protocol_->CloseAudioChannel();
            // 停止音频处理。待机靠 IO9 唤醒，不恢复命令词识别。
            audio_service_.EnableVoiceProcessing(false);
            audio_service_.EnableWakeWordDetection(false);
        
        // 关闭音频通道
        if (protocol_) {
            protocol_->CloseAudioChannel();
        }
        // 直接切换到待命状态
        SetDeviceState(kDeviceStateIdle);
        });
    }
}

void Application::StartListening() {
    if (device_state_ == kDeviceStateActivating) {
        SetDeviceState(kDeviceStateIdle);
        return;
    } else if (device_state_ == kDeviceStateWifiConfiguring) {
        audio_service_.EnableAudioTesting(true);
        SetDeviceState(kDeviceStateAudioTesting);
        return;
    }

    if (!protocol_) {
        ESP_LOGE(TAG, "Protocol not initialized");
        return;
    }
    
    if (device_state_ == kDeviceStateIdle) {
        Schedule([this]() {
            audio_service_.BeginListenPreRollCapture();
            if (!protocol_->IsAudioChannelOpened()) {
                SetDeviceState(kDeviceStateConnecting);
                if (!protocol_->OpenAudioChannel()) {
                    audio_service_.CancelListenPreRollCapture();
                    Board::GetInstance().OnServerUnreachable();
                    SetDeviceState(kDeviceStateIdle);
                    return;
                }
            }
            SetListeningMode(kListeningModeManualStop);
        });
    } else if (device_state_ == kDeviceStateSpeaking) {
        Schedule([this]() {
            AbortSpeaking(kAbortReasonNone);
            SetListeningMode(kListeningModeManualStop);
        });
    }
}

void Application::StopListening() {
    if (device_state_ == kDeviceStateAudioTesting) {
        audio_service_.EnableAudioTesting(false);
        SetDeviceState(kDeviceStateWifiConfiguring);
        return;
    }

    const std::array<int, 3> valid_states = {
        kDeviceStateListening,
        kDeviceStateSpeaking,
        kDeviceStateIdle,
    };
    // If not valid, do nothing
    if (std::find(valid_states.begin(), valid_states.end(), device_state_) == valid_states.end()) {
        return;
    }

    Schedule([this]() {
        if (device_state_ == kDeviceStateListening) {
            protocol_->SendStopListening();
            SetDeviceState(kDeviceStateIdle);
        }
    });
}

// 待机浅睡时 USB 串口是断的，复位现场只能存进 NVS，插上 USB 后再打印。
namespace {

constexpr const char* kResetLogNs = "rstlog";
constexpr const char* kResetLogKey = "hist";
constexpr int kResetLogDepth = 8;
constexpr int kResetLogBtDepth = 8;

struct ResetRecord {
    uint32_t boot_no;
    uint8_t reason;
    uint8_t has_session;
    uint8_t stage;
    uint8_t bt_depth;
    uint32_t wakes;
    uint32_t sessions;
    uint32_t prev_uptime_s;
    uint32_t crash_pc;
    uint32_t crash_cause;
    uint32_t crash_vaddr;
    char crash_task[16];
    uint32_t bt[kResetLogBtDepth];
};

struct ResetHistory {
    uint32_t boot_no;
    uint8_t count;
    uint8_t next;
    uint8_t reserved[2];
    ResetRecord records[kResetLogDepth];
};

const char* ResetReasonName(uint32_t reason) {
    static const char* const kReasons[] = {
        "UNKNOWN", "POWERON", "EXT", "SW", "PANIC", "INT_WDT", "TASK_WDT", "WDT",
        "DEEPSLEEP", "BROWNOUT", "SDIO", "USB", "JTAG", "EFUSE", "PWR_GLITCH", "CPU_LOCKUP",
    };
    return reason < sizeof(kReasons) / sizeof(kReasons[0]) ? kReasons[reason] : "?";
}

bool LoadResetHistory(ResetHistory& history) {
    memset(&history, 0, sizeof(history));
    nvs_handle_t handle;
    if (nvs_open(kResetLogNs, NVS_READONLY, &handle) != ESP_OK) {
        return false;
    }
    size_t size = sizeof(history);
    esp_err_t err = nvs_get_blob(handle, kResetLogKey, &history, &size);
    nvs_close(handle);
    if (err != ESP_OK || size != sizeof(history) || history.count > kResetLogDepth ||
        history.next >= kResetLogDepth) {
        memset(&history, 0, sizeof(history));
        return false;
    }
    return true;
}

void RecordResetAtBoot() {
    ResetRecord rec = {};
    rec.reason = static_cast<uint8_t>(esp_reset_reason());

    deepsleep_session_info_t session;
    deepsleep_take_last_session(&session);
    rec.has_session = session.valid;
    rec.stage = static_cast<uint8_t>(session.stage);
    rec.wakes = session.wakes;
    rec.sessions = session.sessions;
    rec.prev_uptime_s = session.uptime_s;

#if CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH
    if (rec.reason == ESP_RST_PANIC || rec.reason == ESP_RST_INT_WDT ||
        rec.reason == ESP_RST_TASK_WDT || rec.reason == ESP_RST_WDT) {
        esp_core_dump_summary_t summary = {};
        if (esp_core_dump_get_summary(&summary) == ESP_OK) {
            rec.crash_pc = summary.exc_pc;
            rec.crash_cause = summary.ex_info.exc_cause;
            rec.crash_vaddr = summary.ex_info.exc_vaddr;
            strlcpy(rec.crash_task, summary.exc_task, sizeof(rec.crash_task));
            const uint32_t depth = summary.exc_bt_info.depth < kResetLogBtDepth
                                       ? summary.exc_bt_info.depth : kResetLogBtDepth;
            rec.bt_depth = static_cast<uint8_t>(depth);
            memcpy(rec.bt, summary.exc_bt_info.bt, depth * sizeof(uint32_t));
        }
    }
#endif

    ResetHistory history;
    LoadResetHistory(history);
    rec.boot_no = ++history.boot_no;
    history.records[history.next] = rec;
    history.next = (history.next + 1) % kResetLogDepth;
    if (history.count < kResetLogDepth) {
        history.count++;
    }

    nvs_handle_t handle;
    if (nvs_open(kResetLogNs, NVS_READWRITE, &handle) == ESP_OK) {
        nvs_set_blob(handle, kResetLogKey, &history, sizeof(history));
        nvs_commit(handle);
        nvs_close(handle);
    }
}

void PrintResetHistory() {
    ResetHistory history;
    if (!LoadResetHistory(history) || history.count == 0) {
        ESP_LOGW(TAG, "reset history: empty");
        return;
    }
    ESP_LOGW(TAG, "===== reset history (oldest first, %d entries) =====", history.count);
    for (int i = 0; i < history.count; i++) {
        const int idx = (history.next - history.count + i + kResetLogDepth) % kResetLogDepth;
        const ResetRecord& r = history.records[idx];
        if (r.has_session) {
            ESP_LOGW(TAG, "boot #%lu reason=%s | prev run %lus, standby sessions=%lu, last wakes=%lu, stage=%s",
                     static_cast<unsigned long>(r.boot_no), ResetReasonName(r.reason),
                     static_cast<unsigned long>(r.prev_uptime_s), static_cast<unsigned long>(r.sessions),
                     static_cast<unsigned long>(r.wakes), deepsleep_stage_name(r.stage));
        } else {
            ESP_LOGW(TAG, "boot #%lu reason=%s | no RTC record (power was lost)",
                     static_cast<unsigned long>(r.boot_no), ResetReasonName(r.reason));
        }
        if (r.crash_pc != 0) {
            ESP_LOGE(TAG, "  crash task=%s pc=0x%08lx cause=%lu vaddr=0x%08lx", r.crash_task,
                     static_cast<unsigned long>(r.crash_pc), static_cast<unsigned long>(r.crash_cause),
                     static_cast<unsigned long>(r.crash_vaddr));
            char bt[kResetLogBtDepth * 22 + 16];
            int len = snprintf(bt, sizeof(bt), "Backtrace:");
            for (int j = 0; j < r.bt_depth && len < static_cast<int>(sizeof(bt)); j++) {
                len += snprintf(bt + len, sizeof(bt) - len, " 0x%08lx:0x00000000",
                                static_cast<unsigned long>(r.bt[j]));
            }
            ESP_LOGE(TAG, "  %s", bt);
        }
    }
    ESP_LOGW(TAG, "===== end of reset history =====");
}

bool ResetReasonIsFault(uint8_t reason) {
    switch (reason) {
        case ESP_RST_PANIC:
        case ESP_RST_INT_WDT:
        case ESP_RST_TASK_WDT:
        case ESP_RST_WDT:
        case ESP_RST_BROWNOUT:
        case ESP_RST_PWR_GLITCH:
        case ESP_RST_CPU_LOCKUP:
            return true;
        default:
            return false;
    }
}

// 插拔 USB、重新上电不打印。只有最近一次是死机、看门狗或掉压才打这一条。
// 浅睡时串口是断的，所以仍等 USB 连上几秒再打，避免记录写了却看不到。
void PrintResetHistoryIfNeeded() {
    constexpr int kUsbSettleSeconds = 6;
    static bool printed = false;
    static int usb_connected_seconds = 0;
    if (printed) {
        return;
    }
    if (!usb_serial_jtag_is_connected()) {
        usb_connected_seconds = 0;
        return;
    }
    if (++usb_connected_seconds < kUsbSettleSeconds) {
        return;
    }
    printed = true;

    ResetHistory history;
    if (!LoadResetHistory(history) || history.count == 0) {
        return;
    }
    const int idx = (history.next + kResetLogDepth - 1) % kResetLogDepth;
    const ResetRecord& latest = history.records[idx];
    if (!ResetReasonIsFault(latest.reason) && latest.crash_pc == 0) {
        return;
    }
    PrintResetHistory();
}

}  // namespace

void Application::Start() {
    APP_BOOT_TRACE("TRACE: Application::Start enter before ESP_LOGI\n");
    ESP_LOGI(TAG, "Application::Start enter");
    APP_BOOT_TRACE("TRACE: Application::Start enter after ESP_LOGI\n");
    APP_BOOT_TRACE("TRACE: before creating board instance log\n");
    ESP_LOGI(TAG, "creating board instance...");
    APP_BOOT_TRACE("TRACE: before Board::GetInstance\n");
    auto& board = Board::GetInstance();
    APP_BOOT_TRACE("TRACE: after Board::GetInstance\n");
    ESP_LOGI(TAG, "board instance ready");
    ESP_LOGW(TAG, "Last reset reason: %d", static_cast<int>(esp_reset_reason()));
    RecordResetAtBoot();
    APP_BOOT_TRACE("TRACE: before SetDeviceState starting\n");
    SetDeviceState(kDeviceStateStarting);
    APP_BOOT_TRACE("TRACE: after SetDeviceState starting\n");
    ESP_LOGI(TAG, "device state set to starting");

    /* Setup the display */
    APP_BOOT_TRACE("TRACE: before GetDisplay\n");
    ESP_LOGI(TAG, "getting display...");
    auto display = board.GetDisplay();
    APP_BOOT_TRACE("TRACE: after GetDisplay\n");
    ESP_LOGI(TAG, "display ready");

    // Print board name/version info 启动的版本我先注释掉
    // display->SetChatMessage("system", SystemInfo::GetUserAgent().c_str());

    /* Setup the audio service */
    APP_BOOT_TRACE("TRACE: before GetAudioCodec\n");
    ESP_LOGI(TAG, "getting audio codec...");
    auto codec = board.GetAudioCodec();
    APP_BOOT_TRACE("TRACE: after GetAudioCodec\n");
    ESP_LOGI(TAG, "initializing audio service...");
    APP_BOOT_TRACE("TRACE: before audio_service Initialize\n");
    audio_service_.Initialize(codec);
    APP_BOOT_TRACE("TRACE: after audio_service Initialize\n");
    ESP_LOGI(TAG, "[WAKEFIX] loadcue-r3 ack-echo cleanup, scheduled prompt AEC");
    APP_BOOT_TRACE("TRACE: before audio_service Start\n");
    audio_service_.Start();
    APP_BOOT_TRACE("TRACE: after audio_service Start\n");
    // Keep device AEC off at boot so VAD/ASR work. Enable later via SetAecMode
    // only after the speaker loopback REF channel is confirmed good.
    if (board.HandleLowBatteryBootPolicy()) {
        ESP_LOGW(TAG, "empty battery lock, skip normal boot");
        return;
    }

    // Outbound network work runs on these two workers, never on the main loop.
    uplink_sem_ = xSemaphoreCreateBinary();
    protocol_tx_sem_ = xSemaphoreCreateBinary();
    if (uplink_sem_ != nullptr) {
        if (xTaskCreate(UplinkTaskEntry, "uplink", 8192, this, 4,
                        &uplink_task_handle_) != pdPASS) {
            ESP_LOGE(TAG, "Failed to create uplink task");
            vSemaphoreDelete(uplink_sem_);
            uplink_sem_ = nullptr;
        }
    }
    if (protocol_tx_sem_ != nullptr) {
        if (xTaskCreate(ProtocolTaskEntry, "protocol_tx", 8192, this, 4,
                        &protocol_tx_task_handle_) != pdPASS) {
            ESP_LOGE(TAG, "Failed to create protocol tx task");
            vSemaphoreDelete(protocol_tx_sem_);
            protocol_tx_sem_ = nullptr;
        }
    }

    audio_service_.PlaySound(Lang::Sounds::OGG_WELCOME_OUR); // 播放开机欢迎声音
    AudioServiceCallbacks callbacks;
    callbacks.on_send_queue_available = [this]() {
        if (uplink_sem_ != nullptr) {
            xSemaphoreGive(uplink_sem_);
        } else {
            xEventGroupSetBits(event_group_, MAIN_EVENT_SEND_AUDIO);
        }
    };
    callbacks.on_wake_word_detected = [this](const std::string& wake_word) {
        local_detected_us_.store(esp_timer_get_time(), std::memory_order_release);
        xEventGroupSetBits(event_group_, MAIN_EVENT_WAKE_WORD_DETECTED);
    };
    callbacks.on_vad_change = [this](bool speaking) {
        vad_speaking_ = speaking;
        if (vad_speaking_) {
            if (vad_speech_started_us_.load(std::memory_order_relaxed) == 0) {
                vad_speech_started_us_.store(esp_timer_get_time(),
                                             std::memory_order_relaxed);
            }
            vad_true_time = time(NULL);  // 获取当前时间，精确到秒
        } else {
            const int64_t started = vad_speech_started_us_.exchange(
                0, std::memory_order_relaxed);
            int speech_ms = 0;
            if (started != 0) {
                speech_ms = static_cast<int>((esp_timer_get_time() - started) / 1000);
                if (speech_ms < 0) speech_ms = 0;
                if (speech_ms > 60000) speech_ms = 60000;
            }
            last_vad_speech_ms_.store(speech_ms, std::memory_order_relaxed);
            if (speech_ms > 0) {
                last_local_vad_stop_us_.store(esp_timer_get_time(), std::memory_order_relaxed);
            }
            time_t current_time = time(NULL);
            time_delta = current_time - vad_true_time;
            // 说满 2 秒才把当前轮次的静默倒计时清零。短促噪音不能让聆听一直不结束。
            if (speech_ms >= 2000 && device_state_ == kDeviceStateListening) {
                listen_activity_pending_.store(true);
            }
            if (time_delta >= 1) {
                time_count_long++;
                time_sum_long += time_delta;
            } else {
                time_count_short++;
                time_sum_short += time_delta;
            }
        }
        xEventGroupSetBits(event_group_, MAIN_EVENT_VAD_CHANGE);
    };
    callbacks.on_playback_drained = [this]() {
        audio_service_.ReleaseUplinkAfterWakeAck();
        const bool was_waiting = tts_waiting_for_drain_.exchange(false);
        Schedule([this, was_waiting]() {
            if (wait_cue_active_.load(std::memory_order_relaxed)) {
                const int64_t now_us = esp_timer_get_time();
                if (now_us >= wait_cue_until_us_.load(std::memory_order_relaxed)) {
                    wait_cue_active_.store(false, std::memory_order_relaxed);
                    wait_cue_until_us_.store(0, std::memory_order_relaxed);
                    ESP_LOGI(TAG, "Wait cue finished");
                } else {
                    // 拍照等待期间云端旧 TTS 流可能还标记为 active，不能因此
                    // 提前结束等待音乐；由 StopWaitCue / 回复音频到来或超时停止。
                    ESP_LOGI(TAG, "Wait cue loop");
                    audio_service_.PlaySound(Lang::Sounds::OGG_WAIT_MUSIC, 20);
                }
            }
            // 缓冲排空时再量一次已经播出的时长。过门还在喇叭里时，
            // stop 刚到的那一下往往还很短，不能在那里就判定成一句短回复。
            if (was_waiting && device_state_ == kDeviceStateSpeaking &&
                !tts_stream_active_.load()) {
                ArmDownlinkGrace();
            }
            // Follow-on segments (songs) may arrive late. If playback is idle
            // and no packet arrived for 300ms, close the hold now instead of
            // waiting for the next 1s clock tick.
            if (tts_stream_active_.load() && follow_on_open_.load() &&
                audio_service_.IsPlaybackIdle() &&
                esp_timer_get_time() - last_downlink_us_.load() > 300LL * 1000) {
                ESP_LOGI(TAG, "Follow-on audio drained, leave speaking");
                tts_stream_active_.store(false);
                follow_on_open_.store(false);
                tts_segment_stopped_.store(true);
            }
            MaybeReturnToListening();
            TryFinishPendingIdle();
        });
    };
    audio_service_.SetCallbacks(callbacks);

    // Start the main event loop task with priority 3
    // 待机浅睡循环在这个任务里跑，并在这里同步渲染时钟（LVGL 无 OS，画在调用者栈上）。
    xTaskCreate([](void* arg) {
        ((Application*)arg)->MainEventLoop();
        vTaskDelete(NULL);
    }, "main_event_loop", 2048 * 6, this, 3, &main_event_loop_task_handle_);

    /* Start the clock timer to update the status bar */
    esp_timer_start_periodic(clock_timer_handle_, 1000000);

    /* Wait for the network to be ready */
    board.PrepareNetworkStart();
    board.StartNetwork();

    // Update the status bar immediately to show the network state
    display->UpdateStatusBar(true);

    // Initialize board peripherals that should start only after Wi-Fi is ready.
    board.AfterNetworkReady();

    // Probe TF once at boot while the camera is still suspended, so photo jobs
    // do not pay the camera suspend/resume + mount cost on the critical path.
    board.ProbeTfCard();

    // Check for new firmware version or get the MQTT broker address
    Ota ota;
    CheckNewVersion(ota);

    // Initialize the protocol
    display->SetStatus(Lang::Strings::LOADING_PROTOCOL);

    // Add MCP common tools before initializing the protocol
    McpServer::GetInstance().AddCommonTools();
    //SendNotifyMessage("哈哈哈哈",false);
    if (ota.HasMqttConfig()) {
        ESP_LOGI(TAG, "Using MQTT protocol, native=%d", ota.HasMqttNativeConfig() ? 1 : 0);
        protocol_ = std::make_unique<MqttProtocol>();
    } else if (ota.HasWebsocketConfig()) {
        protocol_ = std::make_unique<WebsocketProtocol>();
    } else {
        ESP_LOGW(TAG, "No protocol specified in the OTA config, using MQTT");
        protocol_ = std::make_unique<MqttProtocol>();
    }
    static HTTP post_state;
    http_ = &post_state;
    deepsleep_set_tick_callback([]() { return Application::GetInstance().OnStandbyTick(); });
    post_state.set_timer_callback([this](Timer_Task task){
        CheckAndResetMicrophone(task);
    }); 
    post_state.AskTimerTask();
    post_state.TimerInit();

    // 中国移动灵犀 AI 泛终端管理平台心跳：后台任务自行等待链路与系统时间就绪
    CmccHeartbeat::GetInstance().Start();
    protocol_->OnConnected([this]() {
        DismissAlert();
    });

    protocol_->OnNetworkError([this](const std::string& message) {
        {
            std::lock_guard<std::mutex> lock(error_text_mutex_);
            last_error_message_ = message;
        }
        xEventGroupSetBits(event_group_, MAIN_EVENT_ERROR);
    });
    protocol_->OnIncomingAudio([this](std::unique_ptr<AudioStreamPacket> packet) {
        // 本地已打断：丢掉还在路上的 TTS，否则 AbortPlayback 之后新包又会响起来。
        if (aborted_.load()) {
            return;
        }
        // 被判定为重复唤醒应答的 TTS 整段丢到 tts stop，不能超时后
        // 只播出后半段。
        if (drop_tts_segment_.load(std::memory_order_relaxed)) {
            return;
        }
        // 本地刚播完「在的」：云端随后补发的同一段唤醒应答整段丢掉，
        // 否则用户会听到本地+云端两次回复。真正的 STT 会提前清掉这个窗口。
        if (esp_timer_get_time() < drop_tts_until_us_.load()) {
            return;
        }
        // Only drop the immediate local-ack echo window here. The longer
        // local-ack guard is for rejecting a duplicate "在的" sentence, NOT
        // for muting all TTS: otherwise a legitimate reply that arrives before
        // the next STT shows text but no audio.
        if (esp_timer_get_time() < suppress_tts_until_us_.load()) {
            return;
        }
        const bool photo_answer =
            photo_answer_pending_.exchange(false, std::memory_order_relaxed);
        if (wait_cue_active_.load(std::memory_order_relaxed)) {
            if (!photo_answer) {
                // 拍照等待音乐期间，工具结果之前的云端残留音频直接丢掉，
                // 不能排到等待音乐后面，也不能把音乐提前截断。
                return;
            }
            // 拍照结果后的第一包回复音频：停止等待音乐，重新建立带正常
            // 缓冲的播放流，避免沿用被 AbortPlayback 截断的流导致逐包卡顿。
            StopWaitCue("photo answer audio");
            audio_service_.ResetDecoder();
            audio_service_.BeginPlaybackStream(DEFAULT_PLAYBACK_STARTUP_BUFFER_MS);
            tts_stream_active_.store(true, std::memory_order_relaxed);
            last_downlink_us_.store(esp_timer_get_time());
            Schedule([this]() {
                CancelPendingIdle();
                if (device_state_ == kDeviceStateIdle || device_state_ == kDeviceStateListening) {
                    SetDeviceState(kDeviceStateSpeaking);
                }
            });
        } else if (photo_answer && tts_stream_active_.load(std::memory_order_relaxed) &&
                   audio_service_.IsPlaybackStreamEnded()) {
            // 等待音乐已经结束，但云端 TTS 流仍开着且没有新的 tts start：
            // 重新按正常启动缓冲起播，修复逐 60ms 包立即播放的卡顿。
            audio_service_.ResetDecoder();
            audio_service_.BeginPlaybackStream(DEFAULT_PLAYBACK_STARTUP_BUFFER_MS);
            last_downlink_us_.store(esp_timer_get_time());
        }
        const bool in_tts = tts_stream_active_.load() || device_state_ == kDeviceStateSpeaking;
        const bool follow_on = esp_timer_get_time() < accept_downlink_until_us_.load();
        if (!in_tts && !follow_on) {
            return;
        }
        last_downlink_us_.store(esp_timer_get_time());
        // tts stop 只结束当前这一小段。下一段歌曲包到了就接着播，
        // 不能因为缓冲刚好是空的就把整首歌丢掉。
        if (!tts_stream_active_.load()) {
            ResumePlaybackFromDownlink();
        }
        if (follow_on_open_.load() && audio_service_.PlaybackOutputMs() >= 1500) {
            follow_on_idle_us_.store(1200 * 1000);
        }
        const int frame_ms = packet->frame_duration > 0 ? packet->frame_duration : 60;
        if (tts_stream_active_.load()) {
            NoteSpeechCaptionAudio(frame_ms);
        }
        audio_service_.PushPacketToDecodeQueue(std::move(packet), false);
    });
    protocol_->OnAudioChannelOpened([this, codec, &board]() {
        board.SetPowerSaveMode(false);
        if (protocol_->server_sample_rate() != codec->output_sample_rate()) {
            ESP_LOGW(TAG, "Server sample rate %d does not match device output sample rate %d, resampling may cause distortion",
                protocol_->server_sample_rate(), codec->output_sample_rate());
        }
    });
    protocol_->OnAudioChannelClosed([this, &board]() {
        audio_service_.CloseUplinkTurn();
        Schedule([this, &board]() {
            drop_tts_until_us_.store(0);
            auto display = Board::GetInstance().GetDisplay();
            display->SetChatMessage("system", "");
            // 服务器还没发 tts stop，套接字就断了。这时去待机就会把 4G 拉进低功耗，
            // 播放被掐掉。先把已缓冲的尾巴播完，重连成功就留在会话里。
            if (tts_stream_active_.load() &&
                (device_state_ == kDeviceStateSpeaking ||
                 device_state_ == kDeviceStateListening)) {
                ESP_LOGW(TAG, "Channel dropped during playback, reconnect without standby");
                CancelPendingIdle();
                tts_stream_active_.store(false);
                tts_waiting_for_drain_.store(true);
                audio_service_.EndPlaybackStream();
                board.SetPowerSaveMode(false);
                board.SetCellularLowPower(false);
                if (protocol_ && protocol_->OpenAudioChannel()) {
                    if (device_state_ == kDeviceStateListening) {
                        QueueListenStart(false);
                    } else if (audio_service_.IsPlaybackIdle() &&
                        device_state_ == kDeviceStateSpeaking &&
                        listening_mode_ != kListeningModeManualStop) {
                        SetDeviceState(kDeviceStateListening);
                    }
                    return;
                }
                // 重连失败会置上网络错误。清掉，避免主循环立刻进 idle 把模组拉去睡。
                xEventGroupClearBits(event_group_, MAIN_EVENT_ERROR);
                ESP_LOGW(TAG, "Playback reconnect failed, standby after grace");
            }
            if (UserWakeGuardActive() && device_state_ != kDeviceStateIdle) {
                board.SetPowerSaveMode(false);
                board.SetCellularLowPower(false);
            } else {
                board.SetPowerSaveMode(true);
            }
            // 对话中关通道也不要马上待机。等本地声音播完，再静默 10 秒才进 idle。
            // 用户已经挂断并进入待机时，不要再拉回连接中。
            if (device_state_ == kDeviceStateListening ||
                device_state_ == kDeviceStateSpeaking ||
                IsTtsPlaybackActive()) {
                RequestEnterIdle(10);
            } else if (UserWakeGuardActive() && device_state_ == kDeviceStateConnecting) {
                idle_sleep_count_ = 0;
            } else if (device_state_ != kDeviceStateIdle) {
                SetDeviceState(kDeviceStateIdle);
            }
        });
    });
    protocol_->OnIncomingJson([this, display](const cJSON* root) {
        // Parse JSON data
        auto type = cJSON_GetObjectItem(root, "type");
        if (strcmp(type->valuestring, "tts") == 0) {
            auto state = cJSON_GetObjectItem(root, "state");
            if (strcmp(state->valuestring, "start") == 0) {
                const int64_t now_tts = esp_timer_get_time();
                // 唤醒刚被接受、本地「在的」还在生效且用户还没开口：这段是云端
                // 补发的唤醒应答，整段丢弃（start + 后续音频 + stop），避免两次回复。
                if (now_tts < drop_tts_until_us_.load() ||
                    (ack_text_owner_.load() && now_tts < local_ack_guard_until_us_.load())) {
                    drop_tts_until_us_.store(now_tts + 5LL * 1000 * 1000);
                    // 整段丢弃到 tts stop，不能只按 5 秒窗口丢，否则长一点的
                    // 云端应答会在中途恢复播放，听起来像丢了一半语音。
                    drop_tts_segment_.store(true, std::memory_order_relaxed);
                    ESP_LOGI(TAG, "Drop duplicate cloud wake ack TTS");
                    return;
                }
                if (now_tts < suppress_tts_until_us_.load()) {
                    ESP_LOGW(TAG, "Ignore stale TTS start after photo cancel");
                    return;
                }
                drop_tts_segment_.store(false, std::memory_order_relaxed);
                // Real TTS is here; stop the local wait cue so it cannot overlap.
                const bool had_wait_cue = wait_cue_active_.load(std::memory_order_relaxed);
                if (had_wait_cue) {
                    StopWaitCue("tts start");
                }
                CancelPendingIdle();
                // 服务器下发比实时快，上一段 TTS 常常还缓着几秒（工具调用前后会连着来两段）。
                // 没被打断时清缓冲就会吞掉上一段的结尾，接着往后排。
                // 刚中止等待音乐时 AbortPlayback 会留下静音占位，不能当残留流续播。
                const bool keep_residual =
                    !had_wait_cue && !aborted_.load() && !audio_service_.IsPlaybackIdle();
                aborted_.store(false);
                barge_in_pending_ = false;
                {
                    std::lock_guard<std::mutex> lock(tts_text_mutex_);
                    tts_sentence_a_.clear();
                    tts_sentence_b_.clear();
                }
                tts_waiting_for_drain_.store(false);
                tts_segment_stopped_.store(false);
                follow_on_open_.store(false);
                speaking_hold_until_us_.store(0);
                listen_hold_until_us_.store(0);
                tts_stream_active_.store(true);
                last_downlink_us_.store(esp_timer_get_time());
                ResetSpeechCaptions();
                if (keep_residual) {
                    ESP_LOGI(TAG, "TTS start while previous reply still playing, append");
                    audio_service_.ContinuePlaybackStream();
                } else {
                    audio_service_.ResetDecoder();
                    audio_service_.BeginPlaybackStream(DEFAULT_PLAYBACK_STARTUP_BUFFER_MS,
                        cJSON_IsTrue(cJSON_GetObjectItem(root, "local_reply_cue")));
                }
                //TTS 音频开始收到时间戳
                // ESP_LOGI(TAG, "[TIMING] TTS start, ms=%ld", (int32_t)(esp_timer_get_time() / 1000));
                Schedule([this]() {
                    aborted_ = false;
                    if (device_state_ == kDeviceStateIdle || device_state_ == kDeviceStateListening) {
                        SetDeviceState(kDeviceStateSpeaking);
                    }
                });
            } else if (strcmp(state->valuestring, "stop") == 0) {
                // 被丢弃的云端唤醒应答，整段丢弃到 tts stop，且不触发
                // playing/listening 状态切换。
                if (drop_tts_segment_.exchange(false, std::memory_order_relaxed) ||
                    esp_timer_get_time() < drop_tts_until_us_.load()) {
                    drop_tts_until_us_.store(0);
                    ESP_LOGI(TAG, "Cloud wake ack TTS segment dropped");
                    return;
                }
                tts_stream_active_.store(false);
                CloseSpeechCaptionAudio();
                // True barge-in: server stopped TTS after STT. Drop residual FIFO now.
                // Do not abort on STT alone — echo false-positives would cut speech short.
                if (barge_in_pending_ || aborted_) {
                    barge_in_pending_ = false;
                    tts_waiting_for_drain_.store(false);
                    if (esp_timer_get_time() < local_ack_guard_until_us_.load()) {
                        // The server's tts stop belongs to the interrupted reply.
                        // Do not let it abort the local "在的" we just started.
                        ESP_LOGI(TAG, "Keep local 在的 playing through tts stop");
                    } else {
                        audio_service_.AbortPlayback();
                    }
                    Schedule([this]() {
                        if (device_state_ == kDeviceStateSpeaking &&
                            listening_mode_ != kListeningModeManualStop) {
                            SetDeviceState(kDeviceStateListening);
                        }
                        TryFinishPendingIdle();
                    });
                } else {
                    tts_waiting_for_drain_.store(true);
                    tts_segment_stopped_.store(true);
                    ArmDownlinkGrace();
                    audio_service_.EndPlaybackStream();
                    //TTS音频播放完成收到时间戳
                    // ESP_LOGI(TAG, "[TIMING] TTS stop, ms=%ld", (int32_t)(esp_timer_get_time() / 1000));
                    Schedule([this]() {
                        // 缓冲空了也不立刻离开播放。stop 只代表这一小段结束，
                        // 歌曲下一段可能还在 4G 路上。
                        MaybeReturnToListening();
                        TryFinishPendingIdle();
                    });
                }
            } else if (strcmp(state->valuestring, "sentence_start") == 0) {
                auto text = cJSON_GetObjectItem(root, "text");
                if (cJSON_IsString(text)) {
                    const std::string sentence = text->valuestring;
                    if (drop_tts_segment_.load(std::memory_order_relaxed)) {
                        ESP_LOGI(TAG, "Drop text of duplicate cloud wake ack TTS: %s",
                                 sentence.c_str());
                        return;
                    }
                    // 云端偶尔把唤醒词本身当 TTS 文本/字幕下发，不要覆盖“在的”。
                    if (IsWakeWordOnlyEcho(sentence)) {
                        ESP_LOGI(TAG, "Ignore wake-word TTS text: %s", sentence.c_str());
                        return;
                    }
                    // After a local wake ack, the old reply may still deliver
                    // sentence text. Do not let it overwrite the local "在的"
                    // on screen. The guard clears when the user's next STT
                    // arrives (or after 5s).
                    if (esp_timer_get_time() < local_ack_guard_until_us_.load()) {
                        ESP_LOGI(TAG, "Ignore old TTS text during local ack: %s",
                                 sentence.c_str());
                        return;
                    }
                    if (ack_text_owner_.load(std::memory_order_relaxed)) {
                        const bool ack_like = sentence.size() <= 15 &&
                            (sentence.find("在的") != std::string::npos ||
                             sentence.find("在呢") != std::string::npos ||
                             sentence.find("我在这儿") != std::string::npos);
                        if (ack_like) {
                            ESP_LOGI(TAG, "Ignore duplicate cloud wake ack: %s",
                                     sentence.c_str());
                            return;
                        }
                        // The real answer starts; release the local ack text.
                        ack_text_owner_.store(false, std::memory_order_relaxed);
                    }
                    ESP_LOGI(TAG, "<< %s", text->valuestring);
                    {
                        std::lock_guard<std::mutex> lock(tts_text_mutex_);
                        tts_sentence_b_ = std::move(tts_sentence_a_);
                        tts_sentence_a_ = text->valuestring;
                    }
                    EnqueueSpeechCaption(text->valuestring);
                    Schedule([this, message = std::string(text->valuestring)]() {
                        Board::GetInstance().OnAssistantSpeechText(message);
                        UpdateSpeechCaption();
                    });
                }
            }
        } else if (strcmp(type->valuestring, "stt") == 0) {
            const int64_t stt_received_us = esp_timer_get_time();
            auto text = cJSON_GetObjectItem(root, "text");
            if (cJSON_IsString(text)) {
                // Cloud has produced the transcript: the processing window is
                // over, so stop the local wait cue before any TTS starts.
                StopWaitCue("stt");
                const std::string stt_echo_text = text->valuestring;
                // 唤醒词被 ASR 回传成“小惠小惠”：不要覆盖屏幕上的本地“在的”。
                if (IsWakeWordOnlyEcho(stt_echo_text)) {
                    ESP_LOGI(TAG, "Ignore wake-word echo STT: %s", stt_echo_text.c_str());
                    return;
                }
                // 唤醒词回传的本地「在的」只剥掉前缀；像「在的，拍照」这样的
                // 真实指令必须继续处理并清掉唤醒保护窗口，否则后续 TTS 会被误丢。
                std::string stt_display_text = stt_echo_text;
                const auto first = stt_echo_text.find_first_not_of(" \t\r\n");
                const bool tool_result = first != std::string::npos && stt_echo_text[first] == '%';
                uint32_t wake = pending_wake_stt_.load(std::memory_order_acquire);
                const int64_t now = esp_timer_get_time();
                const bool in_turn = wake != 0 && wake == wake_epoch_.load() &&
                    now - last_wake_source_us_.load() < 20000000LL;
                if (!tool_result && in_turn) {
                    const auto command = wake_echo::Command(stt_echo_text,
                        in_turn);
                    if (command.size() != stt_echo_text.size()) {
                        ESP_LOGI(TAG, "[WAKEFIX] STT trimmed epoch=%u prefix_bytes=%u",
                            (unsigned)wake, (unsigned)(stt_echo_text.size() - command.size()));
                    } else {
                        ESP_LOGI(TAG, "[WAKEFIX] STT clean epoch=%u", (unsigned)wake);
                    }
                    stt_display_text.assign(command.data(), command.size());
                    if (stt_display_text.empty()) {
                        ESP_LOGW(TAG, "Ignore local-ack-only STT: %s", stt_echo_text.c_str());
                        return;
                    }
                }
                // A real user command starts a new turn; the local-ack guard
                // must not suppress that turn's legitimate response.
                if (!tool_result) {
                    if (wake) pending_wake_stt_.compare_exchange_strong(wake, 0);
                    local_ack_guard_until_us_.store(0);
                    suppress_tts_until_us_.store(0);
                    drop_tts_until_us_.store(0);
                    ack_text_owner_.store(false);
                }
                //ASR结果收到时间戳
                // ESP_LOGI(TAG, "[TIMING] STT result, ms=%ld", (int32_t)(esp_timer_get_time() / 1000));
                ESP_LOGI(TAG, ">> %s", stt_display_text.c_str());
                // 服务器工具调用会回一条 "% query_xxx"，不是用户在说话。
                const char* stt_text = stt_display_text.c_str();
                while (*stt_text == ' ') {
                    ++stt_text;
                }
                const bool tool_echo = stt_text[0] == '%';
                const std::string stt_copy(stt_text);
                // The server's % play_news tool echo arrives after TTS has
                // already started. Arm long playback from the user's command so
                // the first news/story stream starts with the deep buffer too.
                if (!tool_echo &&
                    (stt_copy.find("新闻") != std::string::npos ||
                     stt_copy.find("联播") != std::string::npos)) {
                    // News is the long stream that used to underrun at ~37 s.
                    // Stories start with the normal buffer, like the fast trees.
                    if (!audio_service_.IsLongPlaybackArmed()) {
                        audio_service_.ArmLongPlayback();
                    }
                }
                // 服务器先回工具调用，再推歌曲音频。在这里就把缓冲切到长内容档，
                // 不用等第一次卡顿。普通对话没有这条，开口速度不变。
                if (tool_echo && (stt_copy.find("music") != std::string::npos ||
                                  stt_copy.find("play_") != std::string::npos)) {
                    if (!audio_service_.IsLongPlaybackArmed()) {
                        audio_service_.ArmLongPlayback();
                    }
                }
                bool spoken_by_device = false;
                {
                    std::lock_guard<std::mutex> lock(tts_text_mutex_);
                    spoken_by_device =
                        (tts_sentence_a_.size() >= 6 && stt_copy.find(tts_sentence_a_) != std::string::npos) ||
                        (tts_sentence_b_.size() >= 6 && stt_copy.find(tts_sentence_b_) != std::string::npos);
                }
                // 喇叭内容会被服务器再识别回来，而且往往比字幕更早。
                // 当时人声没有盖过回声，就不要据此把后面的歌停掉。
                const bool user_barge = device_state_ == kDeviceStateSpeaking && !stt_copy.empty() &&
                    !tool_echo && !spoken_by_device && ContainsXiaohuiWake(stt_copy) &&
                    audio_service_.NearEndAboveEcho();
                if (user_barge) {
                    barge_in_pending_ = true;
                    ESP_LOGI(TAG, "STT during speaking, wait for tts stop before abort");
                }
                const auto* turn = cJSON_GetObjectItem(root, "turn_id");
                const int turn_id = cJSON_IsNumber(turn) ? turn->valueint : -1;
                const auto* session = cJSON_GetObjectItem(root, "session_id");
                std::string session_id = cJSON_IsString(session) ? session->valuestring : "-";
                // Publish before queuing UI work: a timer tick can run first.
                if (device_state_ == kDeviceStateListening && !tool_echo && !stt_copy.empty()
                    && (!cJSON_IsString(session) || session_id == protocol_->session_id())) {
                    listen_activity_pending_.store(true);
                }
                const int64_t vad_stop_us = last_local_vad_stop_us_.exchange(0, std::memory_order_relaxed);
                const int vad_to_stt_ms = vad_stop_us > 0 && vad_stop_us <= stt_received_us
                    ? static_cast<int>((stt_received_us - vad_stop_us) / 1000) : -1;
                Schedule([this, display, message = std::move(stt_display_text), user_barge, tool_echo,
                          stt_received_us, vad_to_stt_ms, turn_id, session_id = std::move(session_id)]() {
                    const bool show_user_text = !tool_echo && !speech_caption_active_.load();
                    if (show_user_text) {
                        display->SetChatMessage("user", message.c_str());
                    }
                    if (!tool_echo) {
                        ESP_LOGI(TAG, "[LATENCY] stt session=%s turn=%d vad_to_rx_ms=%d rx_to_ui_ms=%d ui=%d",
                                 session_id.c_str(), turn_id, vad_to_stt_ms,
                                 static_cast<int>((esp_timer_get_time() - stt_received_us) / 1000),
                                 show_user_text);
                    }
                    Board::GetInstance().OnUserSpeechText(message);
                    if (user_barge && device_state_ == kDeviceStateSpeaking) {
                        barge_in_pending_ = true;
                    }
                });
            }
        } else if (strcmp(type->valuestring, "stt_interim") == 0) {
            const int64_t interim_received_us = esp_timer_get_time();
            auto text = cJSON_GetObjectItem(root, "text");
            if (cJSON_IsString(text)) {
                const std::string interim_raw = text->valuestring;
                if (interim_raw.empty() || IsWakeWordOnlyEcho(interim_raw)) {
                    return;
                }
                const auto first = interim_raw.find_first_not_of(" \t\r\n");
                if (first == std::string::npos || interim_raw[first] == '%') {
                    return;
                }
                std::string interim_display = interim_raw;
                const uint32_t wake = pending_wake_stt_.load(std::memory_order_acquire);
                const int64_t now = esp_timer_get_time();
                const bool in_turn = wake != 0 && wake == wake_epoch_.load() &&
                    now - last_wake_source_us_.load() < 20000000LL;
                if (in_turn) {
                    const auto command = wake_echo::Command(interim_raw, in_turn);
                    interim_display.assign(command.data(), command.size());
                    if (interim_display.empty()) {
                        return;
                    }
                }
                const auto* turn = cJSON_GetObjectItem(root, "turn_id");
                const int turn_id = cJSON_IsNumber(turn) ? turn->valueint : -1;
                const auto* session = cJSON_GetObjectItem(root, "session_id");
                std::string session_id = cJSON_IsString(session) ? session->valuestring : "-";
                // Publish before queuing UI work: a timer tick can run first.
                if (device_state_ == kDeviceStateListening && !interim_display.empty()
                    && (!cJSON_IsString(session) || session_id == protocol_->session_id())) {
                    listen_activity_pending_.store(true);
                }
                Schedule([this, display, message = std::move(interim_display),
                          interim_received_us, turn_id, session_id = std::move(session_id)]() {
                    if (device_state_ != kDeviceStateListening ||
                        speech_caption_active_.load() ||
                        tts_stream_active_.load(std::memory_order_relaxed)) {
                        return;
                    }
                    display->SetChatMessage("user", message.c_str());
                    if (turn_id != last_interim_logged_turn_) {
                        last_interim_logged_turn_ = turn_id;
                        ESP_LOGI(TAG, "[LATENCY] stt_interim session=%s turn=%d rx_to_ui_ms=%d len=%u",
                                 session_id.c_str(), turn_id,
                                 static_cast<int>((esp_timer_get_time() - interim_received_us) / 1000),
                                 static_cast<unsigned>(message.size()));
                    }
                });
            }
        } else if (strcmp(type->valuestring, "llm") == 0) {
            auto emotion = cJSON_GetObjectItem(root, "emotion");
            if (cJSON_IsString(emotion)) {
                Schedule([this, display, emotion_str = std::string(emotion->valuestring)]() {
                    display->SetEmotion(emotion_str.c_str());
                });
            }
        } else if (strcmp(type->valuestring, "mcp") == 0) {
            auto payload = cJSON_GetObjectItem(root, "payload");
            if (cJSON_IsObject(payload)) {
                McpServer::GetInstance().ParseMessage(payload);
            }
        } else if (strcmp(type->valuestring, "system") == 0) {
            auto command = cJSON_GetObjectItem(root, "command");
            if (cJSON_IsString(command)) {
                ESP_LOGI(TAG, "System command: %s", command->valuestring);
                if (strcmp(command->valuestring, "reboot") == 0) {
                    // Do a reboot if user requests a OTA update
                    Schedule([this]() {
                        Reboot();
                    });
                } else {
                    ESP_LOGW(TAG, "Unknown system command: %s", command->valuestring);
                }
            }
        } else if (strcmp(type->valuestring, "alert") == 0) {
            auto status  = cJSON_GetObjectItem(root, "status");
            auto message = cJSON_GetObjectItem(root, "message");
            auto emotion = cJSON_GetObjectItem(root, "emotion");
            if (cJSON_IsString(status) && cJSON_IsString(message) && cJSON_IsString(emotion)) {
                Alert(status->valuestring, message->valuestring, emotion->valuestring, Lang::Sounds::OGG_VIBRATION);
            } else {
                ESP_LOGW(TAG, "Alert command requires status, message and emotion");
            }
#if CONFIG_RECEIVE_CUSTOM_MESSAGE
        } else if (strcmp(type->valuestring, "custom") == 0) {
            auto payload = cJSON_GetObjectItem(root, "payload");
            ESP_LOGI(TAG, "Received custom message: %s", cJSON_PrintUnformatted(root));
            if (cJSON_IsObject(payload)) {
                Schedule([this, display, payload_str = std::string(cJSON_PrintUnformatted(payload))]() {
                    display->SetChatMessage("system", payload_str.c_str());
                });
            } else {
                ESP_LOGW(TAG, "Invalid custom message format: missing payload");
            }
#endif
        } else if (strcmp(type->valuestring, "notify") == 0) {
            auto content = cJSON_GetObjectItem(root, "payload");
            if (!cJSON_IsObject(content)) {
                content = cJSON_GetObjectItem(root, "content");
            }
            if (cJSON_IsObject(content)) {
                auto text      = cJSON_GetObjectItem(content, "text");
                auto interrupt = cJSON_GetObjectItem(content, "interrupt");
                if (cJSON_IsString(text)) {
                    ESP_LOGI(TAG, "Notify: text=%s interrupt=%s",
                             text->valuestring, cJSON_IsTrue(interrupt) ? "true" : "false");
                    Schedule([this, display, msg = std::string(text->valuestring)]() {
                        display->SetChatMessage("assistant", msg.c_str());
                        aborted_ = false;
                        // 重置解码器，准备接收 TTS 音频；状态切换由 OnIncomingAudio 触发
                        //audio_service_.ResetDecoder();
                    });
                }
            } else {
                ESP_LOGW(TAG, "Notify: missing content/payload field");
            }
        }
            else {
            ESP_LOGW(TAG, "Unknown message type: %s", type->valuestring);
        }
    });
    bool protocol_started = protocol_->Start();
    if (!protocol_started) {
        board.OnServerUnreachable();
    }

    // Print heap stats
    SystemInfo::PrintHeapStats();
    SetDeviceState(kDeviceStateIdle);
    deepsleep_init();
    deepsleep_note_activity();

    has_server_time_ = ota.HasServerTime();
    if (protocol_started) {
        board.OnProtocolConnected();
        std::string message = std::string(Lang::Strings::VERSION) + ota.GetCurrentVersion();
        display->ShowNotification(message.c_str());
        display->SetChatMessage("system", "");
        // Play the success sound to indicate the device is ready
        audio_service_.PlaySound(Lang::Sounds::OGG_SUCCESS);
    }
}

// Add a async task to MainLoop
void Application::Schedule(std::function<void()> callback) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        main_tasks_.push_back(std::move(callback));
    }
    xEventGroupSetBits(event_group_, MAIN_EVENT_SCHEDULE);
}

void Application::EnqueueProtocolTask(std::function<void()> fn) {
    if (!fn) {
        return;
    }
    if (protocol_tx_sem_ == nullptr) {
        // Before the worker exists (early boot), execute inline only if safe.
        fn();
        return;
    }
    {
        std::lock_guard<std::mutex> lock(protocol_tx_mutex_);
        protocol_tx_tasks_.push_back(std::move(fn));
    }
    xSemaphoreGive(protocol_tx_sem_);
}

void Application::QueueListenStart(bool interrupt) {
    last_local_vad_stop_us_.store(0, std::memory_order_relaxed);
    listen_activity_pending_.store(false);
    listen_grace_deadline_us_ = 0;
    last_interim_logged_turn_ = -1;
    const uint32_t turn = audio_service_.BeginUplinkTurn(
        listening_mode_ != kListeningModeManualStop);
    const int64_t queued_us = esp_timer_get_time();
    EnqueueProtocolTask([this, turn, interrupt, mode = listening_mode_, queued_us]() {
        std::unique_lock<std::mutex> writer(uplink_write_mutex_);
        if (!audio_service_.IsUplinkStarting(turn)) return;
        if (interrupt && protocol_) {
            protocol_->SendAbortSpeaking(kAbortReasonWakeWordDetected);
            if (!audio_service_.IsUplinkStarting(turn)) return;
        }
        const bool sent = protocol_ && protocol_->SendStartListening(mode);
        writer.unlock();
        if (!audio_service_.FinishUplinkStart(turn, sent)) return;
        ESP_LOGI(TAG, "[WAKEFIX] listen control turn=%u elapsed_ms=%u", (unsigned)turn,
                 (unsigned)((esp_timer_get_time() - queued_us) / 1000));
        if (!sent) {
            ESP_LOGW(TAG, "[WAKEFIX] listen start failed");
            {
                std::lock_guard<std::mutex> lock(error_text_mutex_);
                last_error_message_ = Lang::Strings::SERVER_ERROR;
            }
            xEventGroupSetBits(event_group_, MAIN_EVENT_ERROR);
        }
    });
}

void Application::ProtocolTaskEntry(void* arg) {
    auto* app = static_cast<Application*>(arg);
    for (;;) {
        xSemaphoreTake(app->protocol_tx_sem_, portMAX_DELAY);
        std::deque<std::function<void()>> tasks;
        {
            std::lock_guard<std::mutex> lock(app->protocol_tx_mutex_);
            tasks.swap(app->protocol_tx_tasks_);
        }
        for (auto& task : tasks) {
            if (task) {
                task();
            }
        }
    }
}

void Application::DrainUplink() {
    // Called by either the worker or its no-worker fallback, never both.
    uint32_t turn = 0;
    while (auto packet = audio_service_.PopPacketFromSendQueue(turn)) {
        std::unique_lock<std::mutex> writer(uplink_write_mutex_);
        if (!audio_service_.CanSendUplink(turn)) continue;
        if (turn != last_sent_turn_) {
            last_sent_turn_ = turn;
            sent_frames_ = 0;
        }
        const bool pre_roll = packet->pre_roll;
        const int64_t started = esp_timer_get_time();
        const bool ok = protocol_ && protocol_->SendAudio(std::move(packet));
        writer.unlock();
        if (!ok) {
            ESP_LOGW(TAG, "[WAKEFIX] tx failed turn=%u after=%u", (unsigned)turn,
                     (unsigned)sent_frames_);
            audio_service_.DropFailedUplink(turn);
            break;
        }
        ++sent_frames_;
        const unsigned elapsed = static_cast<unsigned>((esp_timer_get_time() - started) / 1000);
        if (sent_frames_ == 1 || elapsed >= 180) {
            // SendAudio returning true means local transport acceptance only.
            ESP_LOGI(TAG, "[WAKEFIX] tx turn=%u frames=%u pre=%d write_ms=%u",
                     (unsigned)turn, (unsigned)sent_frames_, pre_roll, elapsed);
        }
    }
}

void Application::UplinkTaskEntry(void* arg) {
    auto* app = static_cast<Application*>(arg);
    for (;;) {
        xSemaphoreTake(app->uplink_sem_, portMAX_DELAY);
        app->DrainUplink();
    }
}

// The Main Event Loop controls the chat state and websocket connection
// If other tasks need to access the websocket or chat state,
// they should use Schedule to call this function
void Application::MainEventLoop() {
    while (true) {
        auto bits = xEventGroupWaitBits(event_group_, MAIN_EVENT_SCHEDULE |
            MAIN_EVENT_SEND_AUDIO |
            MAIN_EVENT_WAKE_WORD_DETECTED |
            MAIN_EVENT_VAD_CHANGE |
            MAIN_EVENT_CLOCK_TICK |
            MAIN_EVENT_ERROR, pdTRUE, pdFALSE, portMAX_DELAY);

        if (bits & MAIN_EVENT_ERROR) {
            deepsleep_note_activity();
            // MQTT/TCP 的 AT 卡住时，让 4G 模块重启协议栈后再连，不切 WiFi。
            Board::GetInstance().OnServerUnreachable();
            std::string error_text;
            {
                std::lock_guard<std::mutex> lock(error_text_mutex_);
                error_text = last_error_message_;
            }
            // 刚被唤醒时连不上，保持连接中，不要立刻回到待机时钟并把 4G 送去休眠。
            if (UserWakeGuardActive() && device_state_ == kDeviceStateConnecting) {
                ESP_LOGW(TAG, "Wake connect error, stay awake: %s", error_text.c_str());
                idle_sleep_count_ = 0;
                listen_sleep_count_ = 0;
                Board::GetInstance().SetCellularLowPower(false);
                Board::GetInstance().SetPowerSaveMode(false);
            } else if (device_state_ == kDeviceStateIdle) {
                CancelUserWakeGuard();
            } else {
                SetDeviceState(kDeviceStateIdle);
                Alert(Lang::Strings::ERROR, error_text.c_str(), "circle_xmark", Lang::Sounds::OGG_EXCLAMATION);
            }
        }

        if ((bits & MAIN_EVENT_SEND_AUDIO) && uplink_task_handle_ == nullptr) {
            deepsleep_note_activity();
            DrainUplink();
        }

        if (bits & MAIN_EVENT_WAKE_WORD_DETECTED) {
            deepsleep_note_activity();
            OnWakeWordDetected();
        }

        if (bits & MAIN_EVENT_VAD_CHANGE) {
            deepsleep_note_activity();
            if (device_state_ == kDeviceStateListening) {
                auto led = Board::GetInstance().GetLed();
                led->OnStateChanged();
            }
        }

        if (bits & MAIN_EVENT_SCHEDULE) {
            deepsleep_note_activity();
            std::unique_lock<std::mutex> lock(mutex_);
            auto tasks = std::move(main_tasks_);
            lock.unlock();
            for (auto& task : tasks) {
                task();
            }
        }

        if (bits & MAIN_EVENT_CLOCK_TICK) {
            clock_ticks_++;
            if (device_state_ == kDeviceStateListening) {
                // 播放没结束不计时。短噪音只暂停，不能把已经走过的秒数清掉。
                if (tts_stream_active_.load() && audio_service_.IsPlaybackIdle()) {
                    stale_tts_seconds_++;
                    if (stale_tts_seconds_ >= 3) {
                        ESP_LOGW(TAG, "Clear stale tts flag while listening");
                        tts_stream_active_.store(false);
                        stale_tts_seconds_ = 0;
                    }
                } else {
                    stale_tts_seconds_ = 0;
                }
                if (IsTtsPlaybackActive() || esp_timer_get_time() < listen_hold_until_us_.load()) {
                    listen_sleep_count_ = 0;
                    listen_vad_pause_seconds_ = 0;
                } else if (vad_speaking_) {
                    listen_vad_pause_seconds_++;
                    if (listen_vad_pause_seconds_ > 8) {
                        listen_sleep_count_++;
                    }
                } else {
                    listen_vad_pause_seconds_ = 0;
                    listen_sleep_count_++;
                }
                idle_sleep_count_ = 0;
            } else if (device_state_ == kDeviceStateIdle) {
                idle_sleep_count_++;
                listen_sleep_count_ = 0;
            } else if (device_state_ == kDeviceStateSpeaking) {
                listen_sleep_count_ = 0;
                idle_sleep_count_ = 0;
                deepsleep_note_activity();
                // 接着播的歌曲没有下一次 tts stop 时，声音停够一段时间再回聆听。
                if (follow_on_open_.load() && tts_stream_active_.load() &&
                    audio_service_.IsPlaybackIdle() && !SpeakingHoldActive()) {
                    const int64_t gap = esp_timer_get_time() - last_downlink_us_.load();
                    if (gap >= follow_on_idle_us_.load()) {
                        ESP_LOGW(TAG, "Follow-on audio stopped, leave speaking");
                        follow_on_open_.store(false);
                        tts_stream_active_.store(false);
                        tts_segment_stopped_.store(true);
                    }
                }
                MaybeReturnToListening();
            } else {
                idle_sleep_count_ = 0;
                deepsleep_note_activity();
            }

            // Only the main loop owns the idle counters. A short utterance
            // can be split into many tiny VAD bursts before ASR confirms it.
            if (device_state_ == kDeviceStateListening && listen_activity_pending_.exchange(false)) {
                if (listen_sleep_count_ >= 8 || listen_grace_deadline_us_) {
                    ESP_LOGI(TAG, "Listening timeout reset by speech activity");
                }
                listen_sleep_count_ = 0;
                listen_vad_pause_seconds_ = 0;
                listen_grace_deadline_us_ = 0;
            }
            if (listen_sleep_count_ >= listen_silence_limit_.load() && device_state_ == kDeviceStateListening) {
                const int64_t now = esp_timer_get_time();
                const int64_t stopped = last_local_vad_stop_us_.load();
                // One bounded grace period, so repeated noise cannot renew it.
                if (!listen_grace_deadline_us_ && (vad_speaking_.load() ||
                    (stopped > 0 && now - stopped < 3000000LL))) {
                    listen_grace_deadline_us_ = now + 3000000LL;
                    ESP_LOGI(TAG, "Listening timeout deferred for ASR (3s)");
                }
                if (now < listen_grace_deadline_us_) {
                    deepsleep_note_activity();
                } else if (Board::GetInstance().ShouldKeepAudioChannelAlive()) {
                    /* AI 出图等待中：保持会话，避免 goodbye 打断云端 create_ai_image */
                    listen_sleep_count_ = 0;
                    deepsleep_note_activity();
                } else if (IsTtsPlaybackActive()) {
                    // Speech still draining — do not enter standby yet.
                    listen_sleep_count_ = 0;
                    ESP_LOGW(TAG, "Listening timeout deferred: TTS still playing");
                } else {
                    ESP_LOGW(TAG, "Listening timeout, back to idle");
                    protocol_->CloseAudioChannel();
                    SetDeviceState(kDeviceStateIdle);
                    listen_sleep_count_ = 0;
                    // Backlight fades; power indicator turns off immediately.
                    auto backlight = Board::GetInstance().GetBacklight();
                    if (backlight != nullptr) {
                        backlight->SetBrightness(5, false, 5000);
                    }
#if ENABLE_PCA9557
                    SetPowerIndicatorForIdle();
#endif
                }
            }

            if (pending_idle_) {
                if (tts_stream_active_.load() || !audio_service_.IsPlaybackIdle() || SpeakingHoldActive()) {
                    idle_grace_count_ = 0;
                } else {
                    // Playback finished. Prefer Listening only while the channel is still open;
                    // after disconnect, count grace directly toward standby.
                    if (device_state_ == kDeviceStateSpeaking &&
                        protocol_ && protocol_->IsAudioChannelOpened() &&
                        listening_mode_ != kListeningModeManualStop) {
                        SetDeviceState(kDeviceStateListening);
                        idle_grace_count_ = 0;
                    } else {
                        idle_grace_count_++;
                    }
                }
                TryFinishPendingIdle();
            }
            if (idle_sleep_count_ == 10) {
                ESP_LOGI(TAG, "Idle 10s, dim backlight slowly");
                auto backlight = Board::GetInstance().GetBacklight();
                if (backlight != nullptr && backlight->brightness() > 5) {
                    backlight->SetBrightness(5, false, 5000);
                }
            }
#if ENABLE_PCA9557
            /* 待机期间持续跟随充电状态，插线后指示灯要能立刻亮起 */
            if (device_state_ == kDeviceStateIdle && idle_sleep_count_ >= 10) {
                SetPowerIndicatorForIdle();
            }
#endif
            if (device_state_ == kDeviceStateConnecting && !UserWakeGuardActive() &&
                protocol_ && !protocol_->IsAudioChannelOpened()) {
                ESP_LOGW(TAG, "Wake connect window ended, back to idle");
                SetDeviceState(kDeviceStateIdle);
            }
            if (idle_sleep_count_ >= 30 && CanEnterSleepMode() && deepsleep_idle_timeout_reached()) {
                if (UserWakeGuardActive()) {
                    idle_sleep_count_ = 0;
                } else {
                    EnterStandby();
                }
            }
            PrintResetHistoryIfNeeded();
            
            auto display = Board::GetInstance().GetDisplay();
            display->UpdateStatusBar();
        
            // Print the debug info every 10 seconds
            if (clock_ticks_ % 10 == 0) {
                // SystemInfo::PrintTaskCpuUsage(pdMS_TO_TICKS(1000));
                // SystemInfo::PrintTaskList();
                SystemInfo::PrintHeapStats();
            }
        }
    }
}

void Application::ClearPhotoDisplay() {
    // The old photo answer also feeds the karaoke/caption timer. Stop it here,
    // otherwise it keeps calling ShowKaraokeLine() and overwrites the local
    // "在的" text after an interrupt.
    ResetSpeechCaptions();
    if (auto display = Board::GetInstance().GetDisplay()) {
        display->SetPreviewImage(nullptr);
        display->SetChatMessage("system", "");
    }
    photo_display_active_.store(false);
}

bool Application::StartPhotoJob(int mcp_id, const std::string& question, PhotoReply reply) {
    std::lock_guard<std::mutex> lock(photo_mutex_);
    if (photo_job_) {
        ESP_LOGW(TAG, "Photo job rejected: previous job still active");
        return false;
    }
    auto job = std::make_shared<PhotoJob>();
    job->generation = ++photo_generation_;
    photo_answer_pending_.store(false, std::memory_order_relaxed);
    job->mcp_id = mcp_id;
    job->question = question;
    job->reply = std::move(reply);
    job->jpeg = std::make_shared<std::vector<uint8_t>>();
    auto* arg = new PhotoTaskArg{this, job};
    if (xTaskCreate(PhotoTaskEntry, "photo_job", 10240, arg, 2, nullptr) != pdPASS) {
        delete arg;
        ESP_LOGE(TAG, "Failed to create photo job task");
        return false;
    }
    photo_job_ = job;
    ESP_LOGI(TAG, "Photo job started: generation=%u mcp_id=%d",
             (unsigned)job->generation, mcp_id);
    return true;
}

bool Application::HasActivePhotoJob() {
    std::lock_guard<std::mutex> lock(photo_mutex_);
    return photo_job_ != nullptr;
}

bool Application::CancelPhotoJob(const char* reason) {
    std::shared_ptr<PhotoJob> job;
    uint32_t generation = 0;
    {
        std::lock_guard<std::mutex> lock(photo_mutex_);
        job = photo_job_;
        if (!job) {
            return false;
        }
        generation = job->generation;
        job->cancelled.store(true);
        photo_job_.reset();
        ++photo_generation_;
        photo_answer_pending_.store(false, std::memory_order_relaxed);
    }

    // Invalidate queued TF writes and make the display clear immediately.
    // The photo task may still be inside a blocking HTTP call; it holds its
    // own shared_ptr to the JPEG and will drop the result by generation.
    Board::GetInstance().CancelPhotoTfSave(generation);
    ClearPhotoDisplay();
    suppress_tts_until_us_.store(esp_timer_get_time() + 5LL * 1000 * 1000);
    ESP_LOGW(TAG, "PhotoCancelled generation=%u reason=%s",
             (unsigned)generation, reason != nullptr ? reason : "unknown");
    return true;
}

void Application::NotifyPhotoUploadDone(uint32_t generation, const std::string& result) {
    Schedule([this, generation, result]() {
        OnPhotoUploadDone(generation, result);
    });
}

void Application::NotifyPhotoTfDone(uint32_t generation, bool success) {
    Schedule([this, generation, success]() {
        OnPhotoTfDone(generation, success);
    });
}

void Application::NotifyPhotoTfUnavailable(uint32_t generation) {
    Schedule([this, generation]() {
        OnPhotoTfUnavailable(generation);
    });
}

void Application::NotifyPhotoCaptured(uint32_t generation) {
    Schedule([this, generation]() {
        {
            std::lock_guard<std::mutex> lock(photo_mutex_);
            if (!photo_job_ || photo_job_->generation != generation ||
                photo_job_->cancelled.load()) {
                return;
            }
        }
        // 抓拍完成后立即开始等待音乐，不把 TF 探测和云端上传的等待留给用户。
        wait_cue_active_.store(true, std::memory_order_relaxed);
        wait_cue_until_us_.store(esp_timer_get_time() + 20000LL * 1000,
                                 std::memory_order_relaxed);
        ESP_LOGI(TAG, "Photo captured: play wait music");
        audio_service_.AbortPlayback();
        audio_service_.PlaySound(Lang::Sounds::OGG_WAIT_MUSIC, 20);
    });
}

void Application::OnPhotoUploadDone(uint32_t generation, const std::string& result) {
    std::shared_ptr<PhotoJob> job;
    PhotoReply reply;
    int mcp_id = 0;
    bool send_reply = false;
    bool released = false;
    {
        std::lock_guard<std::mutex> lock(photo_mutex_);
        job = photo_job_;
        if (!job || job->generation != generation || job->cancelled.load()) {
            ESP_LOGI(TAG, "Drop stale photo result generation=%u", (unsigned)generation);
            return;
        }
        job->upload_done = true;
        job->result = result;
        // The photo answer is about to be spoken. Clear the preview/text when
        // that TTS finishes (or on interrupt/idle), not before the answer.
        photo_display_active_.store(true);
        if (!job->reply_sent) {
            job->reply_sent = true;
            reply = job->reply;
            mcp_id = job->mcp_id;
            send_reply = true;
        }
        if (job->upload_done && job->tf_done) {
            photo_job_.reset();
            released = true;
        }
    }
    if (send_reply && reply) {
        photo_answer_pending_.store(true, std::memory_order_relaxed);
        reply(mcp_id, result);
    }
    if (released) {
        ESP_LOGI(TAG, "Photo JPEG released generation=%u", (unsigned)generation);
    }
}

void Application::OnPhotoTfDone(uint32_t generation, bool success) {
    std::shared_ptr<PhotoJob> job;
    bool released = false;
    {
        std::lock_guard<std::mutex> lock(photo_mutex_);
        job = photo_job_;
        if (!job || job->generation != generation || job->cancelled.load()) {
            return;
        }
        job->tf_done = true;
        if (job->upload_done && job->tf_done) {
            photo_job_.reset();
            released = true;
        }
    }
    ESP_LOGI(TAG, "Photo TF done generation=%u success=%d", (unsigned)generation, success ? 1 : 0);
    if (released) {
        ESP_LOGI(TAG, "Photo JPEG released generation=%u", (unsigned)generation);
    }
}

void Application::OnPhotoTfUnavailable(uint32_t generation) {
    std::shared_ptr<PhotoJob> job;
    bool released = false;
    {
        std::lock_guard<std::mutex> lock(photo_mutex_);
        job = photo_job_;
        if (!job || job->generation != generation || job->cancelled.load()) {
            return;
        }
        job->tf_done = true;
        if (job->upload_done && job->tf_done) {
            photo_job_.reset();
            released = true;
        }
    }
    // 等待音乐已在抓拍完成时启动；这里只记录 TF 状态，不重复打断播放。
    ESP_LOGW(TAG, "TF card unavailable for photo generation=%u, continue cloud",
             (unsigned)generation);
    if (released) {
        ESP_LOGI(TAG, "Photo JPEG released generation=%u", (unsigned)generation);
    }
}

void Application::RunPhotoJob(Application* app, std::shared_ptr<PhotoJob> job) {
    auto& board = Board::GetInstance();
    auto* camera = board.GetCamera();
    const uint32_t generation = job->generation;
    if (camera == nullptr) {
        app->NotifyPhotoUploadDone(generation,
            "{\"success\": false, \"message\": \"Camera is not available\"}");
        // No TF save will be queued on this path. Mark it done so the job can
        // be released; otherwise photo_job_ stays active and all later photos
        // are rejected as "Camera busy" until a wake/cancel or reboot.
        app->NotifyPhotoTfDone(generation, false);
        return;
    }

    // With CONFIG_CAMERA_PSRAM_DMA the camera DMA buffers live in PSRAM.
    // One QVGA RGB565 frame is 320*240*2 = 153,600 B; wait briefly for a
    // transiently fragmented heap to free a frame-sized block, but never
    // reject the photo on this heuristic. The camera allocator is the real
    // arbiter: if it cannot allocate, CaptureToJpeg reports the error.
    constexpr size_t kPhotoPsramWaitBlock = 192 * 1024;
    size_t psram_largest = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);
    for (int i = 0; i < 20 && psram_largest < kPhotoPsramWaitBlock; ++i) {
        vTaskDelay(pdMS_TO_TICKS(100));
        psram_largest = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);
    }
    const size_t dma_largest =
        heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    ESP_LOGI(TAG, "Photo memory: psram_largest=%u internal_dma_largest=%u",
             (unsigned)psram_largest, (unsigned)dma_largest);
    if (psram_largest < kPhotoPsramWaitBlock) {
        ESP_LOGW(TAG, "Photo memory fragmented (psram_largest=%u), attempting capture anyway",
                 (unsigned)psram_largest);
    }

    board.LockPhotoBus();
    const esp_err_t capture_err = camera->CaptureToJpeg(*job->jpeg, 80);
    board.UnlockPhotoBus();
    // Keep the camera/driver initialized for this session. Idle/standby
    // transitions call Suspend() once, instead of deinit/reinit every photo.

    if (job->cancelled.load()) {
        // Only hide the preview; do NOT call camera->ClearPreview() here.
        // The camera driver stays initialized for this session, and
        // ClearPreview() frees preview_image_.data, which would leave the next
        // Capture() without a preview buffer until the next full init.
        if (!app->HasActivePhotoJob()) {
            if (auto display = board.GetDisplay()) {
                display->SetPreviewImage(nullptr);
            }
        }
        ESP_LOGI(TAG, "Photo job cancelled after capture generation=%u", (unsigned)generation);
        return;
    }
    if (capture_err != ESP_OK || job->jpeg->empty()) {
        ESP_LOGE(TAG, "Photo job capture failed generation=%u err=%s",
                 (unsigned)generation, esp_err_to_name(capture_err));
        app->NotifyPhotoUploadDone(generation,
            "{\"success\": false, \"message\": \"Failed to capture photo\"}");
        // Capture failed before TF enqueue: mark TF as done so the shared_ptr
        // job is released instead of blocking every later photo.
        app->NotifyPhotoTfDone(generation, false);
        return;
    }

    // 抓拍成功后立即进入等待音乐状态，覆盖 TF 探测和云端识别的等待时间。
    app->NotifyPhotoCaptured(generation);

    // TF is optional: probe once, queue the same JPEG. The TF worker owns
    // SPI/shared pins and never touches the camera.
    bool tf_available = false;
    bool tf_queued = false;
    if (!job->cancelled.load()) {
        tf_available = board.ProbeTfCard();
        if (tf_available) {
            {
                std::lock_guard<std::mutex> lock(app->photo_mutex_);
                app->photo_tf_missing_notified_ = false;
            }
            tf_queued = board.EnqueuePhotoTfSave(job->jpeg, generation);
        }
    }
    if (!tf_queued) {
        if (tf_available) {
            // Card is present but the save could not be queued: do not show
            // the "no TF card" prompt.
            app->NotifyPhotoTfDone(generation, false);
        } else {
            app->NotifyPhotoTfUnavailable(generation);
        }
    }

    std::string result = camera->ExplainJpeg(job->jpeg->data(), job->jpeg->size(),
                                             job->question, &job->cancelled);
    app->NotifyPhotoUploadDone(generation, result);

    // CancelPhotoJob() already cleared the display when this job was
    // invalidated. Do not clear again here: a newer photo job may own the
    // preview by the time this upload returns.
    ESP_LOGI(TAG, "Photo job task done generation=%u result_len=%u",
             (unsigned)generation, (unsigned)result.size());
}

void Application::PhotoTaskEntry(void* arg) {
    auto* task_arg = static_cast<PhotoTaskArg*>(arg);
    Application* app = task_arg->app;
    auto job = std::move(task_arg->job);
    delete task_arg;

    // RunPhotoJob owns job/result only for its own stack frame. When it
    // returns, all local C++ objects are destroyed; then the task can safely
    // delete itself. Previously vTaskDelete(nullptr) ran while job and result
    // were still alive, so their destructors never executed.
    app->photo_task_active_.fetch_add(1);
    RunPhotoJob(app, std::move(job));
    app->photo_task_active_.fetch_sub(1);
    vTaskDelete(nullptr);
}

void Application::RestartTurnFromWake(uint32_t epoch, const char* source) {
    const char* who = source != nullptr ? source : "Wake word";
    if (epoch != wake_epoch_.load(std::memory_order_relaxed)) {
        return;
    }
    ESP_LOGI(TAG, "%s in listening, restart turn (epoch=%u)", who, (unsigned)epoch);
    aborted_ = true;
    barge_in_pending_ = false;
    CancelPendingIdle();
    tts_stream_active_.store(false);
    tts_waiting_for_drain_.store(false);
    tts_segment_stopped_.store(false);
    follow_on_open_.store(false);
    speaking_hold_until_us_.store(0);
    audio_service_.AbortPlayback();
    QueueListenStart(true);
    // The local recognizer stops itself on a hit. Listening -> Listening
    // skips SetDeviceState, so it must be re-armed here as well.
    audio_service_.EnableSpeakingCommand(true);
    barge_in_quick_listen_.store(true);
    PlayWakeAck(epoch, who);
}

void Application::OnWakeWordDetected() {
    uint32_t epoch = 0;
    const int64_t detected_us = local_detected_us_.load(std::memory_order_acquire);
    if (device_state_ == kDeviceStateActivating) {
        SetDeviceState(kDeviceStateIdle);
        return;
    }
    if (!protocol_ || (device_state_ != kDeviceStateIdle &&
        device_state_ != kDeviceStateSpeaking && device_state_ != kDeviceStateListening)) return;
    if (!AcceptWakeSource(epoch, "Wake word", detected_us)) {
        if (device_state_ == kDeviceStateListening || device_state_ == kDeviceStateSpeaking) {
            audio_service_.EnableSpeakingCommand(true, device_state_ == kDeviceStateSpeaking);
        } else if (device_state_ == kDeviceStateIdle) {
            audio_service_.EnableWakeWordDetection(true);
        }
        return;
    }
    // Any barge-in invalidates the previous photo turn before any audio prompt.
    // Cancel is non-blocking: in-flight HTTP keeps its own shared_ptr and its
    // result is dropped by generation; the visible preview is cleared now.
    CancelPhotoJob("wake_word");
    // Even if the photo job already completed, hide its preview/text so the
    // local "在的" text is visible and the interrupted photo cannot linger.
    ClearPhotoDisplay();

    if (device_state_ == kDeviceStateIdle) {
        NoteUserWake();
        if (!protocol_->IsAudioChannelOpened()) {
            SetDeviceState(kDeviceStateConnecting);
            if (!protocol_->OpenAudioChannel()) {
                audio_service_.CancelListenPreRollCapture();
                audio_service_.EnableWakeWordDetection(false);
                Board::GetInstance().SetCellularLowPower(false);
                Board::GetInstance().OnServerUnreachable();
                ESP_LOGW(TAG, "Wake word connect failed, stay on connecting screen");
                return;
            }
        }

        auto wake_word = audio_service_.GetLastWakeWord();
        ESP_LOGI(TAG, "Wake word detected: %s", wake_word.c_str());
#if CONFIG_USE_AFE_WAKE_WORD || CONFIG_USE_CUSTOM_WAKE_WORD
        // Do not upload the wake word audio or a separate "listen detect"
        // turn. The cloud otherwise transcribes the wake word / stale pre-roll
        // and creates a duplicate wake-ack turn before the real command.
        SetListeningMode(PrepareListeningModeForChat());
#else
        SetListeningMode(PrepareListeningModeForChat());
        // Play the pop up sound to indicate the wake word is detected
        audio_service_.PlaySound(Lang::Sounds::OGG_POPUP);
#endif
        PlayWakeAck(epoch, "Wake word idle");
    } else if (device_state_ == kDeviceStateSpeaking) {
        auto wake_word = audio_service_.GetLastWakeWord();
        ESP_LOGI(TAG, "Wake word barge-in: %s", wake_word.c_str());
        // No EncodeWakeWord here: those packets are discarded anyway, and
        // encoding 66 packets delayed the local 在的 by ~670 ms.
        aborted_ = true;
        barge_in_pending_ = false;
        CancelPendingIdle();
        tts_stream_active_.store(false);
        tts_waiting_for_drain_.store(false);
        tts_segment_stopped_.store(false);
        follow_on_open_.store(false);
        speaking_hold_until_us_.store(0);
        listen_hold_until_us_.store(0);
        audio_service_.AbortPlayback();
        barge_in_quick_listen_.store(true);
        EnqueueProtocolTask([this]() {
            if (protocol_) {
                protocol_->SendAbortSpeaking(kAbortReasonWakeWordDetected);
            }
        });
        // 不把「小慧小慧」当成本轮指令。服务器 notify 触发的 TTS 偶发 packets=0，
        // 用本地音效保证一定能听到「在的」。同时压掉服务器针对同一唤醒回的 TTS，
        // 避免本地和云端各说一遍。统一由 PlayWakeAck 负责。
        // A single listen start follows the abort, even with a live AFE.
        SetListeningMode(PrepareListeningModeForChat());
        PlayWakeAck(epoch, "Wake word barge-in");
    } else if (device_state_ == kDeviceStateListening) {
        // The photo answer text can still be on screen after TTS stopped, so
        // the device is Listening. A new "小惠" must still acknowledge and
        // restart the turn instead of silently doing nothing.
        RestartTurnFromWake(epoch, "Wake word");
    }
}

namespace {
size_t CaptionUtf8Count(const std::string& text) {
    size_t count = 0;
    for (size_t i = 0; i < text.size();) {
        const unsigned char c = static_cast<unsigned char>(text[i]);
        size_t len = 1;
        if ((c & 0x80) == 0) {
            len = 1;
        } else if ((c & 0xE0) == 0xC0) {
            len = 2;
        } else if ((c & 0xF0) == 0xE0) {
            len = 3;
        } else if ((c & 0xF8) == 0xF0) {
            len = 4;
        }
        if (i + len > text.size()) {
            break;
        }
        i += len;
        count++;
    }
    return count;
}
}

void Application::ResetSpeechCaptions() {
    std::lock_guard<std::mutex> lock(speech_caption_mutex_);
    speech_captions_.clear();
    speech_caption_enqueued_ms_ = 0;
    speech_caption_active_.store(false);
    speech_caption_index_ = 0;
    speech_caption_show_us_ = 0;
    speech_caption_shown_text_.clear();
    speech_caption_shown_chars_ = static_cast<size_t>(-1);
    audio_service_.ResetPlaybackClock();
    if (speech_caption_timer_ != nullptr) {
        esp_timer_stop(speech_caption_timer_);
    }
}

void Application::EnqueueSpeechCaption(const std::string& text) {
    if (text.empty()) {
        return;
    }
    bool add_caption = true;
    {
        std::lock_guard<std::mutex> lock(speech_caption_mutex_);
        if (!speech_captions_.empty() && speech_captions_.back().end_ms == 0) {
            auto& last = speech_captions_.back();
            if (last.text == text) {
                // Exact retransmission of the sentence currently on screen.
                add_caption = false;
            } else if (text.size() > last.text.size() &&
                       text.compare(0, last.text.size(), last.text) == 0) {
                // Server sends cumulative streaming text ("A" then "A, B").
                // Replace the open caption instead of showing the prefix twice.
                last.text = text;
                add_caption = false;
            } else if (last.text.size() > text.size() &&
                       last.text.compare(0, text.size(), text) == 0) {
                // Shorter retransmission; keep the longer caption.
                add_caption = false;
            } else {
                last.end_ms = speech_caption_enqueued_ms_;
            }
        }
        if (add_caption) {
            SpeechCaption caption;
            caption.text = text;
            caption.start_ms = speech_caption_enqueued_ms_;
            speech_captions_.push_back(std::move(caption));
        }
        speech_caption_active_.store(true);
    }
    if (speech_caption_timer_ != nullptr) {
        esp_timer_stop(speech_caption_timer_);
        esp_timer_start_periodic(speech_caption_timer_, 100 * 1000);
    }
}

void Application::NoteSpeechCaptionAudio(int frame_ms) {
    if (frame_ms <= 0) {
        frame_ms = 60;
    }
    std::lock_guard<std::mutex> lock(speech_caption_mutex_);
    speech_caption_enqueued_ms_ += static_cast<uint32_t>(frame_ms);
}

void Application::CloseSpeechCaptionAudio() {
    std::lock_guard<std::mutex> lock(speech_caption_mutex_);
    if (!speech_captions_.empty() && speech_captions_.back().end_ms == 0) {
        speech_captions_.back().end_ms = speech_caption_enqueued_ms_;
    }
}

void Application::UpdateSpeechCaption() {
    if (ack_text_owner_.load(std::memory_order_relaxed)) {
        return;
    }
    std::string text;
    uint32_t duration_ms = 1000;
    bool active = false;
    bool can_advance = false;
    bool last_finished = false;
    const int64_t now = esp_timer_get_time();
    {
        std::lock_guard<std::mutex> lock(speech_caption_mutex_);
        if (speech_captions_.empty()) {
            if (speech_caption_timer_ != nullptr) {
                esp_timer_stop(speech_caption_timer_);
            }
            return;
        }
        active = true;
        if (speech_caption_index_ >= speech_captions_.size()) {
            speech_caption_index_ = speech_captions_.size() - 1;
        }
        if (speech_caption_show_us_ == 0) {
            speech_caption_show_us_ = now;
        }

        auto scroll_ms_of = [&](size_t index) {
            const size_t chars = CaptionUtf8Count(speech_captions_[index].text);
            uint32_t ms = static_cast<uint32_t>(chars * 220);
            if (ms < 1000) {
                ms = 1000;
            }
            const auto& sentence = speech_captions_[index];
            if (sentence.end_ms > sentence.start_ms) {
                const uint32_t audio_ms = sentence.end_ms - sentence.start_ms;
                if (audio_ms > ms) {
                    ms = audio_ms;
                }
            }
            return ms;
        };

        uint32_t elapsed = static_cast<uint32_t>((now - speech_caption_show_us_) / 1000);
        while (speech_caption_index_ + 1 < speech_captions_.size() &&
               speech_captions_[speech_caption_index_].end_ms != 0 &&
               elapsed >= scroll_ms_of(speech_caption_index_)) {
            speech_caption_index_++;
            speech_caption_show_us_ = now;
            elapsed = 0;
        }

        const auto& sentence = speech_captions_[speech_caption_index_];
        text = sentence.text;
        duration_ms = scroll_ms_of(speech_caption_index_);
        can_advance = sentence.end_ms != 0;
        const auto& last = speech_captions_.back();
        last_finished = speech_caption_index_ + 1 == speech_captions_.size() &&
                        last.end_ms != 0 && elapsed >= duration_ms;
        uint32_t used = elapsed;
        if (used > duration_ms) {
            used = duration_ms;
        }
        const size_t chars = CaptionUtf8Count(text);
        size_t spoken = 0;
        if (chars > 0 && duration_ms > 0) {
            spoken = static_cast<size_t>(static_cast<uint64_t>(used) * chars / duration_ms);
            if (spoken > chars) {
                spoken = chars;
            }
        }
        if (text == speech_caption_shown_text_ && spoken < speech_caption_shown_chars_) {
            spoken = speech_caption_shown_chars_;
        }
        if (!can_advance && spoken >= chars && chars > 0) {
            spoken = chars - 1;
        }

        if (text == speech_caption_shown_text_ && spoken == speech_caption_shown_chars_) {
            active = false;
        } else {
            speech_caption_shown_text_ = text;
            speech_caption_shown_chars_ = spoken;
        }
        if (last_finished && !tts_stream_active_.load() && audio_service_.IsPlaybackIdle()) {
            if (speech_caption_timer_ != nullptr) {
                esp_timer_stop(speech_caption_timer_);
            }
            speech_caption_active_.store(false);
        }
    }
    if (!active) {
        return;
    }
    Board::GetInstance().GetDisplay()->ShowKaraokeLine(text.c_str(), speech_caption_shown_chars_);
}

void Application::AbortSpeaking(AbortReason reason) {
    ESP_LOGI(TAG, "Abort speaking");
    wait_cue_active_.store(false, std::memory_order_relaxed);
    wait_cue_until_us_.store(0, std::memory_order_relaxed);
    aborted_ = true;
    accept_downlink_until_us_.store(0);
    speaking_hold_until_us_.store(0);
    listen_hold_until_us_.store(0);
    tts_segment_stopped_.store(false);
    follow_on_open_.store(false);
    barge_in_pending_ = false;
    CancelPendingIdle();
    tts_stream_active_.store(false);
    tts_waiting_for_drain_.store(false);
    ResetSpeechCaptions();
    audio_service_.AbortPlayback();
    EnqueueProtocolTask([this, reason]() {
        if (protocol_) {
            protocol_->SendAbortSpeaking(reason);
        }
    });
    // 不要等服务器的 tts stop 再回到聆听。4G 上这一来回常常要数秒，
    // 打断之后用户接着说的话会全部被拖住。
    if (device_state_ == kDeviceStateSpeaking &&
        listening_mode_ != kListeningModeManualStop) {
        SetDeviceState(kDeviceStateListening);
    }
}

bool Application::TtsTextContains(const char* needle) {
    if (needle == nullptr) {
        return false;
    }
    std::lock_guard<std::mutex> lock(tts_text_mutex_);
    return tts_sentence_a_.find(needle) != std::string::npos ||
           tts_sentence_b_.find(needle) != std::string::npos;
}

bool Application::IsTtsPlaybackActive() {
    return tts_stream_active_.load() || !audio_service_.IsPlaybackIdle();
}

void Application::CancelPendingIdle() {
    if (pending_idle_) {
        ESP_LOGI(TAG, "Cancel pending idle/standby");
    }
    pending_idle_ = false;
    idle_grace_count_ = 0;
}

void Application::ArmDownlinkGrace() {
    const int64_t now = esp_timer_get_time();
    // 无论这句话里有没有「播放」，都先收下后续音频。
    // 歌曲按小段结束，下一段常常晚到，句子文本也不一定含这个词。
    const int64_t accept_until = now + 1500 * 1000;
    int64_t prev_accept = accept_downlink_until_us_.load();
    while (accept_until > prev_accept &&
           !accept_downlink_until_us_.compare_exchange_weak(prev_accept, accept_until)) {
    }

    // Long TTS replies (e.g. photo explanations) are NOT songs. The old
    // PlaybackOutputMs()>=1500 condition made every long reply hold the
    // Speaking state for 1s after audio ended, losing the user's next words.
    const bool song_like = !barge_in_quick_listen_.load() &&
                           (follow_on_open_.load() || TtsTextContains("播放"));
    // 歌的段与段之间留一点空档接住 4G 晚到的下一段。
    // 1 秒会让用户下一句开头被吞；600ms 已能覆盖大多数段间抖动，
    // 普通回答仍然不等，缓冲一空就切聆听。
    constexpr int64_t kSongSegmentHoldUs = 600LL * 1000;
    const int64_t hold_us = song_like ? kSongSegmentHoldUs : 0;
    const int64_t hold_until = now + hold_us;
    int64_t prev_hold = speaking_hold_until_us_.load();
    while (hold_until > prev_hold &&
           !speaking_hold_until_us_.compare_exchange_weak(prev_hold, hold_until)) {
    }
    if (song_like) {
        int64_t prev_listen = listen_hold_until_us_.load();
        while (hold_until > prev_listen &&
               !listen_hold_until_us_.compare_exchange_weak(prev_listen, hold_until)) {
        }
        follow_on_idle_us_.store(1200 * 1000);
    }
    tts_segment_stopped_.store(true);
    ESP_LOGI(TAG, "Segment ended, keep playback open for %lld ms",
             static_cast<long long>(hold_us / 1000));
}

bool Application::SpeakingHoldActive() const {
    return esp_timer_get_time() < speaking_hold_until_us_.load();
}

void Application::MaybeReturnToListening() {
    if (device_state_ != kDeviceStateSpeaking) {
        return;
    }
    if (listening_mode_ == kListeningModeManualStop) {
        return;
    }
    if (tts_stream_active_.load() || !audio_service_.IsPlaybackIdle()) {
        return;
    }
    if (SpeakingHoldActive()) {
        return;
    }
    if (!tts_segment_stopped_.load()) {
        return;
    }
    if (protocol_ && !protocol_->IsAudioChannelOpened()) {
        return;
    }
    tts_segment_stopped_.store(false);
    // The acknowledgement already ran in Listening. Do not replay the
    // following TTS when it ends.
    barge_in_quick_listen_.store(false);
    ESP_LOGI(TAG, "Segment playback finished, return to listening");
    SetDeviceState(kDeviceStateListening);
    // A photo turn is only displayed for the duration of its spoken answer.
    // Clear it as soon as that answer finishes so it cannot linger into the
    // next user command.
    if (photo_display_active_.load()) {
        ClearPhotoDisplay();
    }
}

void Application::ResumePlaybackFromDownlink() {
    ESP_LOGI(TAG, "Resume playback from downlink after tts stop");
    const int64_t now = esp_timer_get_time();
    accept_downlink_until_us_.store(now + 1500 * 1000);
    last_downlink_us_.store(now);
    tts_segment_stopped_.store(false);
    const bool song_like = audio_service_.PlaybackOutputMs() >= 1500 ||
                           TtsTextContains("播放");
    follow_on_idle_us_.store(song_like ? 1200 * 1000 : 600 * 1000);
    follow_on_open_.store(true);
    tts_stream_active_.store(true);
    tts_waiting_for_drain_.store(false);
    // 下一段已经到了，这段空档的等待作废，避免播着播着被拉回聆听。
    speaking_hold_until_us_.store(0);
    audio_service_.ContinuePlaybackStream();
    Schedule([this]() {
        listen_sleep_count_ = 0;
        CancelPendingIdle();
        if (device_state_ == kDeviceStateListening || device_state_ == kDeviceStateIdle) {
            SetDeviceState(kDeviceStateSpeaking);
        }
    });
}

void Application::RequestEnterIdle(int grace_seconds) {
    if (grace_seconds < 0) {
        grace_seconds = 0;
    }
    pending_idle_ = true;
    idle_grace_needed_ = grace_seconds;
    idle_grace_count_ = 0;

    if (tts_stream_active_.load()) {
        // Channel/network dropped mid-stream: play whatever is already buffered.
        tts_stream_active_.store(false);
        tts_waiting_for_drain_.store(true);
        audio_service_.EndPlaybackStream();
    }

    ESP_LOGI(TAG, "Request idle/standby after playback + %ds grace", grace_seconds);
    TryFinishPendingIdle();
}

void Application::TryFinishPendingIdle() {
    if (!pending_idle_) {
        return;
    }
    if (UserWakeGuardActive()) {
        idle_grace_count_ = 0;
        return;
    }

    if (tts_stream_active_.load() || !audio_service_.IsPlaybackIdle() || SpeakingHoldActive()) {
        idle_grace_count_ = 0;
        return;
    }

    // Playback finished: return to Listening only if the session is still alive.
    if (device_state_ == kDeviceStateSpeaking) {
        if (protocol_ && protocol_->IsAudioChannelOpened() &&
            listening_mode_ != kListeningModeManualStop) {
            SetDeviceState(kDeviceStateListening);
            idle_grace_count_ = 0;
            return;
        }
        // Channel already closed (e.g. WiFi drop): keep UI until grace elapses.
    }

    if (idle_grace_count_ < idle_grace_needed_) {
        return;
    }

    pending_idle_ = false;
    idle_grace_count_ = 0;
    ESP_LOGI(TAG, "Playback done + grace elapsed, enter standby");
    SetDeviceState(kDeviceStateIdle);
}

void Application::SetListeningMode(ListeningMode mode) {
    listening_mode_ = mode;
    SetDeviceState(kDeviceStateListening);
}

ListeningMode Application::PrepareListeningModeForChat() {
#if CONFIG_USE_DEVICE_AEC
    auto codec = Board::GetInstance().GetAudioCodec();
    if (codec != nullptr && codec->input_reference()) {
        // Prompt-to-speak: auto-arm AEC for this chat session.
        // VAD remains active. Use reference cancellation for TTS and the local wake cue.
        if (aec_mode_ != kAecOnDeviceSide) {
            aec_mode_ = kAecOnDeviceSide;
            ESP_LOGI(TAG, "Auto-enable device AEC for chat barge-in");
        }
        return kListeningModeRealtime;
    }
#endif
#if CONFIG_USE_SERVER_AEC
    if (aec_mode_ == kAecOnServerSide) {
        return kListeningModeRealtime;
    }
#endif
    // Without AEC the uplink would mostly carry the speaker's own TTS audio,
    // and the extra encoding competes with playback for CPU/bandwidth (causing
    // underruns). Stop the mic uplink while speaking; barge-in requires AEC.
    return kListeningModeAutoStop;
}

void Application::DisableAecOnStandby() {
#if CONFIG_USE_DEVICE_AEC
    audio_service_.EnableDeviceAec(false);
    if (aec_mode_ == kAecOnDeviceSide) {
        aec_mode_ = kAecOff;
        ESP_LOGI(TAG, "Auto-disable device AEC on standby");
    }
#endif
}

void Application::SetDeviceState(DeviceState state) {
    if (device_state_ == state) {
        return;
    }

    // Hard guard: never open the standby/time screen while TTS audio still
    // plays. Do NOT treat device_state_==Speaking alone as "TTS active" —
    // after drain, Speaking can linger with an empty playback queue; blocking
    // on that state alone causes an endless "defer standby" loop every grace.
    if (state == kDeviceStateIdle && IsTtsPlaybackActive()) {
        ESP_LOGW(TAG, "Block idle while TTS active; defer standby");
        RequestEnterIdle(10);
        return;
    }
    
    clock_ticks_ = 0;
    auto previous_state = device_state_;
    if (previous_state == kDeviceStateIdle && state != kDeviceStateIdle) {
        Board::GetInstance().SetCellularLowPower(false);
    }
    device_state_ = state;
    if (state != kDeviceStateListening) {
        StopWaitCue("state change");
    }
    ESP_LOGI(TAG, "STATE: %s", STATE_STRINGS[device_state_]);
    if (cpu_full_lock_ != nullptr) {
        const bool want_full = state != kDeviceStateIdle;
        if (want_full && !cpu_full_held_) {
            esp_pm_lock_acquire(cpu_full_lock_);
        } else if (!want_full && cpu_full_held_) {
            esp_pm_lock_release(cpu_full_lock_);
        }
        cpu_full_held_ = want_full;
    }
    if (state != kDeviceStateSpeaking && state != kDeviceStateListening) {
        audio_service_.EnableSpeakingCommand(false);
    }
    if (state == kDeviceStateListening) {
        listen_silence_limit_.store(previous_state == kDeviceStateSpeaking
                                        ? kFollowUpSilenceSeconds : kInitialSilenceSeconds);
        QueueListenStart(false);
        if (!audio_service_.IsAudioProcessorRunning()) {
            audio_service_.EnableVoiceProcessing(true, false);
            audio_service_.EnableWakeWordDetection(false);
        }
#if CONFIG_USE_DEVICE_AEC
        // The mic feed separately follows the actual local acknowledgement.
        audio_service_.EnableDeviceAec(false);
#endif
    } else {
        if (previous_state == kDeviceStateListening) audio_service_.CloseUplinkTurn();
        audio_service_.SetUplinkMuted(state == kDeviceStateSpeaking &&
                                      listening_mode_ == kListeningModeRealtime);
    }

    // Send the state change event
    DeviceStateEventManager::GetInstance().PostStateChangeEvent(previous_state, state);

    auto& board = Board::GetInstance();
    auto display = board.GetDisplay();
    auto led = board.GetLed();
    auto backlight = Board::GetInstance().GetBacklight();
    led->OnStateChanged();

    // Photo preview is intentionally kept when entering Listening: the cloud
    // answer should appear under the photo. CancelPhotoJob/next Capture clears it.

    const bool photo_active = HasActivePhotoJob() || photo_task_active_.load() > 0;
    switch (state) {
        case kDeviceStateUnknown:
        case kDeviceStateIdle:
            if (photo_display_active_.load()) {
                ClearPhotoDisplay();
            }
            CancelUserWakeGuard();
            PrintResetHistoryIfNeeded();
            pending_idle_ = false;
            idle_grace_count_ = 0;
            barge_in_pending_ = false;
            barge_in_quick_listen_.store(false);
            pending_wake_stt_.store(0);
            audio_service_.CancelListenPreRollCapture();
            DisableAecOnStandby();
            display->SetStatus(Lang::Strings::STANDBY);
            display->SetEmotion("neutral");
            audio_service_.EnableVoiceProcessing(false);
            // 常开语音唤醒：空闲也保持咪头和「小慧小慧」识别，只有关机才停。
            // 输出/功放仍然关掉，避免待机里喇叭一直通电。
            audio_service_.EnableWakeWordDetection(kAlwaysOnVoiceWake);
            if (auto* codec = board.GetAudioCodec()) {
                codec->EnableInput(kAlwaysOnVoiceWake);
                codec->EnableOutput(false);
            }
            if (photo_active) {
                // A cancelled job can clear photo_job_ while CaptureToJpeg()
                // is still reading fb_. Keep the driver and P12 alive.
                ESP_LOGW(TAG, "Idle: keep camera alive while photo job is active");
            } else if (!board.TryLockPhotoBus()) {
                // TF worker or a just-started capture owns the bus.
                ESP_LOGW(TAG, "Idle: photo bus busy, keep camera alive");
            } else {
                if (auto* camera = board.GetCamera()) {
                    camera->Suspend();
                }
#if ENABLE_PCA9557
                if (pca9557_is_initialized()) {
                    pca9557_camera_power_set(false);
                }
#endif
                board.UnlockPhotoBus();
            }
            display->ShowTimeScreen();
#if ENABLE_PCA9557
            SetPowerIndicatorForIdle();
#endif
            Board::GetInstance().SetCellularLowPower(true);
            break;
        case kDeviceStateConnecting:
            display->HideTimeScreen();
            display->SetStatus(Lang::Strings::CONNECTING);
            display->SetEmotion("neutral");
            display->SetChatMessage("system", "");
            // 检测背光是否为0，如果是则设置为100
            
            if (backlight != nullptr && backlight->target_brightness() <= 5) {
                backlight->SetBrightness(100, false);
            }
#if ENABLE_PCA9557
            if (pca9557_is_initialized() && !power_ctrl_is_shutting_down()) {
                pca9557_indicator_set(true);
            }
#endif
            
            break;
        case kDeviceStateListening:
            // 检测背光是否为0，如果是则设置为100
            
            if (backlight != nullptr && backlight->target_brightness() <= 5) {
                backlight->SetBrightness(100, false);
            }
#if ENABLE_PCA9557
            if (pca9557_is_initialized() && !power_ctrl_is_shutting_down()) {
                pca9557_indicator_set(true);
            }
#endif
            listen_sleep_count_ = 0;
            listen_vad_pause_seconds_ = 0;
            stale_tts_seconds_ = 0;
            display->SetStatus(Lang::Strings::LISTENING);
            display->SetEmotion("neutral");
            display->HideTimeScreen();
            // Keep the command-word engine alive while Listening: cloud text can
            // remain on screen after TTS stops, and the user must still be able
            // to interrupt with "小惠".
            audio_service_.EnableSpeakingCommand(true);
            break;
        case kDeviceStateSpeaking:
            vad_speaking_ = false;
            display->SetStatus(Lang::Strings::SPEAKING);

            if (listening_mode_ != kListeningModeRealtime) {
                audio_service_.EnableVoiceProcessing(false);
                audio_service_.EnableSpeakingCommand(false);
                // Only AFE wake word can be detected in speaking mode
#if CONFIG_USE_AFE_WAKE_WORD
                audio_service_.EnableWakeWordDetection(true);
#else
                audio_service_.EnableWakeWordDetection(false);
#endif
            } else {
                // 播放时开着 AEC。只有「小慧小慧」才打断，其它人声继续播。
#if CONFIG_USE_DEVICE_AEC
                audio_service_.EnableDeviceAec(aec_mode_ == kAecOnDeviceSide);
#endif
                if (!audio_service_.IsAudioProcessorRunning()) {
                    audio_service_.EnableVoiceProcessing(true);
                }
                audio_service_.EnableWakeWordDetection(false);
#if CONFIG_USE_CUSTOM_WAKE_WORD && CONFIG_USE_DEVICE_AEC
                // 先关掉原始咪头上的唤醒，再用 AEC 之后的声音认「小慧小慧」。
                if (aec_mode_ == kAecOnDeviceSide) {
                    audio_service_.EnableSpeakingCommand(true, true);
                }
#endif
            }
            break;
        default:
            // Do nothing
            break;
    }
}

void Application::Reboot() {
    ESP_LOGI(TAG, "Rebooting...");
    esp_restart();
}

void Application::ReleaseProtocolTransport() {
    if (protocol_ == nullptr) {
        return;
    }
    ESP_LOGI(TAG, "Release protocol transport before radio switch");
    protocol_->ReleaseTransport();
}

void Application::ReconnectOnCurrentNetwork() {
    if (protocol_ == nullptr) {
        return;
    }
    ESP_LOGI(TAG, "Reconnect protocol on current network (no reboot)");
    if (protocol_->IsAudioChannelOpened()) {
        protocol_->CloseAudioChannel();
    }
    protocol_->ReleaseTransport();
    Schedule([this]() {
        bool ok = protocol_ && protocol_->Start();
        if (ok) {
            Board::GetInstance().OnProtocolConnected();
        } else {
            Board::GetInstance().OnServerUnreachable();
        }
        if (device_state_ == kDeviceStateConnecting ||
            device_state_ == kDeviceStateStarting ||
            device_state_ == kDeviceStateWifiConfiguring) {
            SetDeviceState(kDeviceStateIdle);
        }
    });
}

void Application::WakeWordInvoke(const std::string& wake_word) {
    if (device_state_ == kDeviceStateIdle) {
        ToggleChatState();
        Schedule([this, wake_word]() {
            if (protocol_) {
                protocol_->SendWakeWordDetected(wake_word); 
            }
        }); 
    } else if (device_state_ == kDeviceStateSpeaking) {
        Schedule([this]() {
            AbortSpeaking(kAbortReasonNone);
        });
    } else if (device_state_ == kDeviceStateListening) {   
        Schedule([this]() {
            if (protocol_) {
                protocol_->CloseAudioChannel();
            }
        });
    }
}

void Application::BargeInFromExternalWake(int64_t detected_us) {
    Schedule([this, detected_us]() {
        if (!protocol_ || (device_state_ != kDeviceStateListening &&
                           device_state_ != kDeviceStateSpeaking)) return;
        uint32_t epoch = 0;
        if (!AcceptWakeSource(epoch, "External wake", detected_us)) {
            return;
        }
        // GPIO9 is the external voice-chip wake. Treat it exactly like the
        // local wake path: invalidate the photo turn first. Otherwise the
        // in-flight upload keeps photo_job_ alive and the next take_photo
        // is rejected as "Camera busy".
        CancelPhotoJob("external_wake");
        ClearPhotoDisplay();

        if (device_state_ == kDeviceStateListening) {
            if (protocol_) {
                RestartTurnFromWake(epoch, "External wake");
            }
            return;
        }
        if (device_state_ != kDeviceStateSpeaking || !protocol_) {
            return;
        }
        ESP_LOGI(TAG, "External wake barge-in (voice chip GPIO9)");
        barge_in_quick_listen_.store(true);
        AbortSpeaking(kAbortReasonWakeWordDetected);
        if (device_state_ != kDeviceStateListening) {
            SetListeningMode(PrepareListeningModeForChat());
        }
        PlayWakeAck(epoch, "External wake barge-in");
    });
}

bool Application::CanEnterSleepMode() {
    if (device_state_ != kDeviceStateIdle) {
        return false;
    }
    // 常开语音唤醒：浅睡会停掉麦克风/唤醒词，除关机外不允许进入。
    if (kAlwaysOnVoiceWake) {
        return false;
    }
    // A cancelled photo can still be encoding/uploading on its task, and the
    // TF worker can still be writing. Light sleep stalls HTTP/SDSPI mid-transfer.
    if (HasActivePhotoJob() || photo_task_active_.load() > 0) {
        return false;
    }
    if (protocol_ && protocol_->IsAudioChannelOpened()) {
        return false;
    }
    if (!audio_service_.IsIdle()) {
        return false;
    }
    // 主控睡着时 4G 回包会丢，HTTP 请求做完再睡。
    if (http_ != nullptr && http_->IsBusy()) {
        return false;
    }
#if ENABLE_PCA9557
    if (power_ctrl_is_shutting_down()) {
        return false;
    }
#endif
    // Now it is safe to enter sleep mode
    return true;
}

bool Application::OnStandbyTick() {
    const time_t now = time(nullptr);
    if (now != standby_shown_time_) {
        standby_shown_time_ = now;
        if (auto* display = Board::GetInstance().GetDisplay()) {
            display->RefreshTimeScreenNow();
        }
    }
#if ENABLE_PCA9557
    // 低电关机任务靠 vTaskDelay 往下走，浅睡循环里系统节拍不走，必须醒来。
    if (power_ctrl_is_shutting_down()) {
        return true;
    }
#endif
    // 提前 1 秒醒：提醒任务 250ms 一拍，醒来后刚好在到点时派发。
    return http_ != nullptr && http_->NeedsWakeFromStandby(now, 1);
}

void Application::EnterStandby() {
    if (kAlwaysOnVoiceWake) {
        ESP_LOGW(TAG, "Standby sleep skipped: always-on voice wake");
        return;
    }
    auto& board = Board::GetInstance();
    // Cancelled photo jobs clear photo_job_ while their task may still be
    // encoding/uploading; the TF worker may also be mid-write. Defer light
    // sleep until the shared photo bus is really free.
    if (!board.TryLockPhotoBus()) {
        ESP_LOGW(TAG, "Standby deferred: photo bus busy");
        return;
    }
    if (HasActivePhotoJob() || photo_task_active_.load() > 0) {
        board.UnlockPhotoBus();
        ESP_LOGI(TAG, "Standby deferred: photo job active");
        return;
    }
    ESP_LOGI(TAG, "Idle >= 30s, enter standby sleep");
    auto camera = board.GetCamera();
    if (camera != nullptr) {
        camera->Suspend();
    }
#if ENABLE_PCA9557
    if (pca9557_is_initialized()) {
        pca9557_camera_power_set(false);
    }
#endif
    board.UnlockPhotoBus();
    auto backlight = board.GetBacklight();
    if (backlight != nullptr) {
        backlight->SetBrightness(5, false);
    }
    auto codec = board.GetAudioCodec();
    const bool wake_word_was_running = audio_service_.IsWakeWordRunning();
    if (wake_word_was_running) {
        audio_service_.EnableWakeWordDetection(false);
    }
    audio_service_.EnableVoiceProcessing(false);
    if (codec != nullptr) {
        codec->EnableInput(false);
        codec->EnableOutput(false);
    }
    // 主控睡着时服务器推下来的数据收不到，连接留着只会断；用到时再连。
    if (protocol_ != nullptr) {
        protocol_->ReleaseTransport();
    }
    board.SetPowerSaveMode(true);
    standby_shown_time_ = 0;

    deepsleep_enter_standby();

    board.SetPowerSaveMode(false);
    if (wake_word_was_running) {
        audio_service_.EnableWakeWordDetection(true);
    }
    if (deepsleep_last_wake_reason() == DEEPSLEEP_WAKE_REASON_TIMER) {
        // 提醒/同步/充电变化：屏幕保持微亮，处理完早点回去睡。
        idle_sleep_count_ = 15;
    } else {
        if (backlight != nullptr) {
            backlight->SetBrightness(100, false, 3000);
        }
        idle_sleep_count_ = 0;
    }
}

void Application::SendMcpMessage(const std::string& payload) {
    if (protocol_ == nullptr) {
        return;
    }
    // Publish on the protocol worker: MCP replies can be large and the 4G AT
    // lock may be held by a photo upload, so the main loop must not wait here.
    EnqueueProtocolTask([this, payload]() {
        if (protocol_ != nullptr) {
            protocol_->SendMcpMessage(payload);
        }
    });
}

void Application::SetAecMode(AecMode mode) {
    aec_mode_ = mode;
    Schedule([this]() {
        auto& board = Board::GetInstance();
        auto display = board.GetDisplay();
        switch (aec_mode_) {
        case kAecOff:
            audio_service_.EnableDeviceAec(false);
            display->ShowNotification(Lang::Strings::RTC_MODE_OFF);
            break;
        case kAecOnServerSide:
            audio_service_.EnableDeviceAec(false);
            display->ShowNotification(Lang::Strings::RTC_MODE_ON);
            break;
        case kAecOnDeviceSide:
            audio_service_.EnableDeviceAec(true);
            display->ShowNotification(Lang::Strings::RTC_MODE_ON);
            break;
        }

        // If the AEC mode is changed, close the audio channel
        if (protocol_ && protocol_->IsAudioChannelOpened()) {
            protocol_->CloseAudioChannel();
        }
    });
}

void Application::PlaySound(const std::string_view& sound) {
    audio_service_.PlaySound(sound);
}

void Application::CheckAndResetMicrophone(const Timer_Task& task) {
            Schedule([this, task]() {
            protocol_->OpenAudioChannel();
            audio_service_.EnableVoiceProcessing(false);
            auto& board = Board::GetInstance();
            auto display = board.GetDisplay();
            display->HideTimeScreen();
            if (!task.timeout_) {
            Alert(
                "提醒",  
                task.title.c_str(),  
                "mic_slash", 
                Lang::Sounds::OGG_NAOZHONG  
            );}
            else{Alert(
                "提醒",  
                task.title.c_str(),  
                "mic_slash", 
                Lang::Sounds::OGG_CHIYAO  
            );}
            vTaskDelay(300);
            ReminderTypeChoice(task);
            ESP_LOGI(TAG,"timer task end");
            });
}

void Application::SendNotifyMessage(const std::string& text, bool interrupt) {
    if (protocol_ == nullptr) {
        return;
    }

    if (xTaskGetCurrentTaskHandle() == main_event_loop_task_handle_) {
        protocol_->SendNotify(text, interrupt);
    } else {
        Schedule([this, text = std::move(text), interrupt]() {
            protocol_->SendNotify(text, interrupt);
        });
    }
}

void Application::NoteUserWake() {
    user_wake_guard_until_us_ = esp_timer_get_time() + 45 * 1000 * 1000;
    idle_sleep_count_ = 0;
    listen_sleep_count_ = 0;
    listen_vad_pause_seconds_ = 0;
    CancelPendingIdle();
    deepsleep_note_activity();
    Board::GetInstance().SetCellularLowPower(false);
    Board::GetInstance().SetPowerSaveMode(false);
}

bool Application::UserWakeGuardActive() const {
    return esp_timer_get_time() < user_wake_guard_until_us_;
}

void Application::CancelUserWakeGuard() {
    user_wake_guard_until_us_ = 0;
    wake_ack_pending_ = false;
    wake_connect_attempts_ = 0;
}

void Application::ScheduleWakeConnectRetry(uint32_t epoch) {
    if (wake_retry_pending_.exchange(true)) {
        return;
    }
    struct WakeRetryArg {
        Application* app;
        uint32_t epoch;
    };
    auto* arg = new WakeRetryArg{this, epoch};
    BaseType_t created = xTaskCreate([](void* p) {
        auto* a = static_cast<WakeRetryArg*>(p);
        vTaskDelay(pdMS_TO_TICKS(3000));
        a->app->Schedule([app = a->app, e = a->epoch]() { app->TryFinishUserWake(e); });
        delete a;
        vTaskDelete(nullptr);
    }, "wake_retry", 4096, arg, 5, nullptr);
    if (created != pdPASS) {
        delete arg;
        wake_retry_pending_.store(false);
        ESP_LOGE(TAG, "Failed to create wake connect retry");
    }
}

bool Application::AcceptWakeSource(uint32_t& epoch, const char* source, int64_t detected_us) {
    const int64_t now = esp_timer_get_time();
    int64_t previous = last_wake_source_us_.load(std::memory_order_relaxed);
    while (detected_us > 0 && (previous == 0 || detected_us - previous >= 1500LL * 1000)) {
        if (last_wake_source_us_.compare_exchange_weak(
                previous, detected_us, std::memory_order_relaxed)) {
            // Both GPIO9 and MultiNet have exactly this one cut point.
            epoch = ++wake_epoch_;
            audio_service_.BeginWakeCapture(detected_us);
            audio_service_.HoldUplinkForWakeAck();
            ack_epoch_.store(0, std::memory_order_relaxed);
            pending_wake_stt_.store(epoch, std::memory_order_release);
            // Start the duplicate-ack mute before opening the channel: the
            // server can send its "在的" TTS start before PlayWakeAck() runs.
            drop_tts_until_us_.store(now + 6LL * 1000 * 1000);
            // Suppress old TTS text too, not only its audio: otherwise the
            // interrupted reply's last sentence appears after its audio aborted.
            suppress_tts_until_us_.store(now + 5LL * 1000 * 1000);
            ESP_LOGI(TAG, "Wake source accepted: %s epoch=%u",
                     source != nullptr ? source : "?", (unsigned)epoch);
            return true;
        }
    }
    ESP_LOGI(TAG, "Suppress duplicate wake source: %s",
             source != nullptr ? source : "?");
    return false;
}

void Application::MaybeStartWaitCue(int speech_ms) {
    const int64_t now = esp_timer_get_time();
    if (wait_cue_active_.load(std::memory_order_relaxed) &&
        now >= wait_cue_until_us_.load(std::memory_order_relaxed)) {
        wait_cue_active_.store(false, std::memory_order_relaxed);
    }
    // Ignore clicks, key noises and the wake-word tail. A real command is
    // longer than this; the cue is for the cloud wait after it ends.
    if (speech_ms < 600) {
        return;
    }
    if (device_state_ != kDeviceStateListening ||
        tts_stream_active_.load(std::memory_order_relaxed) ||
        wait_cue_active_.load(std::memory_order_relaxed)) {
        return;
    }
    // Never queue music behind the local wake ack or another prompt.
    if (!audio_service_.IsPlaybackIdle()) {
        return;
    }
    wait_cue_active_.store(true, std::memory_order_relaxed);
    wait_cue_until_us_.store(now + 4000LL * 1000, std::memory_order_relaxed);
    ESP_LOGI(TAG, "Wait cue start after %d ms speech", speech_ms);
    // wait_music.ogg is 20 ms/packet; the other local assets are 60 ms.
    audio_service_.PlaySound(Lang::Sounds::OGG_WAIT_MUSIC, 20);
}

void Application::StopWaitCue(const char* reason) {
    if (!wait_cue_active_.exchange(false, std::memory_order_relaxed)) {
        return;
    }
    wait_cue_until_us_.store(0, std::memory_order_relaxed);
    ESP_LOGI(TAG, "Wait cue stop (%s)", reason != nullptr ? reason : "?");
    // If real TTS has already started, only clear our ownership; never abort
    // the cloud stream. Otherwise cut the local cue immediately.
    if (!tts_stream_active_.load(std::memory_order_relaxed)) {
        audio_service_.AbortPlayback();
    }
}

void Application::PlayWakeAck(uint32_t epoch, const char* source) {
    if (epoch == 0 || epoch != wake_epoch_.load(std::memory_order_relaxed)) {
        return;
    }
    const uint32_t acked = ack_epoch_.load(std::memory_order_relaxed);
    if (acked == epoch || (acked != 0 && acked > epoch)) {
        return;
    }
    ack_epoch_.store(epoch, std::memory_order_relaxed);

    StopWaitCue("wake ack");
    const int64_t now = esp_timer_get_time();
    // Keep the duplicate-ack mute that AcceptWakeSource() started early, and
    // extend it from the local ack's start in case the server reply is slow.
    drop_tts_until_us_.store(now + 5LL * 1000 * 1000);
    // Only mute downlink for the audible local-ack window (OGG_ZAIDE is about
    // 1.1-1.3 s). The old 5 s window also dropped a legitimate cloud reply's
    // tts start, so its text appeared but no audio played. Keep the longer
    // local_ack_guard for duplicate ack text/STT, not for all TTS.
    suppress_tts_until_us_.store(now + 2LL * 1000 * 1000);
    local_ack_guard_until_us_.store(now + 5LL * 1000 * 1000);
    // The speaker task tags the actual cue. Keep live speech flowing.
    // First cloud STT after wake can take close to the normal listen timeout.
    accept_downlink_until_us_.store(now + 20 * 1000 * 1000);
    listen_hold_until_us_.store(now + 20 * 1000 * 1000);
    listen_silence_limit_.store(kInitialSilenceSeconds);
    listen_sleep_count_ = 0;
    listen_vad_pause_seconds_ = 0;

    ResetSpeechCaptions();
    ack_text_owner_.store(true, std::memory_order_relaxed);
    ESP_LOGI(TAG, "Wake ack epoch=%u (%s), play local 在的",
             (unsigned)epoch, source != nullptr ? source : "?");
    if (auto display = Board::GetInstance().GetDisplay()) {
        display->SetChatMessage("assistant", "在的");
    }
    audio_service_.PlaySound(Lang::Sounds::OGG_ZAIDE, OPUS_FRAME_DURATION_MS, epoch);
}

void Application::TryFinishUserWake(uint32_t epoch) {
    wake_retry_pending_.store(false);
    if (epoch == 0) {
        epoch = wake_epoch_.load(std::memory_order_relaxed);
    }
    if (epoch != wake_epoch_.load(std::memory_order_relaxed)) {
        wake_ack_pending_ = false;
        return;
    }
    if (!wake_ack_pending_) {
        return;
    }
    if (!UserWakeGuardActive()) {
        wake_ack_pending_ = false;
        if (device_state_ == kDeviceStateConnecting &&
            protocol_ && !protocol_->IsAudioChannelOpened()) {
            SetDeviceState(kDeviceStateIdle);
        }
        return;
    }
    if (device_state_ != kDeviceStateIdle && device_state_ != kDeviceStateConnecting) {
        wake_ack_pending_ = false;
        return;
    }
    if (protocol_ && protocol_->IsAudioChannelOpened()) {
        // Reconfigure mic/AEC first, then play the ack on a stable output path.
        SetListeningMode(PrepareListeningModeForChat());
        PlayWakeAck(epoch, "Idle wake");
        wake_ack_pending_ = false;
        return;
    }
    if (wake_connect_attempts_ >= 3) {
        ESP_LOGW(TAG, "Wake connect still down, stay awake until guard ends");
        if (device_state_ == kDeviceStateIdle) {
            SetDeviceState(kDeviceStateConnecting);
        }
        Board::GetInstance().SetCellularLowPower(false);
        return;
    }
    wake_connect_attempts_++;
    idle_sleep_count_ = 0;
    ESP_LOGW(TAG, "Wake connect attempt %d/3", wake_connect_attempts_);
    if (!EnsureAudioChannelOpened()) {
        // No channel yet, but the user still needs local feedback. Connecting
        // state will not reconfigure I2S again until the retry succeeds.
        PlayWakeAck(epoch, "Idle wake (connect failed)");
        audio_service_.CancelListenPreRollCapture();
        Board::GetInstance().SetCellularLowPower(false);
        if (device_state_ == kDeviceStateIdle) {
            SetDeviceState(kDeviceStateConnecting);
        }
        if (wake_connect_attempts_ < 3) {
            ScheduleWakeConnectRetry(epoch);
        }
        return;
    }
    SetListeningMode(PrepareListeningModeForChat());
    PlayWakeAck(epoch, "Idle wake");
    wake_ack_pending_ = false;
}

void Application::StartVoiceChatWithServerAck(const std::string& text, int64_t detected_us) {
    if (protocol_ == nullptr) {
        ESP_LOGE(TAG, "Cannot start server wake ack: protocol not initialized");
        return;
    }

    Schedule([this, detected_us]() {
        if (device_state_ != kDeviceStateIdle && device_state_ != kDeviceStateConnecting) {
            ESP_LOGW(TAG, "Ignore server wake ack outside idle state");
            return;
        }
        uint32_t epoch = 0;
        if (!AcceptWakeSource(epoch, "Idle wake", detected_us)) {
            return;
        }

        NoteUserWake();
        wake_ack_pending_ = true;
        wake_connect_attempts_ = 0;
        if (device_state_ == kDeviceStateIdle) {
            SetDeviceState(kDeviceStateConnecting);
        }
        TryFinishUserWake(epoch);
    });
}

bool Application::EnsureAudioChannelOpened() {
    if (protocol_ == nullptr) {
        return false;
    }
    if (protocol_->IsAudioChannelOpened()) {
        return true;
    }
    SetDeviceState(kDeviceStateConnecting);
    return protocol_->OpenAudioChannel();
}

void Application::ReminderTypeChoice(const Timer_Task& task){
    SetDeviceState(kDeviceStateSpeaking);
    switch(task.event_type){
        case 1:{
            if (!task.timeout_) {
                SendNotifyMessage(task.title.c_str(), true);
            } else {
                char time_str[20];

                 // 第 904-906 行改为使用 origin_* 字段
                   snprintf(time_str, sizeof(time_str), "%d-%d-%d %d:%d", 
                            task.origin_year, task.origin_month, 
                            task.origin_day, task.origin_hour, 
                            task.origin_minute);

                // snprintf(time_str, sizeof(time_str), "%d-%d-%d %d:%d", 
                //          task.year, task.month, task.day, task.hour, task.minute);
                std::string message = std::string(time_str) + "还未吃药" + task.title;
                SendNotifyMessage(message.c_str(), true);
            }
            break;
      }
        case 2:{
            std::string payload = "播放老年痴呆练习";
            protocol_->SendWakeWordDetected(payload);
            break;
        }
        case 3:{
            SendNotifyMessage(task.title.c_str(),true);
            break;
        }
    }
    vTaskDelay(500);

    // The notify response is asynchronous. Once TTS has started, keep the
    // device in Speaking until the normal stop + playback-drained callbacks
    // return it to Listening. Switching unconditionally here drops the rest
    // of the UDP audio stream.
    if (!IsTtsPlaybackActive()) {
        audio_service_.EnableVoiceProcessing(true);
        SetDeviceState(kDeviceStateListening);
    }
    // The HTTP task already cleared the shared timer_tasks slot when it
    // dispatched this snapshot; do not touch it from the main loop.
}
