#include "wifi_board.h"

#include "application.h"
#include "blufi_config_service.h"
#include "display.h"
#include "system_info.h"
#include "settings.h"
#include "assets/lang_config.h"

#include <algorithm>

#include <cJSON.h>
#include <font_awesome.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_log.h>
#include <esp_system.h>
#include <esp_wifi.h>
#include <esp_network.h>
#include <ssid_manager.h>
#include <wifi_configuration_ap.h>
#include <wifi_station.h>

#include "afsk_demod.h"

static const char* TAG = "WifiBoard";

WifiBoard::WifiBoard() {
    blufi_config_service_ = new BlufiConfigService();

    Settings settings("wifi", true);
    wifi_config_mode_ = settings.GetInt("force_ap") == 1;
    if (wifi_config_mode_) {
        ESP_LOGI(TAG, "force_ap is set to 1, reset to 0");
        settings.SetInt("force_ap", 0);
    }
}

WifiBoard::~WifiBoard() {
    StopWifiConfigServices();
    delete blufi_config_service_;
    blufi_config_service_ = nullptr;
}

std::string WifiBoard::GetBoardType() {
    return "wifi";
}

void WifiBoard::StartWebWifiConfig() {
    auto& wifi_ap = WifiConfigurationAp::GetInstance();
    wifi_ap.SetLanguage(Lang::CODE);
    wifi_ap.SetSsidPrefix("Wulala");
    wifi_ap.Start();
    web_config_running_ = true;
    ESP_LOGI(TAG, "Web provisioning started");
}

void WifiBoard::StartBleWifiConfig() {
    if (blufi_config_service_ == nullptr) {
        ESP_LOGE(TAG, "BLUFI service is not initialized");
        return;
    }

    const std::string device_name = BuildBleDeviceName();
    const esp_err_t ret = blufi_config_service_->Start(device_name);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start BLUFI provisioning: %s", esp_err_to_name(ret));
        wifi_config_sub_mode_ = kWifiConfigSubModeWeb;
        StartWebWifiConfig();
        return;
    }

    ble_config_running_ = true;
    ESP_LOGI(TAG, "BLE provisioning started");
}

void WifiBoard::StopWifiConfigServices() {
    // 只停止当前实际运行的服务。对未启动的 AP 调用 Stop 会错误地
    // esp_wifi_deinit，随后 BLUFI 再次反初始化会导致异常复位。
    if (web_config_running_) {
        WifiConfigurationAp::GetInstance().Stop();
        web_config_running_ = false;
    }
    if (ble_config_running_ && blufi_config_service_ != nullptr) {
        blufi_config_service_->Stop();
        ble_config_running_ = false;
    }
}

std::string WifiBoard::BuildBleDeviceName() const {
    // 保留原来的 MAC 后缀，前缀按需求统一改成“呜啦啦”。
    std::string mac = SystemInfo::GetMacAddress();
    mac.erase(std::remove(mac.begin(), mac.end(), ':'), mac.end());
    if (mac.size() > 6) {
        mac = mac.substr(mac.size() - 6);
    }
    return "呜啦啦_" + mac;
}

void WifiBoard::UpdateWifiConfigDisplay() {
    auto& application = Application::GetInstance();
    std::string hint;

    if (wifi_config_sub_mode_ == kWifiConfigSubModeWeb) {
        auto& wifi_ap = WifiConfigurationAp::GetInstance();
        hint += Lang::Strings::CONNECT_TO_HOTSPOT;
        hint += wifi_ap.GetSsid();
        hint += Lang::Strings::ACCESS_VIA_BROWSER;
        hint += wifi_ap.GetWebServerUrl();
        hint += "\nMAC ";
        hint += SystemInfo::GetMacAddress();
        application.Alert(Lang::Strings::WIFI_CONFIG_MODE, hint.c_str(), "neutral");
        return;
    }

    hint += "蓝牙名字: ";
    hint += blufi_config_service_ != nullptr ? blufi_config_service_->GetDeviceName() : BuildBleDeviceName();
    hint += "\nMAC ";
    hint += SystemInfo::GetMacAddress();
    application.Alert("配网绑定", hint.c_str(), "bluefi", Lang::Sounds::OGG_BULFISTART);
}

void WifiBoard::EnterWifiConfigMode() {
    auto& application = Application::GetInstance();
    if (application.GetDeviceState() == kDeviceStateWifiConfiguring) {
        // 已经在配网模式（例如对话键已先行进入）。不能在这里死循环：
        // 本函数可能从 main_event_loop 调用，死循环会卡死整个事件循环；
        // 阻塞驻留统一由 StartNetwork() 里的 WaitForConfigModeExit() 负责。
        ESP_LOGI(TAG, "Already in WiFi config mode, return");
        return;
    }
    Board::GetInstance().ReleaseCellularForProvisioning();
    application.SetDeviceState(kDeviceStateWifiConfiguring);

    // 默认进入蓝牙配网；灯键长按可切换到 WiFi 热点网页配网。
    // 切换配网方式通过重启完成，重启前会把目标方式写入 NVS，这里读取并清除。
    {
        Settings settings("wifi", true);
        const int32_t requested = settings.GetInt("cfg_submode", kWifiConfigSubModeBle);
        settings.EraseKey("cfg_submode");
        wifi_config_sub_mode_ = requested == kWifiConfigSubModeWeb
                                    ? kWifiConfigSubModeWeb
                                    : kWifiConfigSubModeBle;
    }
    if (wifi_config_sub_mode_ == kWifiConfigSubModeWeb) {
        StartWebWifiConfig();
    } else {
        StartBleWifiConfig();
    }
    UpdateWifiConfigDisplay();
    application.PlaySound(Lang::Sounds::OGG_WIFICONFIG);

#if CONFIG_USE_ACOUSTIC_WIFI_PROVISIONING
    auto display = Board::GetInstance().GetDisplay();
    auto codec = Board::GetInstance().GetAudioCodec();
    int channel = 1;
    if (codec) {
        channel = codec->input_channels();
    }
    ESP_LOGI(TAG, "Start receiving WiFi credentials from audio, input channels: %d", channel);
    auto& wifi_ap = WifiConfigurationAp::GetInstance();
    audio_wifi_config::ReceiveWifiCredentialsFromAudio(&application, &wifi_ap, display, channel);
#endif
    // 不再在此死循环：本函数可能从 main_event_loop 调用（对话键进入配网），
    // 死循环会卡死整个事件循环。需要驻留阻塞时由调用方
    // （StartNetwork -> WaitForConfigModeExit）负责。
}

void WifiBoard::WaitForConfigModeExit() {
    // 首次配网成功 / 切换配网方式会重启；已配过网再配、或改走 4G 则 ExitWifiConfigMode()。
    while (!exit_config_mode_.load()) {
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

void WifiBoard::ExitWifiConfigMode() {
    if (Application::GetInstance().GetDeviceState() != kDeviceStateWifiConfiguring &&
        !wifi_config_mode_) {
        return;
    }
    ESP_LOGI(TAG, "Exit WiFi config mode without restart");
    StopWifiConfigServices();
    wifi_config_mode_ = false;
    auto& app = Application::GetInstance();
    if (app.GetDeviceState() == kDeviceStateWifiConfiguring) {
        app.DismissAlert();
        app.SetDeviceState(app.HasProtocol() ? kDeviceStateIdle : kDeviceStateStarting);
    }
    Board::GetInstance().RestoreAfterProvisioning();
    exit_config_mode_.store(true);
}

bool WifiBoard::OnWifiConnectFailed() {
    WifiStation::GetInstance().Stop();
    wifi_config_mode_ = true;
    EnterWifiConfigMode();
    return true;
}

void WifiBoard::SwitchWifiConfigMode() {
    auto& application = Application::GetInstance();
    if (application.GetDeviceState() != kDeviceStateWifiConfiguring) {
        return;
    }

    // 在运行中热切换 BLE 与 SoftAP 需要边拆边建共享的射频协议栈，
    // NimBLE/BLUFI 的异步反初始化在此期间会触发崩溃复位。
    // 改为把目标配网方式写入 NVS 后主动重启，开机直接进入目标方式。
    const WifiConfigSubMode next_mode = wifi_config_sub_mode_ == kWifiConfigSubModeWeb
                                            ? kWifiConfigSubModeBle
                                            : kWifiConfigSubModeWeb;
    ESP_LOGI(TAG, "Switch provisioning via restart -> %s",
             next_mode == kWifiConfigSubModeBle ? "BLE" : "Web");

    {
        Settings settings("wifi", true);
        settings.SetInt("force_ap", 1);
        settings.SetInt("cfg_submode", next_mode);
    }

    GetDisplay()->ShowNotification(next_mode == kWifiConfigSubModeBle
                                       ? "正在切换到蓝牙配网..."
                                       : "正在切换到WiFi配网...");
    // 给屏幕刷新和 NVS 落盘留一点时间，再干净地重启。
    vTaskDelay(pdMS_TO_TICKS(1000));
    esp_restart();
}

void WifiBoard::StartNetwork() {
    if (wifi_config_mode_) {
        EnterWifiConfigMode();
        WaitForConfigModeExit();
        return;
    }

    auto& ssid_manager = SsidManager::GetInstance();
    auto ssid_list = ssid_manager.GetSsidList();
    if (ssid_list.empty()) {
        wifi_config_mode_ = true;
        EnterWifiConfigMode();
        WaitForConfigModeExit();
        return;
    }

    auto& wifi_station = WifiStation::GetInstance();
    wifi_station.OnScanBegin([this]() {
        auto display = Board::GetInstance().GetDisplay();
        display->ShowNotification(Lang::Strings::SCANNING_WIFI, 30000);
    });
    wifi_station.OnConnect([this](const std::string& ssid) {
        auto display = Board::GetInstance().GetDisplay();
        std::string notification = Lang::Strings::CONNECT_TO;
        notification += ssid;
        notification += "...";
        display->ShowNotification(notification.c_str(), 30000);
    });
    wifi_station.OnConnected([this](const std::string& ssid) {
        auto display = Board::GetInstance().GetDisplay();
        std::string notification = Lang::Strings::CONNECTED_TO;
        notification += ssid;
        display->ShowNotification(notification.c_str(), 30000);
    });
    wifi_station.Start();

    if (!wifi_station.WaitForConnected(GetWifiConnectTimeoutMs())) {
        auto& application = Application::GetInstance();
        if (application.GetDeviceState() == kDeviceStateWifiConfiguring) {
            // 配网模式已通过其他路径（如对话键）先行启动，BLUFI 服务
            // 持有自己的 WiFi 栈。此时不能再调用 WifiStation::Stop()，
            // 否则会把 BLUFI 的 WiFi 栈反初始化，导致后续“扫描 Wi-Fi”
            // 请求失败、小程序一直停留在扫描状态。
            ESP_LOGI(TAG, "WiFi config already active, keep BLUFI WiFi stack");
            WaitForConfigModeExit();
            return;
        }
        if (OnWifiConnectFailed()) {
            WaitForConfigModeExit();
        }
        return;
    }
}

NetworkInterface* WifiBoard::GetNetwork() {
    static EspNetwork network;
    return &network;
}

bool WifiBoard::IsLinkReady() const {
    if (wifi_config_mode_) {
        return false;
    }
    return WifiStation::GetInstance().IsConnected();
}

const char* WifiBoard::GetNetworkStateIcon() {
    if (wifi_config_mode_) {
        return FONT_AWESOME_WIFI;
    }
    auto& wifi_station = WifiStation::GetInstance();
    if (!wifi_station.IsConnected()) {
        return FONT_AWESOME_WIFI_SLASH;
    }
    int8_t rssi = wifi_station.GetRssi();
    if (rssi >= -60) {
        return FONT_AWESOME_WIFI;
    } else if (rssi >= -70) {
        return FONT_AWESOME_WIFI_FAIR;
    } else {
        return FONT_AWESOME_WIFI_WEAK;
    }
}

std::string WifiBoard::GetBoardJson() {
    auto& wifi_station = WifiStation::GetInstance();
    std::string board_json = R"({)";
    board_json += R"("type":")" + std::string(BOARD_TYPE) + R"(",)";
    board_json += R"("name":")" + std::string(BOARD_NAME) + R"(",)";
    // STA 未关联时 GetRssi/GetChannel 会 ESP_ERROR_CHECK(ap_info) 直接 abort。
    // 切到 4G 并关掉 WiFi 后 OTA GetJson() 必经这里。
    if (!wifi_config_mode_ && wifi_station.IsConnected()) {
        board_json += R"("ssid":")" + wifi_station.GetSsid() + R"(",)";
        board_json += R"("rssi":)" + std::to_string(wifi_station.GetRssi()) + R"(,)";
        board_json += R"("channel":)" + std::to_string(wifi_station.GetChannel()) + R"(,)";
        board_json += R"("ip":")" + wifi_station.GetIpAddress() + R"(",)";
    }
    board_json += R"("mac":")" + SystemInfo::GetMacAddress() + R"(")";
    board_json += R"(})";
    return board_json;
}

void WifiBoard::SetPowerSaveMode(bool enabled) {
    wifi_mode_t mode = WIFI_MODE_NULL;
    if (esp_wifi_get_mode(&mode) != ESP_OK || mode == WIFI_MODE_NULL) {
        return;
    }
    WifiStation::GetInstance().SetPowerSaveMode(enabled);
}

void WifiBoard::ResetWifiConfiguration() {
    {
        Settings settings("wifi", true);
        settings.SetInt("force_ap", 1);
    }
    GetDisplay()->ShowNotification(Lang::Strings::ENTERING_WIFI_CONFIG_MODE);
    vTaskDelay(pdMS_TO_TICKS(1000));
    esp_restart();
}

std::string WifiBoard::GetDeviceStatusJson() {
    auto& board = Board::GetInstance();
    auto root = cJSON_CreateObject();

    auto audio_speaker = cJSON_CreateObject();
    auto audio_codec = board.GetAudioCodec();
    if (audio_codec) {
        cJSON_AddNumberToObject(audio_speaker, "volume", audio_codec->output_volume());
    }
    cJSON_AddItemToObject(root, "audio_speaker", audio_speaker);

    auto backlight = board.GetBacklight();
    auto screen = cJSON_CreateObject();
    if (backlight) {
        cJSON_AddNumberToObject(screen, "brightness", backlight->brightness());
    }
    auto display = board.GetDisplay();
    if (display && display->height() > 64) {
        cJSON_AddStringToObject(screen, "theme", display->GetTheme().c_str());
    }
    cJSON_AddItemToObject(root, "screen", screen);

    int battery_level = 0;
    bool charging = false;
    bool discharging = false;
    if (board.GetBatteryLevel(battery_level, charging, discharging)) {
        cJSON* battery = cJSON_CreateObject();
        cJSON_AddNumberToObject(battery, "level", battery_level);
        cJSON_AddBoolToObject(battery, "charging", charging);
        cJSON_AddItemToObject(root, "battery", battery);
    }

    auto network = cJSON_CreateObject();
    auto& wifi_station = WifiStation::GetInstance();
    cJSON_AddStringToObject(network, "type", "wifi");
    cJSON_AddStringToObject(network, "ssid", wifi_station.GetSsid().c_str());
    if (wifi_station.IsConnected()) {
        int rssi = wifi_station.GetRssi();
        if (rssi >= -60) {
            cJSON_AddStringToObject(network, "signal", "strong");
        } else if (rssi >= -70) {
            cJSON_AddStringToObject(network, "signal", "medium");
        } else {
            cJSON_AddStringToObject(network, "signal", "weak");
        }
    } else {
        cJSON_AddStringToObject(network, "signal", "disconnected");
    }
    cJSON_AddItemToObject(root, "network", network);

    float esp32temp = 0.0f;
    if (board.GetTemperature(esp32temp)) {
        auto chip = cJSON_CreateObject();
        cJSON_AddNumberToObject(chip, "temperature", esp32temp);
        cJSON_AddItemToObject(root, "chip", chip);
    }

    auto json_str = cJSON_PrintUnformatted(root);
    std::string json(json_str);
    cJSON_free(json_str);
    cJSON_Delete(root);
    return json;
}
